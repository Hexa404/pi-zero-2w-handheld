use crate::types::{Rgb, FRAME_BYTES, SCREEN_H, SCREEN_W};
use fontdue::{Font, FontSettings};
use image::{Rgba, RgbaImage};
use std::collections::HashMap;
use std::fs::{File, OpenOptions};
use std::io::{Seek, SeekFrom, Write};
use std::path::Path;

static FONT_REG_BYTES: &[u8] = include_bytes!("../assets/fonts/DejaVuSansMono.ttf");
static FONT_BOLD_BYTES: &[u8] = include_bytes!("../assets/fonts/DejaVuSansMono-Bold.ttf");

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FontSize {
    Xs = 0, // 11px
    Sm = 1, // 12px
    Md = 2, // 14px
    Xl = 3, // 22px
}

impl FontSize {
    fn px(self) -> f32 {
        match self {
            FontSize::Xs => 11.0,
            FontSize::Sm => 12.0,
            FontSize::Md => 14.0,
            FontSize::Xl => 22.0,
        }
    }
}

struct CachedGlyph {
    width: usize,
    height: usize,
    xmin: i32,
    ymin: i32,
    advance: i32,
    bitmap: Vec<u8>,
}

pub struct Fonts {
    regular: Font,
    bold: Font,
    cache: HashMap<(u8, char), CachedGlyph>,
}

impl Fonts {
    pub fn load() -> Self {
        let regular = Font::from_bytes(FONT_REG_BYTES, FontSettings::default())
            .expect("embedded DejaVuSansMono.ttf valid");
        let bold = Font::from_bytes(FONT_BOLD_BYTES, FontSettings::default())
            .expect("embedded DejaVuSansMono-Bold.ttf valid");
        Self {
            regular,
            bold,
            cache: HashMap::with_capacity(512),
        }
    }

    fn glyph(&mut self, sz: FontSize, ch: char) -> &CachedGlyph {
        let key = (sz as u8, ch);
        if !self.cache.contains_key(&key) {
            let font = match sz {
                FontSize::Xs => &self.regular,
                FontSize::Sm | FontSize::Md | FontSize::Xl => &self.bold,
            };
            let (metrics, bitmap) = font.rasterize(ch, sz.px());
            self.cache.insert(
                key,
                CachedGlyph {
                    width: metrics.width,
                    height: metrics.height,
                    xmin: metrics.xmin,
                    ymin: metrics.ymin,
                    advance: metrics.advance_width.round() as i32,
                    bitmap,
                },
            );
        }
        &self.cache[&key]
    }

    pub fn measure_width(&mut self, sz: FontSize, text: &str) -> i32 {
        let mut w = 0i32;
        for ch in text.chars() {
            w += self.glyph(sz, ch).advance;
        }
        w
    }

    pub fn line_height(sz: FontSize) -> i32 {
        match sz {
            FontSize::Xs => 12,
            FontSize::Sm => 13,
            FontSize::Md => 16,
            FontSize::Xl => 24,
        }
    }
}

#[derive(Clone, Copy)]
pub struct Rect {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
}

impl Rect {
    pub const fn new(x: i32, y: i32, w: i32, h: i32) -> Self {
        Self { x, y, w, h }
    }
}

#[cfg(target_os = "linux")]
mod dispmanx {
    use crate::types::{SCREEN_H, SCREEN_W};
    use std::ffi::{c_void, CString};
    use std::ptr;

    #[repr(C)]
    struct VcRect {
        x: i32,
        y: i32,
        width: i32,
        height: i32,
    }

    #[repr(C)]
    struct DispmanxAlpha {
        flags: u32,
        opacity: u32,
        mask: u32,
    }

    #[repr(C)]
    struct DispmanxModeInfo {
        width: i32,
        height: i32,
        transform: i32,
        input_format: i32,
        display_num: u32,
    }

    pub struct DispmanxOut {
        lib: *mut c_void,
        display: u32,
        resource: u32,
        element: u32,
        fn_res_write: unsafe extern "C" fn(u32, i32, i32, *const c_void, *const VcRect) -> i32,
        fn_res_del: unsafe extern "C" fn(u32) -> i32,
        fn_upd_start: unsafe extern "C" fn(i32) -> u32,
        fn_elem_mod: unsafe extern "C" fn(u32, u32, *const VcRect) -> i32,
        fn_elem_rem: unsafe extern "C" fn(u32, u32) -> i32,
        fn_upd_sync: unsafe extern "C" fn(u32) -> i32,
        fn_disp_close: unsafe extern "C" fn(u32) -> i32,
    }

    impl DispmanxOut {
        unsafe fn sym<T: Copy>(lib: *mut c_void, name: &[u8]) -> Option<T> {
            let p = libc::dlsym(lib, name.as_ptr() as *const libc::c_char);
            if p.is_null() {
                None
            } else {
                Some(std::mem::transmute_copy(&p))
            }
        }

        pub fn open() -> Option<Self> {
            unsafe {
                let lib_path = CString::new("/opt/vc/lib/libbcm_host.so").ok()?;
                let mut lib = libc::dlopen(lib_path.as_ptr(), libc::RTLD_LAZY);
                if lib.is_null() {
                    let fallback = CString::new("libbcm_host.so").ok()?;
                    lib = libc::dlopen(fallback.as_ptr(), libc::RTLD_LAZY);
                }
                if lib.is_null() {
                    return None;
                }
                let fn_init: unsafe extern "C" fn() = Self::sym(lib, b"bcm_host_init\0")?;
                let fn_disp_open: unsafe extern "C" fn(u32) -> u32 = Self::sym(lib, b"vc_dispmanx_display_open\0")?;
                let fn_disp_info: unsafe extern "C" fn(u32, *mut DispmanxModeInfo) -> i32 = Self::sym(lib, b"vc_dispmanx_display_get_info\0")?;
                let fn_res_create: unsafe extern "C" fn(i32, u32, u32, *mut u32) -> u32 = Self::sym(lib, b"vc_dispmanx_resource_create\0")?;
                let fn_res_write: unsafe extern "C" fn(u32, i32, i32, *const c_void, *const VcRect) -> i32 = Self::sym(lib, b"vc_dispmanx_resource_write_data\0")?;
                let fn_res_del: unsafe extern "C" fn(u32) -> i32 = Self::sym(lib, b"vc_dispmanx_resource_delete\0")?;
                let fn_upd_start: unsafe extern "C" fn(i32) -> u32 = Self::sym(lib, b"vc_dispmanx_update_start\0")?;
                let fn_elem_add: unsafe extern "C" fn(
                    u32, u32, i32, *const VcRect, u32, *const VcRect, u32, *const DispmanxAlpha, *const c_void, i32
                ) -> u32 = Self::sym(lib, b"vc_dispmanx_element_add\0")?;
                let fn_elem_mod: unsafe extern "C" fn(u32, u32, *const VcRect) -> i32 = Self::sym(lib, b"vc_dispmanx_element_modified\0")?;
                let fn_elem_rem: unsafe extern "C" fn(u32, u32) -> i32 = Self::sym(lib, b"vc_dispmanx_element_remove\0")?;
                let fn_upd_sync: unsafe extern "C" fn(u32) -> i32 = Self::sym(lib, b"vc_dispmanx_update_submit_sync\0")?;
                let fn_disp_close: unsafe extern "C" fn(u32) -> i32 = Self::sym(lib, b"vc_dispmanx_display_close\0")?;

                fn_init();
                let display = fn_disp_open(0);
                if display == 0 {
                    libc::dlclose(lib);
                    return None;
                }
                let mut info = DispmanxModeInfo {
                    width: 720,
                    height: 576,
                    transform: 0,
                    input_format: 0,
                    display_num: 0,
                };
                if fn_disp_info(display, &mut info) != 0 || info.width <= 0 || info.height <= 0 {
                    info.width = 720;
                    info.height = 576;
                }
                let mut native_h = 0u32;
                let resource = fn_res_create(44, SCREEN_W as u32, SCREEN_H as u32, &mut native_h);
                if resource == 0 {
                    fn_disp_close(display);
                    libc::dlclose(lib);
                    return None;
                }
                let dst_rect = {
                    #[derive(serde::Deserialize)]
                    struct DCfg { preset: String, offset_x: i32, offset_y: i32, width: i32, height: i32 }
                    let p = std::env::var_os("HOME")
                        .map(std::path::PathBuf::from)
                        .unwrap_or_else(|| std::path::PathBuf::from("/home/pi"))
                        .join(".config/hexadeck/display.json");
                    if let Ok(Some(d)) = std::fs::read_to_string(&p).map(|s| serde_json::from_str::<DCfg>(&s).ok()) {
                        match d.preset.as_str() {
                            "full_pal" => VcRect { x: -32, y: -18, width: 720, height: 576 },
                            "custom" => VcRect {
                                x: d.offset_x,
                                y: d.offset_y,
                                width: if d.width > 0 { d.width } else { info.width },
                                height: if d.height > 0 { d.height } else { info.height },
                            },
                            _ => VcRect { x: 0, y: 0, width: info.width, height: info.height },
                        }
                    } else {
                        VcRect { x: 0, y: 0, width: info.width, height: info.height }
                    }
                };
                let src_rect = VcRect { x: 0, y: 0, width: SCREEN_W << 16, height: SCREEN_H << 16 };
                let alpha = DispmanxAlpha { flags: 1, opacity: 255, mask: 0 };
                let upd = fn_upd_start(0);
                let element = fn_elem_add(upd, display, 10, &dst_rect, resource, &src_rect, 0, &alpha, ptr::null(), 0);
                fn_upd_sync(upd);
                if element == 0 {
                    fn_res_del(resource);
                    fn_disp_close(display);
                    libc::dlclose(lib);
                    return None;
                }
                Some(Self {
                    lib,
                    display,
                    resource,
                    element,
                    fn_res_write,
                    fn_res_del,
                    fn_upd_start,
                    fn_elem_mod,
                    fn_elem_rem,
                    fn_upd_sync,
                    fn_disp_close,
                })
            }
        }

        pub fn present(&mut self, bgra: &[u8]) {
            let rect = VcRect { x: 0, y: 0, width: SCREEN_W, height: SCREEN_H };
            unsafe {
                (self.fn_res_write)(self.resource, 44, SCREEN_W * 4, bgra.as_ptr() as *const c_void, &rect);
                let upd = (self.fn_upd_start)(0);
                (self.fn_elem_mod)(upd, self.element, &rect);
                (self.fn_upd_sync)(upd);
            }
        }
    }

    impl Drop for DispmanxOut {
        fn drop(&mut self) {
            unsafe {
                let upd = (self.fn_upd_start)(0);
                (self.fn_elem_rem)(upd, self.element);
                (self.fn_upd_sync)(upd);
                (self.fn_res_del)(self.resource);
                (self.fn_disp_close)(self.display);
                libc::dlclose(self.lib);
            }
        }
    }
}

/// Pure-Rust BGRA8888 software framebuffer (`512x288`, matching Pi Zero 2W `/dev/fb0`).
pub struct Canvas {
    pub buf: Vec<u8>, // BGRA little-endian
    clip: Option<Rect>,
    fb_file: Option<File>,
    #[cfg(target_os = "linux")]
    dx: Option<dispmanx::DispmanxOut>,
}

impl Canvas {
    pub fn new(open_fb: bool) -> Self {
        #[cfg(target_os = "linux")]
        let dx = if open_fb {
            dispmanx::DispmanxOut::open()
        } else {
            None
        };
        let fb_file = if open_fb {
            #[cfg(target_os = "linux")]
            if dx.is_some() {
                None
            } else {
                OpenOptions::new().read(true).write(true).open("/dev/fb0").ok()
            }
            #[cfg(not(target_os = "linux"))]
            OpenOptions::new().read(true).write(true).open("/dev/fb0").ok()
        } else {
            None
        };
        Self {
            buf: vec![0u8; FRAME_BYTES],
            clip: None,
            fb_file,
            #[cfg(target_os = "linux")]
            dx,
        }
    }

    pub fn set_clip(&mut self, r: Option<Rect>) {
        self.clip = r;
    }

    #[inline]
    fn in_bounds(&self, x: i32, y: i32) -> bool {
        if x < 0 || y < 0 || x >= SCREEN_W || y >= SCREEN_H {
            return false;
        }
        if let Some(c) = self.clip {
            x >= c.x && y >= c.y && x < c.x + c.w && y < c.y + c.h
        } else {
            true
        }
    }

    #[inline]
    pub fn put_pixel(&mut self, x: i32, y: i32, col: Rgb) {
        if !self.in_bounds(x, y) {
            return;
        }
        let idx = ((y as usize) * (SCREEN_W as usize) + (x as usize)) * 4;
        self.buf[idx] = col.2;
        self.buf[idx + 1] = col.1;
        self.buf[idx + 2] = col.0;
        self.buf[idx + 3] = 255;
    }

    #[inline]
    pub fn blend_pixel(&mut self, x: i32, y: i32, col: Rgb, alpha: u8) {
        if alpha == 0 || !self.in_bounds(x, y) {
            return;
        }
        if alpha == 255 {
            self.put_pixel(x, y, col);
            return;
        }
        let idx = ((y as usize) * (SCREEN_W as usize) + (x as usize)) * 4;
        let a = alpha as u32;
        let inv = 255 - a;
        self.buf[idx] = ((col.2 as u32 * a + self.buf[idx] as u32 * inv) / 255) as u8;
        self.buf[idx + 1] = ((col.1 as u32 * a + self.buf[idx + 1] as u32 * inv) / 255) as u8;
        self.buf[idx + 2] = ((col.0 as u32 * a + self.buf[idx + 2] as u32 * inv) / 255) as u8;
        self.buf[idx + 3] = 255;
    }

    pub fn clear(&mut self, col: Rgb) {
        let px = [col.2, col.1, col.0, 255];
        for chunk in self.buf.chunks_exact_mut(4) {
            chunk.copy_from_slice(&px);
        }
    }

    pub fn fill_rect(&mut self, x: i32, y: i32, w: i32, h: i32, col: Rgb) {
        if w <= 0 || h <= 0 {
            return;
        }
        let mut x0 = x.max(0);
        let mut y0 = y.max(0);
        let mut x1 = (x + w).min(SCREEN_W);
        let mut y1 = (y + h).min(SCREEN_H);
        if let Some(c) = self.clip {
            x0 = x0.max(c.x);
            y0 = y0.max(c.y);
            x1 = x1.min(c.x + c.w);
            y1 = y1.min(c.y + c.h);
        }
        if x0 >= x1 || y0 >= y1 {
            return;
        }
        let px = [col.2, col.1, col.0, 255];
        for yy in y0..y1 {
            let row_start = ((yy as usize) * (SCREEN_W as usize) + (x0 as usize)) * 4;
            let row_end = ((yy as usize) * (SCREEN_W as usize) + (x1 as usize)) * 4;
            for chunk in self.buf[row_start..row_end].chunks_exact_mut(4) {
                chunk.copy_from_slice(&px);
            }
        }
    }

    pub fn stroke_rect(&mut self, x: i32, y: i32, w: i32, h: i32, col: Rgb, thickness: i32) {
        let t = thickness.max(1);
        self.fill_rect(x, y, w, t, col);
        self.fill_rect(x, y + h - t, w, t, col);
        self.fill_rect(x, y, t, h, col);
        self.fill_rect(x + w - t, y, t, h, col);
    }

    pub fn draw_line(&mut self, mut x0: i32, mut y0: i32, x1: i32, y1: i32, col: Rgb, width: i32) {
        let dx = (x1 - x0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let dy = -(y1 - y0).abs();
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        let half = width / 2;
        loop {
            if width <= 1 {
                self.put_pixel(x0, y0, col);
            } else {
                self.fill_rect(x0 - half, y0 - half, width, width, col);
            }
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x0 += sx;
            }
            if e2 <= dx {
                err += dx;
                y0 += sy;
            }
        }
    }

    pub fn fill_circle(&mut self, cx: i32, cy: i32, r: i32, col: Rgb) {
        let r2 = r * r;
        for dy in -r..=r {
            let max_dx = ((r2 - dy * dy).max(0) as f32).sqrt() as i32;
            self.fill_rect(cx - max_dx, cy + dy, max_dx * 2 + 1, 1, col);
        }
    }

    pub fn stroke_circle(&mut self, cx: i32, cy: i32, r: i32, col: Rgb) {
        let mut x = r;
        let mut y = 0;
        let mut err = 1 - r;
        while x >= y {
            self.put_pixel(cx + x, cy + y, col);
            self.put_pixel(cx + y, cy + x, col);
            self.put_pixel(cx - y, cy + x, col);
            self.put_pixel(cx - x, cy + y, col);
            self.put_pixel(cx - x, cy - y, col);
            self.put_pixel(cx - y, cy - x, col);
            self.put_pixel(cx + y, cy - x, col);
            self.put_pixel(cx + x, cy - y, col);
            y += 1;
            if err < 0 {
                err += 2 * y + 1;
            } else {
                x -= 1;
                err += 2 * (y - x) + 1;
            }
        }
    }

    pub fn fill_polygon(&mut self, pts: &[(i32, i32)], col: Rgb) {
        if pts.len() < 3 {
            return;
        }
        let min_y = pts.iter().map(|p| p.1).min().unwrap().max(0);
        let max_y = pts.iter().map(|p| p.1).max().unwrap().min(SCREEN_H - 1);
        let n = pts.len();
        let mut xs = Vec::with_capacity(n);
        for y in min_y..=max_y {
            xs.clear();
            let yf = y as f32 + 0.5;
            for i in 0..n {
                let (x0, y0) = (pts[i].0 as f32, pts[i].1 as f32);
                let (x1, y1) = (pts[(i + 1) % n].0 as f32, pts[(i + 1) % n].1 as f32);
                if (y0 <= yf && yf < y1) || (y1 <= yf && yf < y0) {
                    xs.push((x0 + (yf - y0) * (x1 - x0) / (y1 - y0)).round() as i32);
                }
            }
            xs.sort_unstable();
            for pair in xs.chunks_exact(2) {
                if pair[1] >= pair[0] {
                    self.fill_rect(pair[0], y, pair[1] - pair[0] + 1, 1, col);
                }
            }
        }
    }

    pub fn stroke_polygon(&mut self, pts: &[(i32, i32)], closed: bool, col: Rgb, width: i32) {
        if pts.len() < 2 {
            return;
        }
        for i in 0..pts.len() - 1 {
            self.draw_line(pts[i].0, pts[i].1, pts[i + 1].0, pts[i + 1].1, col, width);
        }
        if closed && pts.len() >= 3 {
            let last = pts[pts.len() - 1];
            self.draw_line(last.0, last.1, pts[0].0, pts[0].1, col, width);
        }
    }

    pub fn blit_rgba_tile(&mut self, dst_x: i32, dst_y: i32, w: i32, h: i32, rgba: &[u8]) {
        if w <= 0 || h <= 0 || rgba.len() < (w * h * 4) as usize {
            return;
        }
        let mut min_x = 0;
        let mut min_y = 0;
        let mut max_x = w;
        let mut max_y = h;
        let (cx0, cy0, cx1, cy1) = if let Some(c) = self.clip {
            (c.x.max(0), c.y.max(0), (c.x + c.w).min(SCREEN_W), (c.y + c.h).min(SCREEN_H))
        } else {
            (0, 0, SCREEN_W, SCREEN_H)
        };
        if dst_x < cx0 {
            min_x = cx0 - dst_x;
        }
        if dst_y < cy0 {
            min_y = cy0 - dst_y;
        }
        if dst_x + max_x > cx1 {
            max_x = cx1 - dst_x;
        }
        if dst_y + max_y > cy1 {
            max_y = cy1 - dst_y;
        }
        if min_x >= max_x || min_y >= max_y {
            return;
        }
        for sy in min_y..max_y {
            let dy = (dst_y + sy) as usize;
            let src_row = (sy as usize * w as usize + min_x as usize) * 4;
            let dst_row = (dy * SCREEN_W as usize + (dst_x + min_x) as usize) * 4;
            let span = (max_x - min_x) as usize;
            for i in 0..span {
                let s = src_row + i * 4;
                let d = dst_row + i * 4;
                self.buf[d] = rgba[s + 2];
                self.buf[d + 1] = rgba[s + 1];
                self.buf[d + 2] = rgba[s];
                self.buf[d + 3] = 255;
            }
        }
    }

    pub fn draw_text(&mut self, fonts: &mut Fonts, sz: FontSize, text: &str, x: i32, y: i32, col: Rgb) {
        let mut pen_x = x;
        let base_y = y + match sz {
            FontSize::Xs => 9,
            FontSize::Sm => 10,
            FontSize::Md => 12,
            FontSize::Xl => 18,
        };
        for ch in text.chars() {
            let (gw, gh, xmin, ymin, adv, bm) = {
                let g = fonts.glyph(sz, ch);
                (g.width, g.height, g.xmin, g.ymin, g.advance, g.bitmap.clone())
            };
            let gx0 = pen_x + xmin;
            let gy0 = base_y - (gh as i32) - ymin;
            for ry in 0..gh {
                for rx in 0..gw {
                    let a = bm[ry * gw + rx];
                    if a > 20 {
                        self.blend_pixel(gx0 + rx as i32, gy0 + ry as i32, col, a);
                    }
                }
            }
            pen_x += adv;
        }
    }

    pub fn present(&mut self) {
        #[cfg(target_os = "linux")]
        if let Some(ref mut dx) = self.dx {
            dx.present(&self.buf);
            return;
        }
        if let Some(ref mut fb) = self.fb_file {
            if fb.seek(SeekFrom::Start(0)).is_ok() {
                let _ = fb.write_all(&self.buf);
            }
        }
    }

    pub fn save_png(&self, path: &Path) -> std::io::Result<()> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let mut img = RgbaImage::new(SCREEN_W as u32, SCREEN_H as u32);
        for y in 0..SCREEN_H as u32 {
            for x in 0..SCREEN_W as u32 {
                let idx = ((y * SCREEN_W as u32 + x) * 4) as usize;
                img.put_pixel(
                    x,
                    y,
                    Rgba([self.buf[idx + 2], self.buf[idx + 1], self.buf[idx], 255]),
                );
            }
        }
        img.save(path).map_err(|e| std::io::Error::new(std::io::ErrorKind::Other, e))
    }
}
