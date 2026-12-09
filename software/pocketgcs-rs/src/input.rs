#[cfg(target_os = "linux")]
use crate::types::ALL_BTNS;
use std::collections::HashSet;
use std::time::Instant;

#[cfg(target_os = "linux")]
use std::fs::{self, File, OpenOptions};
#[cfg(target_os = "linux")]
use std::io::Read;
#[cfg(target_os = "linux")]
use std::os::unix::fs::OpenOptionsExt;
#[cfg(target_os = "linux")]
use std::os::unix::io::AsRawFd;

#[cfg(target_os = "linux")]
const EVIOCGRAB: libc::c_ulong = 0x40044590;

pub struct EvdevReader {
    #[cfg(target_os = "linux")]
    files: Vec<File>,
    pub held: HashSet<u16>,
    pub just_pressed: HashSet<u16>,
    repeat_due: Option<(u16, Instant)>,
}

impl EvdevReader {
    pub fn new(_open_hw: bool) -> Self {
        #[cfg(target_os = "linux")]
        let files = if _open_hw {
            Self::open_devices()
        } else {
            Vec::new()
        };
        Self {
            #[cfg(target_os = "linux")]
            files,
            held: HashSet::new(),
            just_pressed: HashSet::new(),
            repeat_due: None,
        }
    }

    #[cfg(target_os = "linux")]
    fn open_devices() -> Vec<File> {
        let mut paths = Vec::new();
        if let Ok(rd) = fs::read_dir("/dev/input") {
            for ent in rd.flatten() {
                let p = ent.path();
                if let Some(name) = p.file_name().and_then(|s| s.to_str()) {
                    if name.starts_with("event") {
                        paths.push(p);
                    }
                }
            }
        }
        paths.sort();
        let mut out = Vec::new();
        for p in paths {
            if let Ok(f) = OpenOptions::new()
                .read(true)
                .custom_flags(libc::O_NONBLOCK)
                .open(&p)
            {
                unsafe {
                    libc::ioctl(f.as_raw_fd(), EVIOCGRAB, 1 as libc::c_int);
                }
                out.push(f);
            }
        }
        out
    }

    pub fn poll(&mut self) {
        self.just_pressed.clear();
        #[cfg(target_os = "linux")]
        {
            const SZ: usize = std::mem::size_of::<libc::input_event>();
            let mut buf = [0u8; SZ * 32];
            for f in &mut self.files {
                loop {
                    match f.read(&mut buf) {
                        Ok(n) if n >= SZ => {
                            for chunk in buf[..n].chunks_exact(SZ) {
                                let ev: libc::input_event =
                                    unsafe { std::ptr::read_unaligned(chunk.as_ptr() as *const _) };
                                const EV_KEY: u16 = 0x01;
                                if ev.type_ == EV_KEY && ALL_BTNS.contains(&ev.code) {
                                    if ev.value == 1 {
                                        if self.held.insert(ev.code) {
                                            self.just_pressed.insert(ev.code);
                                            self.repeat_due = Some((
                                                ev.code,
                                                Instant::now() + std::time::Duration::from_millis(320),
                                            ));
                                        }
                                    } else if ev.value == 0 {
                                        self.held.remove(&ev.code);
                                        if matches!(self.repeat_due, Some((c, _)) if c == ev.code) {
                                            self.repeat_due = None;
                                        }
                                    }
                                }
                            }
                        }
                        _ => break,
                    }
                }
            }
        }
        // Soft repeat for long scrolling in menus / full parameter list
        if let Some((code, due)) = self.repeat_due {
            if self.held.contains(&code) && Instant::now() >= due {
                self.just_pressed.insert(code);
                self.repeat_due = Some((code, Instant::now() + std::time::Duration::from_millis(95)));
            }
        }
    }

    pub fn jp(&self, code: u16) -> bool {
        self.just_pressed.contains(&code)
    }

    pub fn is_held(&self, code: u16) -> bool {
        self.held.contains(&code)
    }
}

#[cfg(target_os = "linux")]
impl Drop for EvdevReader {
    fn drop(&mut self) {
        for f in &self.files {
            unsafe {
                libc::ioctl(f.as_raw_fd(), EVIOCGRAB, 0 as libc::c_int);
            }
        }
        unsafe {
            libc::tcflush(0, libc::TCIFLUSH);
        }
    }
}
