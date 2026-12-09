pub mod data;
pub mod dialogs;
pub mod params;
pub mod plan;

use crate::canvas::{Canvas, FontSize, Fonts, Rect};
use crate::geo::{latlon_to_screen, num2deg, deg2num};
use crate::tiles::TileCache;
use crate::types::*;

pub fn trunc_chars(s: &str, max_chars: usize) -> String {
    s.chars().take(max_chars).collect()
}

pub fn draw_topbar(
    c: &mut Canvas,
    f: &mut Fonts,
    st: &TelemetryState,
    tab: &str,
    sub_view: &str,
) {
    c.fill_rect(0, 0, SCREEN_W, 24, COL_PANEL_DARK);
    c.draw_line(0, 23, SCREEN_W - 1, 23, COL_BORDER, 1);

    let mode_col = if st.armed { Rgb(185, 28, 28) } else { Rgb(30, 58, 138) };
    c.fill_rect(4, 3, 66, 18, mode_col);
    c.stroke_rect(4, 3, 66, 18, COL_MUTED, 1);
    let mode_s = trunc_chars(&st.mode, 8);
    c.draw_text(f, FontSize::Xs, &mode_s, 7, 6, COL_WHITE);

    let (arm_txt, arm_col) = if st.armed { ("ARM", COL_RED) } else { ("DIS", COL_GOLD) };
    c.draw_text(f, FontSize::Xs, arm_txt, 74, 6, arm_col);

    let batt_col = if st.batt_v > 0.0 && st.batt_v < 10.5 { COL_RED } else { COL_GREEN };
    c.draw_text(f, FontSize::Xs, &format!("{:.1}V", st.batt_v), 99, 6, batt_col);

    let gps_col = if st.gps_fix >= 3 { COL_GREEN } else { COL_RED };
    c.draw_text(f, FontSize::Xs, &format!("G:{}", st.sats), 137, 6, gps_col);

    // Unified 3-Tab Pill Bar: DATA | PLAN | PARAM (cycle with Y)
    let tabs = [("DATA", 174, 38), ("PLAN", 215, 38), ("PARAMS", 256, 48)];
    for (tname, tx, tw) in tabs {
        let is_t = tab == tname;
        let lbl = if tname == "PARAMS" { "PARAM" } else { tname };
        c.fill_rect(tx, 3, tw, 17, if is_t { COL_SEL_FILL } else { Rgb(30, 41, 59) });
        c.stroke_rect(tx, 3, tw, 17, if is_t { COL_GOLD } else { Rgb(51, 65, 85) }, 1);
        let lw = f.measure_width(FontSize::Xs, lbl);
        c.draw_text(
            f,
            FontSize::Xs,
            lbl,
            tx + (tw - lw) / 2,
            6,
            if is_t { COL_YELLOW_HI } else { COL_MUTED },
        );
    }

    if !sub_view.is_empty() {
        c.draw_text(f, FontSize::Xs, &trunc_chars(sub_view, 10), 309, 6, COL_CYAN_TEXT);
    }

    let vtag = if st.connected && !st.vehicle_identified {
        "SCAN"
    } else {
        vehicle_short_tag(st.vehicle_class)
    };
    let link_s = trunc_chars(&st.link_label, 9);
    let lw = f.measure_width(FontSize::Xs, &link_s);
    let vw = f.measure_width(FontSize::Xs, vtag);
    let link_col = if st.connected { COL_GREEN } else { COL_RED };
    let vcol = if st.connected && !st.vehicle_identified { COL_GOLD } else { COL_YELLOW_HI };
    c.draw_text(f, FontSize::Xs, vtag, SCREEN_W - lw - vw - 14, 6, vcol);
    c.draw_text(f, FontSize::Xs, &link_s, SCREEN_W - lw - 6, 6, link_col);
}

pub fn draw_footer(c: &mut Canvas, f: &mut Fonts, hint: &str) {
    c.fill_rect(0, SCREEN_H - 18, SCREEN_W, 18, COL_PANEL_DARK);
    c.draw_line(0, SCREEN_H - 18, SCREEN_W - 1, SCREEN_H - 18, COL_BORDER, 1);
    let h = trunc_chars(hint, 74);
    c.draw_text(f, FontSize::Xs, &h, 6, SCREEN_H - 15, COL_MUTED);
}

pub fn draw_toast(c: &mut Canvas, f: &mut Fonts, msg: &str, sev: u8) {
    let tbg = if sev <= 3 {
        COL_RED_BG
    } else if sev == 4 {
        Rgb(113, 63, 18)
    } else {
        COL_GREEN_BG
    };
    c.fill_rect(8, SCREEN_H - 36, SCREEN_W - 16, 16, tbg);
    c.stroke_rect(8, SCREEN_H - 36, SCREEN_W - 16, 16, COL_BORDER, 1);
    c.draw_text(f, FontSize::Xs, &trunc_chars(msg, 68), 12, SCREEN_H - 34, COL_WHITE);
}

pub fn draw_menu_overlay(c: &mut Canvas, f: &mut Fonts, title: &str, items: &[String], sel: usize) {
    let bx = 76;
    let bw = 360;
    let vis_rows = 10usize.min(items.len().max(1));
    let bh = (46 + vis_rows * 20).min(242) as i32;
    let by = ((SCREEN_H - bh) / 2).max(26);

    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_BORDER, 2);
    c.draw_text(f, FontSize::Md, &trunc_chars(title, 38), bx + 12, by + 8, COL_GOLD);

    let start = if items.len() <= vis_rows {
        0
    } else {
        sel.saturating_sub(vis_rows / 2).min(items.len() - vis_rows)
    };
    for (k, item) in items.iter().skip(start).take(vis_rows).enumerate() {
        let idx = start + k;
        let y = by + 32 + (k as i32) * 20;
        let is_s = idx == sel;
        if is_s {
            c.fill_rect(bx + 8, y - 2, bw - 16, 18, COL_SEL_FILL);
            c.stroke_rect(bx + 8, y - 2, bw - 16, 18, COL_GOLD, 1);
        }
        let col = if is_s { COL_YELLOW_HI } else { COL_TEXT };
        c.draw_text(f, FontSize::Sm, &trunc_chars(item, 44), bx + 14, y, col);
    }
}

#[allow(clippy::too_many_arguments)]
pub fn draw_map(
    c: &mut Canvas,
    f: &mut Fonts,
    rect: Rect,
    tiles: &TileCache,
    map_src: &str,
    center_lat: f64,
    center_lon: f64,
    zoom: u8,
    st: &TelemetryState,
    wps: &[Waypoint],
    sel_wp: isize,
    crosshair: bool,
    planned_home: Option<(f64, f64)>,
    poly_pts: &[(f64, f64)],
    poly_sel: isize,
    fence_pts: &[(f64, f64)],
    rally_pts: &[(f64, f64, f64)],
) {
    c.set_clip(Some(rect));
    c.fill_rect(rect.x, rect.y, rect.w, rect.h, Rgb(20, 34, 28));

    let (fx, fy) = deg2num(center_lat, center_lon, zoom);
    let tx0 = fx.floor() as i64;
    let ty0 = fy.floor() as i64;
    let off_x = rect.x + (rect.w as f64 / 2.0 - (fx - tx0 as f64) * 256.0) as i32;
    let off_y = rect.y + (rect.h as f64 / 2.0 - (fy - ty0 as f64) * 256.0) as i32;

    let nx = (rect.w as f64 / 256.0).ceil() as i64 + 1;
    let ny = (rect.h as f64 / 256.0).ceil() as i64 + 1;
    for dx in -1..=nx {
        for dy in -1..=ny {
            let px = off_x + (dx as i32) * 256;
            let py = off_y + (dy as i32) * 256;
            if px + 256 < rect.x || px > rect.x + rect.w || py + 256 < rect.y || py > rect.y + rect.h {
                continue;
            }
            if let Some(tile) = tiles.get_tile(map_src, zoom, tx0 + dx, ty0 + dy) {
                c.blit_rgba_tile(px, py, 256, 256, &tile);
            } else {
                c.stroke_rect(px, py, 256, 256, Rgb(32, 54, 44), 1);
            }
        }
    }

    // Breadcrumb flight trail
    if st.trail.len() >= 2 {
        let pts: Vec<(i32, i32)> = st
            .trail
            .iter()
            .map(|&(la, lo)| latlon_to_screen(la, lo, center_lat, center_lon, zoom, rect.x, rect.y, rect.w, rect.h))
            .collect();
        c.stroke_polygon(&pts, false, Rgb(56, 189, 248), 2);
    }

    // GeoFence polygon (orange/amber boundary)
    if !fence_pts.is_empty() {
        let fp: Vec<(i32, i32)> = fence_pts
            .iter()
            .map(|&(la, lo)| latlon_to_screen(la, lo, center_lat, center_lon, zoom, rect.x, rect.y, rect.w, rect.h))
            .collect();
        c.stroke_polygon(&fp, fp.len() >= 3, COL_ORANGE, 2);
        for (i, &(px, py)) in fp.iter().enumerate() {
            c.fill_circle(px, py, 5, Rgb(154, 52, 18));
            c.stroke_circle(px, py, 5, COL_ORANGE);
            let lb = format!("F{}", i + 1);
            c.draw_text(f, FontSize::Xs, &lb, px + 6, py - 5, COL_ORANGE);
        }
    }

    // Rally points (green diamonds)
    for (i, &(la, lo, _)) in rally_pts.iter().enumerate() {
        let (rx, ry) = latlon_to_screen(la, lo, center_lat, center_lon, zoom, rect.x, rect.y, rect.w, rect.h);
        let diamond = [(rx, ry - 7), (rx + 7, ry), (rx, ry + 7), (rx - 7, ry)];
        c.fill_polygon(&diamond, COL_GREEN_BG);
        c.stroke_polygon(&diamond, true, COL_GREEN, 1);
        c.draw_text(f, FontSize::Xs, &format!("R{}", i + 1), rx - 6, ry - 15, COL_GREEN);
    }

    let h_coords = if let Some(ph) = planned_home {
        Some(ph)
    } else if st.has_home {
        Some((st.home_lat, st.home_lon))
    } else {
        None
    };
    let h_screen = h_coords.map(|(hla, hlo)| {
        latlon_to_screen(hla, hlo, center_lat, center_lon, zoom, rect.x, rect.y, rect.w, rect.h)
    });

    // Survey polygon overlay
    if !poly_pts.is_empty() {
        let p_screen: Vec<(i32, i32)> = poly_pts
            .iter()
            .map(|&(la, lo)| latlon_to_screen(la, lo, center_lat, center_lon, zoom, rect.x, rect.y, rect.w, rect.h))
            .collect();
        c.stroke_polygon(&p_screen, p_screen.len() >= 3, COL_POLY, 2);
        for (idx, &(px, py)) in p_screen.iter().enumerate() {
            let is_ps = idx as isize == poly_sel;
            let fill = if is_ps { COL_SEL_FILL } else { Rgb(14, 116, 144) };
            let bdr = if is_ps { COL_GOLD } else { COL_POLY };
            c.fill_circle(px, py, 6, fill);
            c.stroke_circle(px, py, 6, bdr);
            let t = format!("{}", idx + 1);
            let tw = f.measure_width(FontSize::Xs, &t);
            c.draw_text(f, FontSize::Xs, &t, px - tw / 2, py - 5, if is_ps { COL_YELLOW_HI } else { COL_WHITE });
        }
    }

    // Waypoints polyline & markers
    if !wps.is_empty() {
        let mut pts = Vec::new();
        for (i, wp) in wps.iter().enumerate() {
            let meta = cmd_meta(wp.cmd);
            if !meta.has_pos || (wp.lat.abs() < 1e-4 && wp.lon.abs() < 1e-4) {
                continue;
            }
            let (wx, wy) = latlon_to_screen(wp.lat, wp.lon, center_lat, center_lon, zoom, rect.x, rect.y, rect.w, rect.h);
            pts.push((i, wx, wy));
        }
        if let Some((hx, hy)) = h_screen {
            if let Some(&(_, wx0, wy0)) = pts.first() {
                c.draw_line(hx, hy, wx0, wy0, Rgb(56, 189, 248), 1);
            }
        }
        if pts.len() >= 2 {
            let line_pts: Vec<(i32, i32)> = pts.iter().map(|&(_, x, y)| (x, y)).collect();
            c.stroke_polygon(&line_pts, false, COL_GOLD, 2);
        }
        for (i, wx, wy) in pts {
            let is_sel = i as isize == sel_wp;
            let fill = if is_sel { Rgb(239, 68, 68) } else { Rgb(234, 88, 12) };
            c.fill_circle(wx, wy, 7, fill);
            c.stroke_circle(wx, wy, 7, COL_WHITE);
            let num_s = format!("{}", i + 1);
            let tw = f.measure_width(FontSize::Xs, &num_s);
            c.draw_text(f, FontSize::Xs, &num_s, wx - tw / 2, wy - 5, COL_WHITE);
        }
    }

    // Home marker on top
    if let Some((hx, hy)) = h_screen {
        c.fill_circle(hx, hy, 7, Rgb(37, 99, 235));
        c.stroke_circle(hx, hy, 7, COL_WHITE);
        c.draw_text(f, FontSize::Xs, "H", hx - 3, hy - 5, COL_WHITE);
    }

    // Aircraft heading triangle
    if st.connected || st.has_gps {
        let (ax, ay) = latlon_to_screen(st.lat, st.lon, center_lat, center_lon, zoom, rect.x, rect.y, rect.w, rect.h);
        let rad = (st.heading as f64).to_radians();
        let poly = [
            (ax + (rad.sin() * 10.0) as i32, ay - (rad.cos() * 10.0) as i32),
            (ax + ((rad + 2.4).sin() * 8.0) as i32, ay - ((rad + 2.4).cos() * 8.0) as i32),
            (ax + (rad.sin() * -3.0) as i32, ay - (rad.cos() * -3.0) as i32),
            (ax + ((rad - 2.4).sin() * 8.0) as i32, ay - ((rad - 2.4).cos() * 8.0) as i32),
        ];
        c.fill_polygon(&poly, Rgb(239, 68, 68));
        c.stroke_polygon(&poly, true, COL_WHITE, 1);
    }

    if crosshair {
        let cx = rect.x + rect.w / 2;
        let cy = rect.y + rect.h / 2;
        c.draw_line(cx - 10, cy, cx + 10, cy, COL_WHITE, 1);
        c.draw_line(cx, cy - 10, cx, cy + 10, COL_WHITE, 1);
        c.stroke_circle(cx, cy, 4, COL_GOLD);
    }

    let ztxt = format!("Z{} {}", zoom, map_src.to_uppercase());
    let zw = f.measure_width(FontSize::Xs, &ztxt);
    c.fill_rect(rect.x + 4, rect.y + 4, zw + 8, 15, COL_PANEL_DARK);
    c.draw_text(f, FontSize::Xs, &ztxt, rect.x + 8, rect.y + 6, COL_TEXT);

    c.set_clip(None);
    c.stroke_rect(rect.x, rect.y, rect.w, rect.h, COL_BORDER, 1);
}

#[allow(dead_code)]
fn _keep_num2deg_used() {
    let _ = num2deg(0.0, 0.0, 16);
}
