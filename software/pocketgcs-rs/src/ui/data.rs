use crate::canvas::{Canvas, FontSize, Fonts, Rect};
use crate::types::*;
use crate::ui::trunc_chars;

pub fn draw_hud(c: &mut Canvas, f: &mut Fonts, rect: Rect, st: &TelemetryState) {
    c.set_clip(Some(rect));
    c.fill_rect(rect.x, rect.y, rect.w, rect.h, Rgb(18, 24, 34));

    let cx = rect.x + rect.w / 2;
    let cy = rect.y + rect.h / 2 + 4;
    let roll = (-st.roll_deg as f64).to_radians();
    let pitch_px = st.pitch_deg * 2.4;

    let dx = roll.cos();
    let dy = roll.sin();
    let nx = -dy;
    let ny = dx;

    let hx = cx as f64 + nx * pitch_px as f64;
    let hy = cy as f64 + ny * pitch_px as f64;
    let span = 420.0;

    let sky_pts = [
        ((hx - dx * span) as i32, (hy - dy * span) as i32),
        ((hx + dx * span) as i32, (hy + dy * span) as i32),
        ((hx + dx * span - nx * span) as i32, (hy + dy * span - ny * span) as i32),
        ((hx - dx * span - nx * span) as i32, (hy - dy * span - ny * span) as i32),
    ];
    let gnd_pts = [
        ((hx - dx * span) as i32, (hy - dy * span) as i32),
        ((hx + dx * span) as i32, (hy + dy * span) as i32),
        ((hx + dx * span + nx * span) as i32, (hy + dy * span + ny * span) as i32),
        ((hx - dx * span + nx * span) as i32, (hy - dy * span + ny * span) as i32),
    ];
    c.fill_polygon(&sky_pts, Rgb(29, 98, 178));
    c.fill_polygon(&gnd_pts, Rgb(101, 67, 33));
    c.draw_line(
        (hx - dx * 240.0) as i32,
        (hy - dy * 240.0) as i32,
        (hx + dx * 240.0) as i32,
        (hy + dy * 240.0) as i32,
        COL_WHITE,
        2,
    );

    for p in [-20, -10, 10, 20] {
        let px = cx as f64 + nx * ((st.pitch_deg - p as f32) * 2.4) as f64;
        let py = cy as f64 + ny * ((st.pitch_deg - p as f32) * 2.4) as f64;
        let hw = if p % 20 == 0 { 26.0 } else { 15.0 };
        c.draw_line(
            (px - dx * hw) as i32,
            (py - dy * hw) as i32,
            (px + dx * hw) as i32,
            (py + dy * hw) as i32,
            COL_WHITE,
            1,
        );
    }

    // Aircraft reticle
    c.draw_line(cx - 20, cy, cx - 7, cy, COL_GOLD, 2);
    c.draw_line(cx + 7, cy, cx + 20, cy, COL_GOLD, 2);
    c.draw_line(cx - 7, cy, cx, cy + 5, COL_GOLD, 2);
    c.draw_line(cx + 7, cy, cx, cy + 5, COL_GOLD, 2);

    // Heading badge
    let hdg_s = format!("{:03}", (st.heading.round() as i32).rem_euclid(360));
    c.fill_rect(cx - 24, rect.y + 4, 48, 16, COL_PANEL_DARK);
    c.stroke_rect(cx - 24, rect.y + 4, 48, 16, COL_BORDER, 1);
    c.draw_text(f, FontSize::Sm, &hdg_s, cx - 12, rect.y + 6, COL_GOLD);

    // Speed / Altitude side pills (adapted per vehicle class)
    c.fill_rect(rect.x + 4, cy - 11, 60, 22, COL_PANEL_DARK);
    c.stroke_rect(rect.x + 4, cy - 11, 60, 22, COL_BORDER, 1);
    if matches!(st.vehicle_class, 'C' | 'R') {
        c.draw_text(f, FontSize::Xs, &format!("GS:{:.1}", st.groundspeed), rect.x + 7, cy - 9, Rgb(125, 211, 252));
        c.draw_text(f, FontSize::Xs, &format!("TH:{:.0}%", st.throttle), rect.x + 7, cy + 1, COL_YELLOW_HI);
    } else {
        c.draw_text(f, FontSize::Xs, &format!("AS:{:.1}", st.airspeed), rect.x + 7, cy - 9, COL_WHITE);
        c.draw_text(f, FontSize::Xs, &format!("GS:{:.1}", st.groundspeed), rect.x + 7, cy + 1, Rgb(125, 211, 252));
    }

    c.fill_rect(rect.x + rect.w - 64, cy - 11, 60, 22, COL_PANEL_DARK);
    c.stroke_rect(rect.x + rect.w - 64, cy - 11, 60, 22, COL_BORDER, 1);
    c.draw_text(f, FontSize::Xs, &format!("ALT:{:.0}", st.alt_rel), rect.x + rect.w - 61, cy - 9, COL_GREEN);
    c.draw_text(f, FontSize::Xs, &format!("V:{:+.1}", st.climb), rect.x + rect.w - 61, cy + 1, COL_YELLOW_HI);

    // Bottom status overlay bar
    c.fill_rect(rect.x, rect.y + rect.h - 32, rect.w, 32, Rgb(15, 23, 42));
    c.draw_text(
        f,
        FontSize::Xs,
        &format!("WP#{} D:{:.0}m Home:{:.0}m", st.wp_seq, st.dist_wp, st.dist_home),
        rect.x + 6,
        rect.y + rect.h - 29,
        COL_CYAN_TEXT,
    );
    let msg_preview = trunc_chars(&st.statustext, 34);
    c.draw_text(f, FontSize::Xs, &msg_preview, rect.x + 6, rect.y + rect.h - 15, COL_GOLD);

    c.set_clip(None);
    c.stroke_rect(rect.x, rect.y, rect.w, rect.h, COL_BORDER, 1);
}

pub fn draw_quick_grid(
    c: &mut Canvas,
    f: &mut Fonts,
    rect: Rect,
    st: &TelemetryState,
    slots: &[String],
    edit_mode: bool,
    edit_idx: usize,
) {
    c.fill_rect(rect.x, rect.y, rect.w, rect.h, COL_BG);
    let cw = rect.w / 2;
    let ch = rect.h / 3;
    for i in 0..6 {
        let key = slots.get(i).map(|s| s.as_str()).unwrap_or("alt_rel");
        let qf = QUICK_FIELDS.iter().find(|q| q.key == key).unwrap_or(&QUICK_FIELDS[0]);
        let col_i = (i % 2) as i32;
        let row_i = (i / 2) as i32;
        let rx = rect.x + col_i * cw + 3;
        let ry = rect.y + row_i * ch + 3;
        let rw = cw - 6;
        let rh = ch - 6;
        let is_ed = edit_mode && i == edit_idx;
        c.fill_rect(rx, ry, rw, rh, if is_ed { COL_SEL_FILL } else { COL_PANEL });
        c.stroke_rect(rx, ry, rw, rh, if is_ed { COL_GOLD } else { COL_BORDER }, if is_ed { 2 } else { 1 });
        c.draw_text(f, FontSize::Xs, qf.label, rx + 7, ry + 6, COL_MUTED);
        let val_s = st.format_quick_metric(qf.key);
        c.draw_text(f, FontSize::Xl, &val_s, rx + 8, ry + 26, qf.color);
    }
}

pub fn draw_messages_panel(c: &mut Canvas, f: &mut Fonts, rect: Rect, st: &TelemetryState) {
    c.fill_rect(rect.x, rect.y, rect.w, rect.h, Rgb(15, 20, 29));
    c.stroke_rect(rect.x, rect.y, rect.w, rect.h, COL_BORDER, 1);
    c.draw_text(f, FontSize::Sm, "MAVLink STATUSTEXT", rect.x + 8, rect.y + 6, COL_GOLD);

    let vis = 12;
    let total = st.messages.len();
    let skip = total.saturating_sub(vis);
    for (i, (ts, sev, txt)) in st.messages.iter().skip(skip).enumerate() {
        let col = if *sev <= 3 {
            COL_RED
        } else if *sev == 4 {
            COL_GOLD
        } else {
            COL_GREEN
        };
        let line = trunc_chars(&format!("{} {}", ts, txt), 36);
        c.draw_text(f, FontSize::Xs, &line, rect.x + 8, rect.y + 24 + (i as i32) * 16, col);
    }
}

pub fn draw_health_panel(c: &mut Canvas, f: &mut Fonts, rect: Rect, st: &TelemetryState) {
    c.fill_rect(rect.x, rect.y, rect.w, rect.h, Rgb(15, 20, 29));
    c.stroke_rect(rect.x, rect.y, rect.w, rect.h, COL_BORDER, 1);
    c.draw_text(f, FontSize::Sm, "SENSOR HEALTH & RC INPUT", rect.x + 8, rect.y + 6, COL_GOLD);

    let vcol = |v: f32| {
        if v < 30.0 {
            COL_GREEN
        } else if v < 60.0 {
            COL_GOLD
        } else {
            COL_RED
        }
    };
    c.draw_text(
        f,
        FontSize::Xs,
        &format!("Vibe X:{:.1} Y:{:.1} Z:{:.1}", st.vibe_x, st.vibe_y, st.vibe_z),
        rect.x + 8,
        rect.y + 24,
        vcol(st.vibe_x.max(st.vibe_y).max(st.vibe_z)),
    );
    c.draw_text(
        f,
        FontSize::Xs,
        &format!("Clip:{} EKF Vel:{:.2} Pos:{:.2}", st.clip0, st.ekf_vel_var, st.ekf_pos_var),
        rect.x + 8,
        rect.y + 39,
        COL_CYAN_TEXT,
    );
    c.draw_text(
        f,
        FontSize::Xs,
        &format!("HDOP:{:.2} Batt:{:.1}A Link:{:.0}Hz", st.hdop, st.batt_a, st.link_hz),
        rect.x + 8,
        rect.y + 54,
        COL_TEXT,
    );
    c.draw_text(
        f,
        FontSize::Xs,
        &format!("TLOG: {} pkts", st.tlog_packets),
        rect.x + 8,
        rect.y + 69,
        if st.tlog_packets > 0 { COL_GREEN } else { COL_MUTED },
    );

    c.draw_line(rect.x + 6, rect.y + 85, rect.x + rect.w - 6, rect.y + 85, COL_BORDER, 1);
    c.draw_text(f, FontSize::Xs, "RC IN CH1-CH8 (1000-2000us)", rect.x + 8, rect.y + 89, COL_GOLD);

    let bar_x = rect.x + 42;
    let bar_w = rect.w - 92;
    for ch in 0..8 {
        let y = rect.y + 106 + (ch as i32) * 14;
        let pwm = st.rc_in[ch];
        c.draw_text(f, FontSize::Xs, &format!("CH{}", ch + 1), rect.x + 8, y, COL_MUTED);
        c.fill_rect(bar_x, y + 1, bar_w, 9, Rgb(30, 41, 59));
        c.stroke_rect(bar_x, y + 1, bar_w, 9, COL_BORDER, 1);
        if (800..=2200).contains(&pwm) {
            let norm = ((pwm as f32 - 1000.0) / 1000.0).clamp(0.0, 1.0);
            let fw = ((bar_w - 2) as f32 * norm).round() as i32;
            c.fill_rect(bar_x + 1, y + 2, fw, 7, Rgb(56, 189, 248));
        }
        c.draw_text(
            f,
            FontSize::Xs,
            &format!("{:4}", pwm),
            rect.x + rect.w - 42,
            y,
            if pwm > 0 { COL_WHITE } else { COL_DIM },
        );
    }
}
