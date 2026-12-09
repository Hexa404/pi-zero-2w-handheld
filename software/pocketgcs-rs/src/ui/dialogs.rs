use crate::canvas::{Canvas, FontSize, Fonts};
use crate::types::*;
use crate::ui::trunc_chars;

pub const ED_STEPS: [(&str, f64, f64); 4] = [
    ("0.1", 0.1, 0.00001),
    ("1", 1.0, 0.00005),
    ("10", 10.0, 0.00020),
    ("50", 50.0, 0.00100),
];

pub const PICKER_FILTERS: [&str; 7] = ["AUTO", "ALL", "PLANE", "VTOL", "COPTER", "ROVER", "CUSTOM"];

pub fn filtered_commands(filter_mode: &str, vc: char) -> Vec<CmdMeta> {
    if filter_mode == "ALL" {
        return MAV_CMD_CATALOG.to_vec();
    }
    let key = match filter_mode {
        "AUTO" => vc,
        "PLANE" => 'P',
        "VTOL" => 'V',
        "COPTER" => 'C',
        "ROVER" => 'R',
        _ => vc,
    };
    MAV_CMD_CATALOG
        .iter()
        .copied()
        .filter(|m| m.vehicles.contains(key))
        .collect()
}

pub const NUMPAD_ROWS: [[&str; 4]; 4] = [
    ["7", "8", "9", "DEL"],
    ["4", "5", "6", "CLR"],
    ["1", "2", "3", "+/-"],
    [".", "0", "BTL", "OK"],
];

pub fn format_edit_num(val: f64, decimals: usize) -> String {
    let mut s = format!("{:.*}", decimals, val);
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
    }
    if s.is_empty() || s == "-0" {
        "0".into()
    } else {
        s
    }
}

pub fn draw_wp_editor(
    c: &mut Canvas,
    f: &mut Fonts,
    wp: &Waypoint,
    wp_idx: usize,
    row_idx: usize,
    step_idx: usize,
    vc: char,
) {
    let (bx, by, bw, bh) = (20, 30, 472, 230);
    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_BORDER, 2);

    let meta = cmd_meta(wp.cmd);
    let flbl = FRAME_OPTIONS
        .iter()
        .find(|&&(id, _)| id == wp.frame)
        .map(|&(_, l)| l)
        .unwrap_or("REL (Relative)");
    let hdr = format!(
        "WP #{} EDIT [{}]  | Step: {}",
        wp_idx + 1,
        vehicle_label(vc),
        ED_STEPS[step_idx].0
    );
    c.fill_rect(bx + 2, by + 2, bw - 4, 22, COL_SEL_FILL);
    c.draw_text(f, FontSize::Md, &hdr, bx + 10, by + 5, COL_WHITE);

    let pl = meta.param_labels;
    let rows: Vec<(String, String, bool)> = vec![
        ("Command".into(), format!("{} ({})", meta.full, wp.cmd), true),
        ("Frame".into(), flbl.into(), meta.has_pos),
        (format!("P1 {}", pl[0]), format!("{:.2}", wp.p1), pl[0] != "Empty"),
        (format!("P2 {}", pl[1]), format!("{:.2}", wp.p2), pl[1] != "Empty"),
        (format!("P3 {}", pl[2]), format!("{:.2}", wp.p3), pl[2] != "Empty"),
        (format!("P4 {}", pl[3]), format!("{:.2}", wp.p4), pl[3] != "Empty"),
        ("Alt (m)".into(), format!("{:.1}", wp.alt), meta.has_pos),
        ("Lat (deg)".into(), format!("{:.6}", wp.lat), meta.has_pos),
        ("Lon (deg)".into(), format!("{:.6}", wp.lon), meta.has_pos),
    ];

    for (i, (lbl, val, active)) in rows.iter().enumerate() {
        let y = by + 29 + (i as i32) * 19;
        let is_s = i == row_idx;
        if is_s {
            c.fill_rect(bx + 8, y - 1, bw - 16, 18, COL_SEL_FILL);
            c.stroke_rect(bx + 8, y - 1, bw - 16, 18, COL_GOLD, 1);
        }
        let lcol = if is_s || *active { COL_WHITE } else { COL_DIM };
        let vcol = if is_s {
            COL_YELLOW_HI
        } else if *active {
            COL_CYAN_TEXT
        } else {
            COL_DIM
        };
        c.draw_text(f, FontSize::Sm, &format!("{:<18}", trunc_chars(lbl, 18)), bx + 12, y + 1, lcol);
        c.draw_text(f, FontSize::Sm, &trunc_chars(val, 34), bx + 164, y + 1, vcol);
    }

    c.draw_line(bx + 8, by + 210, bx + bw - 8, by + 210, Rgb(51, 65, 85), 1);
    c.draw_text(
        f,
        FontSize::Xs,
        "U/D:Baris  L/R:Ubah  A:Cmd/Ketik  L1/R1:Step  X:Nol  B:Tutup",
        bx + 12,
        by + 214,
        COL_MUTED,
    );
}

pub fn draw_cmd_picker(
    c: &mut Canvas,
    f: &mut Fonts,
    cmds: &[CmdMeta],
    sel_idx: usize,
    filter_mode: &str,
    vc: char,
    custom_id: u16,
) {
    let (bx, by, bw, bh) = (24, 28, 464, 232);
    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_BORDER, 2);

    c.draw_text(
        f,
        FontSize::Md,
        &format!("PILIH MAV_CMD [Wahana: {}]", vehicle_label(vc)),
        bx + 10,
        by + 6,
        COL_GOLD,
    );

    let mut fx = bx + 10;
    for fm in PICKER_FILTERS {
        let is_f = fm == filter_mode;
        let tw = f.measure_width(FontSize::Xs, fm) + 10;
        let bg = if is_f { COL_SEL_FILL } else { Rgb(30, 41, 59) };
        let bdr = if is_f { COL_GOLD } else { Rgb(51, 65, 85) };
        c.fill_rect(fx, by + 26, tw, 16, bg);
        c.stroke_rect(fx, by + 26, tw, 16, bdr, 1);
        c.draw_text(
            f,
            FontSize::Xs,
            fm,
            fx + 5,
            by + 28,
            if is_f { COL_YELLOW_HI } else { COL_MUTED },
        );
        fx += tw + 5;
    }

    if filter_mode == "CUSTOM" {
        let meta = cmd_meta(custom_id);
        c.fill_rect(bx + 12, by + 62, bw - 24, 30, COL_SEL_FILL);
        c.stroke_rect(bx + 12, by + 62, bw - 24, 30, COL_GOLD, 1);
        c.draw_text(
            f,
            FontSize::Md,
            &format!("Custom MAV_CMD ID:  <  {}  >", custom_id),
            bx + 22,
            by + 69,
            COL_WHITE,
        );
        c.draw_text(
            f,
            FontSize::Sm,
            &format!("Nama: {}", meta.full),
            bx + 16,
            by + 106,
            COL_YELLOW_HI,
        );
        let pl = meta.param_labels;
        let plbl = format!("P1:{} | P2:{} | P3:{} | P4:{}", pl[0], pl[1], pl[2], pl[3]);
        c.draw_text(f, FontSize::Xs, &trunc_chars(&plbl, 64), bx + 16, by + 130, COL_CYAN_TEXT);
        c.draw_text(
            f,
            FontSize::Xs,
            "L/R:+/-1   L2/R2:+/-100   Y/SEL:Ketik ID   A:Pakai   B:Batal",
            bx + 16,
            by + 214,
            COL_MUTED,
        );
        return;
    }

    let vis = 8usize;
    let start = if cmds.len() <= vis {
        0
    } else {
        sel_idx.saturating_sub(vis / 2).min(cmds.len() - vis)
    };
    for (k, row) in cmds.iter().skip(start).take(vis).enumerate() {
        let idx = start + k;
        let y = by + 48 + (k as i32) * 20;
        let is_s = idx == sel_idx;
        if is_s {
            c.fill_rect(bx + 8, y - 1, bw - 16, 18, COL_SEL_FILL);
            c.stroke_rect(bx + 8, y - 1, bw - 16, 18, COL_GOLD, 1);
        }
        let mut vtags = Vec::new();
        for ch in ['P', 'V', 'C', 'R'] {
            if row.vehicles.contains(ch) {
                vtags.push(ch.to_string());
            }
        }
        let line = format!("{:5} {:<32} [{}]", row.id, trunc_chars(row.full, 32), vtags.join("/"));
        c.draw_text(
            f,
            FontSize::Xs,
            &trunc_chars(&line, 62),
            bx + 12,
            y + 2,
            if is_s { COL_YELLOW_HI } else { COL_TEXT },
        );
    }

    c.draw_line(bx + 8, by + 210, bx + bw - 8, by + 210, Rgb(51, 65, 85), 1);
    let p_txt = if let Some(row) = cmds.get(sel_idx) {
        let parts: Vec<String> = row
            .param_labels
            .iter()
            .enumerate()
            .filter(|(_, l)| **l != "Empty")
            .map(|(i, l)| format!("P{}:{}", i + 1, l))
            .collect();
        let p = if parts.is_empty() {
            "Tanpa parameter tambahan".to_string()
        } else {
            parts.join(" | ")
        };
        format!("{} | L1/R1:Filter A:OK", p)
    } else {
        "Kosong | L1/R1:Filter B:Tutup".to_string()
    };
    c.draw_text(f, FontSize::Xs, &trunc_chars(&p_txt, 66), bx + 12, by + 214, COL_YELLOW_HI);
}

pub fn draw_numpad(
    c: &mut Canvas,
    f: &mut Fonts,
    title: &str,
    buf: &str,
    sel_r: usize,
    sel_c: usize,
    fresh: bool,
) {
    let (bx, by, bw, bh) = (106, 32, 300, 226);
    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_GOLD, 2);
    c.draw_text(f, FontSize::Sm, &trunc_chars(title, 34), bx + 12, by + 7, COL_GOLD);

    c.fill_rect(bx + 12, by + 27, bw - 24, 30, Rgb(10, 15, 28));
    c.stroke_rect(bx + 12, by + 27, bw - 24, 30, COL_DIM, 1);
    let shown = if buf.is_empty() { "0" } else { buf };
    let disp = format!("{}_", shown);
    let start_i = disp.len().saturating_sub(18);
    c.draw_text(f, FontSize::Md, &disp[start_i..], bx + 20, by + 35, COL_WHITE);
    if fresh {
        let w = f.measure_width(FontSize::Xs, "[GANTI]");
        c.draw_text(f, FontSize::Xs, "[GANTI]", bx + bw - 18 - w, by + 36, COL_MUTED);
    }

    let (gx0, gy0, cw, ch, gap) = (bx + 12, by + 65, 65, 31, 5);
    for (r_i, row_keys) in NUMPAD_ROWS.iter().enumerate() {
        for (c_i, klbl) in row_keys.iter().enumerate() {
            let kx = gx0 + (c_i as i32) * (cw + gap);
            let ky = gy0 + (r_i as i32) * (ch + gap);
            let is_s = r_i == sel_r && c_i == sel_c;
            let (kbg, kbdr, kfg) = if is_s {
                (COL_SEL_FILL, COL_GOLD, COL_YELLOW_HI)
            } else if *klbl == "OK" {
                (COL_GREEN_BG, COL_GREEN, Rgb(220, 252, 231))
            } else if *klbl == "BTL" {
                (COL_RED_BG, COL_RED, Rgb(254, 226, 226))
            } else {
                (Rgb(30, 41, 59), COL_BORDER, COL_TEXT)
            };
            c.fill_rect(kx, ky, cw, ch, kbg);
            c.stroke_rect(kx, ky, cw, ch, kbdr, if is_s { 2 } else { 1 });
            let tw = f.measure_width(FontSize::Sm, klbl);
            c.draw_text(f, FontSize::Sm, klbl, kx + (cw - tw) / 2, ky + 9, kfg);
        }
    }
    c.draw_text(
        f,
        FontSize::Xs,
        "D-Pad:Pilih  A:Tekan  X:Hapus  Y:OK  B:Batal",
        bx + 12,
        by + 209,
        COL_MUTED,
    );
}

pub fn draw_survey_dialog(
    c: &mut Canvas,
    f: &mut Fonts,
    scfg: &SurveyConfig,
    poly_count: usize,
    row_idx: usize,
    est_wps: usize,
) {
    let (bx, by, bw, bh) = (56, 32, 400, 228);
    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_GOLD, 2);
    c.draw_text(
        f,
        FontSize::Sm,
        &format!("AUTO-WP SURVEY GRID (POLYGON: {} TITIK)", poly_count),
        bx + 12,
        by + 8,
        COL_GOLD,
    );

    let mode_lbl = if scfg.replace {
        "Ganti Semua WP Misi"
    } else {
        "Tambah ke Akhir Misi"
    };
    let cam_lbl = if scfg.cam_trigg > 0.0 {
        format!("{} m (DO_206)", format_edit_num(scfg.cam_trigg, 1))
    } else {
        "OFF (0 m)".into()
    };
    let rows = [
        ("Altitude (m)", format!("{} m", format_edit_num(scfg.alt, 1))),
        ("Jarak Jalur (m)", format!("{} m", format_edit_num(scfg.spacing, 1))),
        ("Sudut Grid (deg)", format!("{} deg", format_edit_num(scfg.angle, 1))),
        ("Overshoot (m)", format!("{} m", format_edit_num(scfg.overshoot, 1))),
        ("Cam Trigger (m)", cam_lbl),
        ("Mode Hasil WP", mode_lbl.into()),
        ("[>> GENERATE AUTO-WP <<]", format!("Buat {} WP sekarang", est_wps)),
    ];

    for (i, (lbl, val)) in rows.iter().enumerate() {
        let y = by + 31 + (i as i32) * 21;
        let is_s = i == row_idx;
        if is_s {
            c.fill_rect(bx + 8, y - 1, bw - 16, 19, COL_SEL_FILL);
            c.stroke_rect(bx + 8, y - 1, bw - 16, 19, COL_GOLD, 1);
        } else if i == 6 {
            c.fill_rect(bx + 8, y - 1, bw - 16, 19, COL_GREEN_BG);
        }
        let lcol = if is_s && i == 6 {
            COL_YELLOW_HI
        } else if is_s {
            COL_WHITE
        } else {
            COL_TEXT
        };
        let vcol = if i == 6 {
            COL_GREEN
        } else if is_s {
            COL_YELLOW_HI
        } else {
            COL_CYAN_TEXT
        };
        c.draw_text(f, FontSize::Sm, &trunc_chars(lbl, 24), bx + 14, y + 2, lcol);
        c.draw_text(f, FontSize::Sm, &trunc_chars(val, 22), bx + 210, y + 2, vcol);
    }

    let est_txt = if scfg.cam_trigg > 0.0 && est_wps > 0 {
        format!("Estimasi hasil: {} WP (Nav + CamTrigg)", est_wps)
    } else {
        format!("Estimasi hasil: {} WP Survey", est_wps)
    };
    c.draw_text(
        f,
        FontSize::Xs,
        &est_txt,
        bx + 12,
        by + 184,
        if est_wps > 0 { COL_GREEN } else { COL_RED },
    );
    c.draw_line(bx + 8, by + 203, bx + bw - 8, by + 203, Rgb(51, 65, 85), 1);
    c.draw_text(
        f,
        FontSize::Xs,
        "U/D:Baris  L/R:Ubah  A:Numpad/Eksekusi  B:Tutup",
        bx + 12,
        by + 209,
        COL_MUTED,
    );
}

pub fn action_modes_for(vc: char) -> &'static [&'static str] {
    match vc {
        'C' => &["STABILIZE", "ALT_HOLD", "LOITER", "AUTO", "RTL", "GUIDED", "LAND"],
        'R' => &["MANUAL", "AUTO", "RTL", "GUIDED"],
        'P' => &["MANUAL", "STABILIZE", "FBWA", "LOITER", "AUTO", "RTL", "GUIDED"],
        _ => &["MANUAL", "FBWA", "QSTABILIZE", "QHOVER", "QLOITER", "QLAND", "QRTL", "AUTO", "GUIDED", "RTL"],
    }
}

pub fn draw_actions_dialog(
    c: &mut Canvas,
    f: &mut Fonts,
    st: &TelemetryState,
    row_idx: usize,
    mode_idx: usize,
    guided_alt: f64,
    jump_wp: u16,
    confirm_arm: bool,
) {
    let (bx, by, bw, bh) = (56, 36, 400, 214);
    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_GOLD, 2);
    c.draw_text(
        f,
        FontSize::Sm,
        &format!("ACTIONS & KENDALI [{}]", vehicle_label(st.vehicle_class)),
        bx + 12,
        by + 8,
        COL_GOLD,
    );

    let modes = action_modes_for(st.vehicle_class);
    let arm_lbl = if confirm_arm {
        if st.armed { "TEKAN A LAGI -> DISARM!" } else { "TEKAN A LAGI -> ARM MOTOR!" }
    } else if st.armed {
        "DISARM (Nonaktif Motor)"
    } else {
        "ARM (Aktifkan Motor)"
    };
    let rows = [
        ("Arm / Disarm", arm_lbl.to_string()),
        ("Set Flight Mode", format!("< {} > (A:Kirim)", modes[mode_idx % modes.len()])),
        ("Fly To Kursor (GUIDED)", format!("Alt: {}m (A:Go X:Ketik)", guided_alt as i32)),
        ("Set Current WP (Jump)", format!("WP #{} (L/R/X:Ubah A:Go)", jump_wp)),
        ("Trigger Camera (DO_203)", "Kirim Capture 1 Frame".into()),
        ("Force Pre-Arm Refresh", "Minta ulang STATUS & HOME".into()),
    ];

    for (i, (lbl, val)) in rows.iter().enumerate() {
        let y = by + 32 + (i as i32) * 23;
        let is_s = i == row_idx;
        if is_s {
            let fill = if i == 0 && confirm_arm { COL_RED_BG } else { COL_SEL_FILL };
            c.fill_rect(bx + 8, y - 1, bw - 16, 20, fill);
            c.stroke_rect(bx + 8, y - 1, bw - 16, 20, COL_GOLD, 1);
        }
        let vcol = if i == 0 && confirm_arm {
            COL_RED
        } else if is_s {
            COL_YELLOW_HI
        } else {
            COL_CYAN_TEXT
        };
        c.draw_text(f, FontSize::Sm, lbl, bx + 14, y + 2, COL_WHITE);
        c.draw_text(f, FontSize::Sm, &trunc_chars(val, 26), bx + 196, y + 2, vcol);
    }

    c.draw_line(bx + 8, by + 186, bx + bw - 8, by + 186, Rgb(51, 65, 85), 1);
    c.draw_text(
        f,
        FontSize::Xs,
        "U/D:Pilih  L/R:UbahNilai  X:Numpad  A:Eksekusi  B:Tutup",
        bx + 12,
        by + 193,
        COL_MUTED,
    );
}
