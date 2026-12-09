use crate::canvas::{Canvas, FontSize, Fonts};
use crate::params::{param_groups_for, ParamMetaDb};
use crate::types::*;
use crate::ui::dialogs::format_edit_num;
use crate::ui::trunc_chars;

#[allow(clippy::too_many_arguments)]
pub fn draw_params_screen(
    c: &mut Canvas,
    f: &mut Fonts,
    st: &TelemetryState,
    meta_db: &ParamMetaDb,
    filtered_keys: &[String],
    sel_idx: usize,
    group_idx: usize,
    search_str: &str,
) {
    c.fill_rect(0, 24, SCREEN_W, SCREEN_H - 42, COL_BG);

    let groups = param_groups_for(st.vehicle_class);
    let grp_idx = group_idx % groups.len();
    let srch = if search_str.is_empty() { "*" } else { search_str };
    let hdr = format!(
        "PARAMS [{}/{}] | Cari:{}",
        st.params.len(),
        st.params_total.max(st.params.len() as u16),
        srch
    );
    c.fill_rect(0, 24, SCREEN_W, 18, Rgb(22, 30, 44));
    c.draw_text(f, FontSize::Xs, &trunc_chars(&hdr, 28), 6, 27, COL_GOLD);

    // Visual Group Pill Bar (L1/R1, adapted per vehicle)
    let mut px = 196;
    c.draw_text(f, FontSize::Xs, "<", 188, 27, COL_MUTED);
    for offset in 0..5 {
        let g_i = (grp_idx + offset) % groups.len();
        let gname = groups[g_i];
        let is_g = g_i == grp_idx;
        let pw = f.measure_width(FontSize::Xs, gname) + 8;
        if px + pw > SCREEN_W - 14 {
            break;
        }
        c.fill_rect(px, 25, pw, 15, if is_g { COL_SEL_FILL } else { Rgb(30, 41, 59) });
        c.stroke_rect(px, 25, pw, 15, if is_g { COL_GOLD } else { Rgb(51, 65, 85) }, 1);
        c.draw_text(f, FontSize::Xs, gname, px + 4, 27, if is_g { COL_YELLOW_HI } else { COL_MUTED });
        px += pw + 3;
    }
    c.draw_text(f, FontSize::Xs, ">", SCREEN_W - 10, 27, COL_MUTED);

    c.fill_rect(0, 42, SCREEN_W, 15, Rgb(30, 41, 59));
    c.draw_text(f, FontSize::Xs, "PARAMETER", 8, 44, COL_MUTED);
    c.draw_text(f, FontSize::Xs, "NILAI", 176, 44, COL_MUTED);
    c.draw_text(f, FontSize::Xs, "SATUAN / KET", 268, 44, COL_MUTED);

    let vis = 8usize;
    if filtered_keys.is_empty() {
        c.draw_text(f, FontSize::Sm, "Tidak ada parameter cocok (X:Reset cari)", 42, 108, COL_MUTED);
    } else {
        let start = if filtered_keys.len() <= vis {
            0
        } else {
            sel_idx.saturating_sub(vis / 2).min(filtered_keys.len() - vis)
        };
        for (k, pname) in filtered_keys.iter().skip(start).take(vis).enumerate() {
            let idx = start + k;
            let y = 59 + (k as i32) * 17;
            let is_s = idx == sel_idx;
            if is_s {
                c.fill_rect(2, y - 1, SCREEN_W - 4, 16, COL_SEL_FILL);
                c.stroke_rect(2, y - 1, SCREEN_W - 4, 16, COL_GOLD, 1);
            }
            if let Some(pe) = st.params.get(pname) {
                let pcol = if pe.dirty {
                    COL_ORANGE
                } else if is_s {
                    COL_YELLOW_HI
                } else {
                    COL_WHITE
                };
                let val_s = format_edit_num(pe.value as f64, 4);
                let meta_opt = meta_db.lookup(st.vehicle_class, pname);
                let extra = if let Some(m) = meta_opt {
                    if let Some((_, lbl)) = m.values.iter().find(|(v, _)| (*v as f32 - pe.value).abs() < 0.01) {
                        format!("{} ({})", m.units, lbl)
                    } else if !m.units.is_empty() {
                        format!("{} | {}", m.units, m.display)
                    } else {
                        m.display.clone()
                    }
                } else {
                    String::new()
                };
                c.draw_text(f, FontSize::Xs, &trunc_chars(pname, 20), 8, y + 1, pcol);
                c.draw_text(f, FontSize::Xs, &trunc_chars(&val_s, 12), 176, y + 1, if is_s { COL_WHITE } else { COL_CYAN_TEXT });
                c.draw_text(f, FontSize::Xs, &trunc_chars(&extra, 34), 268, y + 1, COL_TEXT);
            }
        }
    }

    // Bottom Mission Planner Parameter Metadata Inspector
    c.fill_rect(4, 198, SCREEN_W - 8, 68, COL_PANEL_DARK);
    c.stroke_rect(4, 198, SCREEN_W - 8, 68, COL_BORDER, 1);
    if let Some(pname) = filtered_keys.get(sel_idx) {
        let meta = meta_db.lookup(st.vehicle_class, pname);
        if let Some(m) = meta {
            let act_tag = if !m.bitmask.is_empty() {
                "[A:Checklist]"
            } else if !m.values.is_empty() {
                "[A:Opsi]"
            } else {
                "[A:Numpad]"
            };
            let top = format!(
                "{} - {} [{} {}]",
                pname,
                m.display,
                if m.units.is_empty() { "-" } else { &m.units },
                if m.range.is_empty() { "" } else { &m.range }
            );
            c.draw_text(f, FontSize::Xs, &trunc_chars(&top, 56), 8, 202, COL_YELLOW_HI);
            let aw = f.measure_width(FontSize::Xs, act_tag);
            c.draw_text(f, FontSize::Xs, act_tag, SCREEN_W - aw - 10, 202, COL_GREEN);
            let mut desc_lines: Vec<String> = Vec::new();
            let mut cur = String::new();
            for word in m.desc.split_whitespace() {
                if cur.len() + word.len() + 1 > 70 {
                    desc_lines.push(cur);
                    cur = word.to_string();
                    if desc_lines.len() >= 3 {
                        break;
                    }
                } else {
                    if !cur.is_empty() {
                        cur.push(' ');
                    }
                    cur.push_str(word);
                }
            }
            if !cur.is_empty() && desc_lines.len() < 3 {
                desc_lines.push(cur);
            }
            for (li, line) in desc_lines.iter().enumerate() {
                c.draw_text(f, FontSize::Xs, line, 8, 218 + (li as i32) * 14, COL_TEXT);
            }
        } else {
            c.draw_text(f, FontSize::Xs, &format!("{} (Metadata offline tidak ditemukan)", pname), 8, 206, COL_MUTED);
        }
    }
}

pub fn draw_enum_picker(
    c: &mut Canvas,
    f: &mut Fonts,
    pname: &str,
    options: &[(i64, String)],
    sel_idx: usize,
) {
    let (bx, by, bw, bh) = (76, 36, 360, 216);
    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_GOLD, 2);
    c.draw_text(f, FontSize::Sm, &format!("PILIH OPSI: {}", pname), bx + 12, by + 8, COL_GOLD);

    let vis = 8usize;
    let start = if options.len() <= vis {
        0
    } else {
        sel_idx.saturating_sub(vis / 2).min(options.len() - vis)
    };
    for (k, (v, lbl)) in options.iter().skip(start).take(vis).enumerate() {
        let idx = start + k;
        let y = by + 32 + (k as i32) * 20;
        let is_s = idx == sel_idx;
        if is_s {
            c.fill_rect(bx + 8, y - 1, bw - 16, 18, COL_SEL_FILL);
            c.stroke_rect(bx + 8, y - 1, bw - 16, 18, COL_GOLD, 1);
        }
        c.draw_text(
            f,
            FontSize::Sm,
            &trunc_chars(&format!("{}: {}", v, lbl), 42),
            bx + 14,
            y + 1,
            if is_s { COL_YELLOW_HI } else { COL_WHITE },
        );
    }
    c.draw_text(f, FontSize::Xs, "U/D:Pilih  A:Simpan ke FC  B:Batal", bx + 12, by + 198, COL_MUTED);
}

pub fn draw_bitmask_dialog(
    c: &mut Canvas,
    f: &mut Fonts,
    pname: &str,
    bits: &[(u8, String)],
    mask_val: u64,
    sel_idx: usize,
) {
    let (bx, by, bw, bh) = (76, 36, 360, 216);
    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_GOLD, 2);
    c.draw_text(
        f,
        FontSize::Sm,
        &format!("BITMASK {} = {}", pname, mask_val),
        bx + 12,
        by + 8,
        COL_GOLD,
    );

    let vis = 8usize;
    let start = if bits.len() <= vis {
        0
    } else {
        sel_idx.saturating_sub(vis / 2).min(bits.len() - vis)
    };
    for (k, (bit, lbl)) in bits.iter().skip(start).take(vis).enumerate() {
        let idx = start + k;
        let y = by + 32 + (k as i32) * 20;
        let is_s = idx == sel_idx;
        let on = (mask_val & (1_u64 << *bit)) != 0;
        if is_s {
            c.fill_rect(bx + 8, y - 1, bw - 16, 18, COL_SEL_FILL);
            c.stroke_rect(bx + 8, y - 1, bw - 16, 18, COL_GOLD, 1);
        }
        let line = format!("[{}] b{:<2} {}", if on { "x" } else { " " }, bit, lbl);
        c.draw_text(
            f,
            FontSize::Sm,
            &trunc_chars(&line, 42),
            bx + 14,
            y + 1,
            if is_s { COL_YELLOW_HI } else if on { COL_GREEN } else { COL_TEXT },
        );
    }
    c.draw_text(f, FontSize::Xs, "A:ToggleBit  Y:KirimFC  X:Numpad  B:Batal", bx + 12, by + 198, COL_MUTED);
}

pub const SEARCH_KEYS: [[&str; 7]; 5] = [
    ["A", "B", "C", "D", "E", "F", "G"],
    ["H", "I", "J", "K", "L", "M", "N"],
    ["O", "P", "Q", "R", "S", "T", "U"],
    ["V", "W", "X", "Y", "Z", "_", "0"],
    ["1", "2", "3", "4", "DEL", "CLR", "OK"],
];

pub fn draw_search_kbd(c: &mut Canvas, f: &mut Fonts, buf: &str, sr: usize, sc: usize) {
    let (bx, by, bw, bh) = (76, 36, 360, 214);
    c.fill_rect(bx, by, bw, bh, COL_PANEL_DARK);
    c.stroke_rect(bx, by, bw, bh, COL_GOLD, 2);
    c.draw_text(f, FontSize::Sm, "CARI PARAMETER (FILTER NAMA)", bx + 12, by + 7, COL_GOLD);

    c.fill_rect(bx + 12, by + 26, bw - 24, 24, Rgb(10, 15, 28));
    c.stroke_rect(bx + 12, by + 26, bw - 24, 24, COL_DIM, 1);
    c.draw_text(f, FontSize::Md, &format!("{}_", buf), bx + 18, by + 30, COL_WHITE);

    let (gx0, gy0, cw, ch, gap) = (bx + 12, by + 57, 45, 24, 4);
    for (r_i, row) in SEARCH_KEYS.iter().enumerate() {
        for (c_i, k) in row.iter().enumerate() {
            let kx = gx0 + (c_i as i32) * (cw + gap);
            let ky = gy0 + (r_i as i32) * (ch + gap);
            let is_s = r_i == sr && c_i == sc;
            let (bg, bdr, fg) = if is_s {
                (COL_SEL_FILL, COL_GOLD, COL_YELLOW_HI)
            } else if *k == "OK" {
                (COL_GREEN_BG, COL_GREEN, COL_WHITE)
            } else {
                (Rgb(30, 41, 59), COL_BORDER, COL_TEXT)
            };
            c.fill_rect(kx, ky, cw, ch, bg);
            c.stroke_rect(kx, ky, cw, ch, bdr, if is_s { 2 } else { 1 });
            let tw = f.measure_width(FontSize::Sm, k);
            c.draw_text(f, FontSize::Sm, k, kx + (cw - tw) / 2, ky + 6, fg);
        }
    }
    c.draw_text(f, FontSize::Xs, "D-Pad:Pilih  A:Tekan  Y:OK  B:Tutup", bx + 12, by + 198, COL_MUTED);
}
