use crate::canvas::{Canvas, FontSize, Fonts, Rect};
use crate::geo::compute_leg_stats;
use crate::types::*;
use crate::ui::trunc_chars;

pub fn fmt_num(val: f64) -> String {
    if (val - val.round()).abs() < 1e-3 && val.abs() < 100_000.0 {
        format!("{}", val.round() as i64)
    } else {
        format!("{:.1}", val)
    }
}

pub fn draw_mission_grid(
    c: &mut Canvas,
    f: &mut Fonts,
    plan_wps: &[Waypoint],
    sel_wp: usize,
    home_lat: f64,
    home_lon: f64,
    home_alt: f64,
    st: &TelemetryState,
    cfg: &Config,
) {
    c.fill_rect(0, 24, SCREEN_W, SCREEN_H - 42, COL_BG);
    let (legs, total_m) = compute_leg_stats(plan_wps, home_lat, home_lon, home_alt);
    let v_lbl = vehicle_label(st.vehicle_class);
    let status_lbl = if st.connected { "FC CONNECTED" } else { "OFFLINE DRAFT" };
    let hdr_txt = format!(
        "MISSION REVIEW | WP:{} | Dist:{:.0}m | {} | DefAlt:{}m | {}",
        plan_wps.len(),
        total_m,
        v_lbl,
        cfg.default_alt as i32,
        status_lbl
    );
    c.fill_rect(0, 24, SCREEN_W, 17, Rgb(22, 30, 44));
    c.draw_text(f, FontSize::Xs, &trunc_chars(&hdr_txt, 74), 6, 27, COL_GOLD);

    let cols: [(&str, i32); 11] = [
        ("#", 4),
        ("CMD", 24),
        ("P1", 104),
        ("P2", 142),
        ("P3", 180),
        ("P4", 218),
        ("ALT", 256),
        ("FRM", 296),
        ("DIST", 336),
        ("AZ", 378),
        ("ANG", 408),
    ];
    c.fill_rect(0, 41, SCREEN_W, 16, Rgb(30, 41, 59));
    for (title, cx) in cols {
        c.draw_text(f, FontSize::Xs, title, cx, 43, COL_MUTED);
    }

    if plan_wps.is_empty() {
        c.draw_text(
            f,
            FontSize::Md,
            "Mission empty. Press SELECT for Map then A (+WP)",
            56,
            106,
            COL_MUTED,
        );
    } else {
        let vis = 8usize;
        let start = if plan_wps.len() <= vis {
            0
        } else {
            sel_wp.saturating_sub(vis / 2).min(plan_wps.len() - vis)
        };
        for (k, wp) in plan_wps.iter().skip(start).take(vis).enumerate() {
            let idx = start + k;
            let y = 59 + (k as i32) * 17;
            let is_s = idx == sel_wp;
            if is_s {
                c.fill_rect(2, y - 1, SCREEN_W - 4, 16, COL_SEL_FILL);
                c.stroke_rect(2, y - 1, SCREEN_W - 4, 16, COL_GOLD, 1);
            }
            let meta = cmd_meta(wp.cmd);
            let flbl = frame_short_label(wp.frame);
            let (d_s, az_s, ang_s) = if let Some(leg) = legs[idx] {
                (
                    format!("{}m", leg.dist_m.round() as i64),
                    format!("{:03}", leg.az_deg.round() as i64),
                    format!("{:+.1}", leg.glide_deg),
                )
            } else {
                ("--".into(), "--".into(), "--".into())
            };
            let alt_s = if meta.has_pos {
                format!("{}m", wp.alt.round() as i64)
            } else {
                "--".into()
            };
            let rc = if is_s { COL_WHITE } else { COL_TEXT };
            c.draw_text(f, FontSize::Xs, &format!("{:>2}", idx + 1), cols[0].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(meta.short, 10), cols[1].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(&fmt_num(wp.p1 as f64), 5), cols[2].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(&fmt_num(wp.p2 as f64), 5), cols[3].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(&fmt_num(wp.p3 as f64), 5), cols[4].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(&fmt_num(wp.p4 as f64), 5), cols[5].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(&alt_s, 5), cols[6].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(flbl, 4), cols[7].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(&d_s, 6), cols[8].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(&az_s, 4), cols[9].1, y + 1, rc);
            c.draw_text(f, FontSize::Xs, &trunc_chars(&ang_s, 6), cols[10].1, y + 1, rc);
        }
    }

    c.fill_rect(4, 198, SCREEN_W - 8, 68, COL_PANEL_DARK);
    c.stroke_rect(4, 198, SCREEN_W - 8, 68, COL_BORDER, 1);
    if let Some(swp) = plan_wps.get(sel_wp) {
        let meta = cmd_meta(swp.cmd);
        let pl = meta.param_labels;
        let (dist_s, az_s, ang_s) = if let Some(leg) = legs.get(sel_wp).copied().flatten() {
            (
                format!("{}m", leg.dist_m.round() as i64),
                format!("{:03}", leg.az_deg.round() as i64),
                format!("{:+.1} deg", leg.glide_deg),
            )
        } else {
            ("--".into(), "--".into(), "--".into())
        };
        let l1 = format!(
            "WP#{} {}  Lat:{:.6}  Lon:{:.6}",
            sel_wp + 1,
            meta.full,
            swp.lat,
            swp.lon
        );
        let l2 = format!(
            "P1({}):{:.1} P2({}):{:.1} P3({}):{:.1} P4({}):{:.1}",
            trunc_chars(pl[0], 7),
            swp.p1,
            trunc_chars(pl[1], 7),
            swp.p2,
            trunc_chars(pl[2], 6),
            swp.p3,
            trunc_chars(pl[3], 6),
            swp.p4
        );
        let l3 = format!(
            "Dist:{}  AZ:{}  Angle:{} | Home:{:.4},{:.4}",
            dist_s, az_s, ang_s, home_lat, home_lon
        );
        let l4 = if st.connected {
            "STATUS: FC CONNECTED - Ready to Write WPs (START -> Write)"
        } else {
            "STATUS: OFFLINE DRAFT - Review/Save OK, connect FC then Write"
        };
        c.draw_text(f, FontSize::Xs, &trunc_chars(&l1, 72), 8, 203, COL_YELLOW_HI);
        c.draw_text(f, FontSize::Xs, &trunc_chars(&l2, 72), 8, 219, COL_CYAN_TEXT);
        c.draw_text(f, FontSize::Xs, &trunc_chars(&l3, 72), 8, 235, COL_TEXT);
        c.draw_text(f, FontSize::Xs, l4, 8, 251, if st.connected { COL_GREEN } else { COL_GOLD });
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum PlanSubMode {
    Waypoints,
    PolySurvey,
    FenceRally,
}

#[allow(clippy::too_many_arguments)]
pub fn draw_plan_side_panel(
    c: &mut Canvas,
    f: &mut Fonts,
    rect: Rect,
    sub_mode: PlanSubMode,
    st: &TelemetryState,
    cfg: &Config,
    cursor_lat: f64,
    cursor_lon: f64,
    plan_wps: &[Waypoint],
    sel_wp: usize,
    home_lat: f64,
    home_lon: f64,
    home_alt: f64,
    poly_pts: &[(f64, f64)],
    poly_sel: usize,
    est_survey_wps: usize,
    fence_pts: &[(f64, f64)],
    rally_pts: &[(f64, f64, f64)],
    fr_kind_rally: bool,
    fr_sel: usize,
) {
    c.fill_rect(rect.x, rect.y, rect.w, rect.h, COL_PANEL);
    c.stroke_rect(rect.x, rect.y, rect.w, rect.h, COL_BORDER, 1);

    // Discoverable Sub-Mode Pill Strip at top of right panel
    let sub_pills = [
        ("WP", PlanSubMode::Waypoints, 349, 46),
        ("POLY", PlanSubMode::PolySurvey, 399, 52),
        ("FNCE", PlanSubMode::FenceRally, 455, 52),
    ];
    for (lbl, sm, px, pw) in sub_pills {
        let on = sub_mode == sm;
        c.fill_rect(px, 27, pw, 15, if on { COL_SEL_FILL } else { Rgb(30, 41, 59) });
        c.stroke_rect(px, 27, pw, 15, if on { COL_GOLD } else { Rgb(51, 65, 85) }, 1);
        let tw = f.measure_width(FontSize::Xs, lbl);
        c.draw_text(
            f,
            FontSize::Xs,
            lbl,
            px + (pw - tw) / 2,
            29,
            if on { COL_YELLOW_HI } else { COL_MUTED },
        );
    }

    match sub_mode {
        PlanSubMode::PolySurvey => {
            c.draw_text(
                f,
                FontSize::Xs,
                &format!("Pts:{} -> Est {} WPs", poly_pts.len(), est_survey_wps),
                352,
                46,
                if est_survey_wps > 0 { COL_GREEN } else { COL_POLY },
            );
            c.draw_text(f, FontSize::Xs, &format!("{:.5},{:.4}", cursor_lat, cursor_lon), 352, 59, COL_MUTED);
            let vis = 8usize;
            let start = if poly_pts.len() <= vis {
                0
            } else {
                poly_sel.saturating_sub(3).min(poly_pts.len() - vis)
            };
            for (k, &(la, lo)) in poly_pts.iter().skip(start).take(vis).enumerate() {
                let idx = start + k;
                let y = 76 + (k as i32) * 19;
                let is_s = idx == poly_sel;
                if is_s {
                    c.fill_rect(348, y - 2, 160, 17, COL_SEL_FILL);
                    c.stroke_rect(348, y - 2, 160, 17, COL_GOLD, 1);
                }
                c.draw_text(
                    f,
                    FontSize::Xs,
                    &format!("P{} {:.4},{:.4}", idx + 1, la, lo),
                    352,
                    y,
                    if is_s { COL_YELLOW_HI } else { COL_WHITE },
                );
            }
            c.draw_text(f, FontSize::Xs, "A:+Point X:Del B:Grid", 352, 234, COL_GOLD);
            c.draw_text(f, FontSize::Xs, "START:Menu SEL:Table", 352, 249, COL_MUTED);
        }
        PlanSubMode::FenceRally => {
            let mode_s = if fr_kind_rally {
                format!("Active:RALLY ({}/{})", fence_pts.len(), rally_pts.len())
            } else {
                format!("Active:FENCE ({}/{})", fence_pts.len(), rally_pts.len())
            };
            c.draw_text(f, FontSize::Xs, &mode_s, 352, 46, if fr_kind_rally { COL_GREEN } else { COL_ORANGE });
            c.draw_text(f, FontSize::Xs, "L1/R1:Toggle Fence/Rally", 352, 59, COL_MUTED);
            if !fr_kind_rally {
                let vis = 8usize;
                let start = if fence_pts.len() <= vis {
                    0
                } else {
                    fr_sel.saturating_sub(3).min(fence_pts.len() - vis)
                };
                for (k, &(la, lo)) in fence_pts.iter().skip(start).take(vis).enumerate() {
                    let idx = start + k;
                    let y = 76 + (k as i32) * 19;
                    let is_s = idx == fr_sel;
                    if is_s {
                        c.fill_rect(348, y - 2, 160, 17, COL_SEL_FILL);
                        c.stroke_rect(348, y - 2, 160, 17, COL_GOLD, 1);
                    }
                    c.draw_text(f, FontSize::Xs, &format!("F{} {:.4},{:.4}", idx + 1, la, lo), 352, y, COL_WHITE);
                }
            } else {
                let vis = 8usize;
                let start = if rally_pts.len() <= vis {
                    0
                } else {
                    fr_sel.saturating_sub(3).min(rally_pts.len() - vis)
                };
                for (k, &(la, lo, alt)) in rally_pts.iter().skip(start).take(vis).enumerate() {
                    let idx = start + k;
                    let y = 76 + (k as i32) * 19;
                    let is_s = idx == fr_sel;
                    if is_s {
                        c.fill_rect(348, y - 2, 160, 17, COL_SEL_FILL);
                        c.stroke_rect(348, y - 2, 160, 17, COL_GOLD, 1);
                    }
                    c.draw_text(f, FontSize::Xs, &format!("R{} {:.3},{:.3} {}m", idx + 1, la, lo, alt as i32), 352, y, COL_WHITE);
                }
            }
            c.draw_text(f, FontSize::Xs, "A:+Point X:Del B:WriteFC", 352, 234, COL_GOLD);
            c.draw_text(f, FontSize::Xs, "START:Menu SEL:Table", 352, 249, COL_MUTED);
        }
        PlanSubMode::Waypoints => {
            let v_lbl = vehicle_label(st.vehicle_class);
            let (legs, total_m) = compute_leg_stats(plan_wps, home_lat, home_lon, home_alt);
            c.draw_text(
                f,
                FontSize::Xs,
                &format!("WP:{} {} Tot:{:.0}m", plan_wps.len(), trunc_chars(v_lbl, 4), total_m),
                352,
                46,
                COL_CYAN_TEXT,
            );
            c.draw_text(f, FontSize::Xs, &format!("{:.5},{:.4}", cursor_lat, cursor_lon), 352, 59, COL_MUTED);

            let vis = 8usize;
            let start = if plan_wps.len() <= vis {
                0
            } else {
                sel_wp.saturating_sub(3).min(plan_wps.len() - vis)
            };
            for (k, wp) in plan_wps.iter().skip(start).take(vis).enumerate() {
                let idx = start + k;
                let y = 76 + (k as i32) * 19;
                let meta = cmd_meta(wp.cmd);
                let val_txt = if meta.has_pos {
                    format!("{}m", wp.alt.round() as i64)
                } else {
                    format!("P1:{}", wp.p1.round() as i64)
                };
                if idx == sel_wp {
                    c.fill_rect(348, y - 2, 160, 17, COL_SEL_FILL);
                    c.stroke_rect(348, y - 2, 160, 17, COL_GOLD, 1);
                }
                let line = format!("#{} {} {}", idx + 1, trunc_chars(meta.short, 8), val_txt);
                c.draw_text(f, FontSize::Xs, &trunc_chars(&line, 24), 352, y, COL_WHITE);
            }

            if let Some(swp) = plan_wps.get(sel_wp) {
                let flbl = frame_short_label(swp.frame);
                let info = if let Some(leg) = legs.get(sel_wp).copied().flatten() {
                    format!("{} D:{}m A:{:+.1}d", flbl, leg.dist_m.round() as i64, leg.glide_deg)
                } else {
                    format!("{} DO P1:{}", flbl, swp.p1.round() as i64)
                };
                c.draw_text(f, FontSize::Xs, &trunc_chars(&info, 24), 352, 234, COL_CYAN_TEXT);
                c.draw_text(f, FontSize::Xs, "B:Detail  SEL:Tabel", 352, 249, COL_GOLD);
            } else {
                c.draw_text(f, FontSize::Xs, "A:+WP  SEL:Tabel", 352, 249, COL_GOLD);
            }
        }
    }
}
