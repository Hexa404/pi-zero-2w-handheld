use crate::types::{cmd_meta, normalize_frame, SurveyConfig, Waypoint};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fs;
use std::path::Path;

pub fn haversine_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let r = 6_371_000.0_f64;
    let phi1 = lat1.to_radians();
    let phi2 = lat2.to_radians();
    let dphi = (lat2 - lat1).to_radians();
    let dlam = (lon2 - lon1).to_radians();
    let a = (dphi / 2.0).sin().powi(2) + phi1.cos() * phi2.cos() * (dlam / 2.0).sin().powi(2);
    r * 2.0 * a.sqrt().atan2((1.0 - a).max(0.0).sqrt())
}

pub fn bearing_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let phi1 = lat1.to_radians();
    let phi2 = lat2.to_radians();
    let dlam = (lon2 - lon1).to_radians();
    let y = dlam.sin() * phi2.cos();
    let x = phi1.cos() * phi2.sin() - phi1.sin() * phi2.cos() * dlam.cos();
    (y.atan2(x).to_degrees() + 360.0) % 360.0
}

pub fn deg2num(lat: f64, lon: f64, zoom: u8) -> (f64, f64) {
    let lat_clamped = lat.clamp(-85.0511, 85.0511);
    let lat_rad = lat_clamped.to_radians();
    let n = (1_u64 << zoom) as f64;
    let x = (lon + 180.0) / 360.0 * n;
    let y = (1.0 - (lat_rad.tan() + 1.0 / lat_rad.cos()).ln() / PI) / 2.0 * n;
    (x, y)
}

pub fn num2deg(xtile: f64, ytile: f64, zoom: u8) -> (f64, f64) {
    let n = (1_u64 << zoom) as f64;
    let lon = xtile / n * 360.0 - 180.0;
    let lat = (PI * (1.0 - 2.0 * ytile / n)).sinh().atan().to_degrees();
    (lat, lon)
}

pub fn latlon_to_screen(
    lat: f64,
    lon: f64,
    center_lat: f64,
    center_lon: f64,
    zoom: u8,
    rx: i32,
    ry: i32,
    rw: i32,
    rh: i32,
) -> (i32, i32) {
    let (cx, cy) = deg2num(center_lat, center_lon, zoom);
    let (px, py) = deg2num(lat, lon, zoom);
    let sx = rx + (rw as f64 / 2.0 + (px - cx) * 256.0) as i32;
    let sy = ry + (rh as f64 / 2.0 + (py - cy) * 256.0) as i32;
    (sx, sy)
}

#[derive(Clone, Copy, Debug)]
pub struct LegStat {
    pub dist_m: f64,
    pub az_deg: f64,
    pub glide_deg: f64,
}

pub fn compute_leg_stats(
    wps: &[Waypoint],
    home_lat: f64,
    home_lon: f64,
    home_alt: f64,
) -> (Vec<Option<LegStat>>, f64) {
    let mut prev_lat = home_lat;
    let mut prev_lon = home_lon;
    let mut prev_alt = home_alt;
    let mut legs = Vec::with_capacity(wps.len());
    let mut total_m = 0.0;

    for w in wps {
        let meta = cmd_meta(w.cmd);
        let has_coord = w.lat.abs() > 1e-4 || w.lon.abs() > 1e-4;
        if meta.has_pos && has_coord {
            let d = haversine_m(prev_lat, prev_lon, w.lat, w.lon);
            let az = if d > 0.5 {
                bearing_deg(prev_lat, prev_lon, w.lat, w.lon)
            } else {
                0.0
            };
            let dz = w.alt - prev_alt;
            let ang = if d > 0.5 { dz.atan2(d).to_degrees() } else { 0.0 };
            legs.push(Some(LegStat {
                dist_m: d,
                az_deg: az,
                glide_deg: ang,
            }));
            total_m += d;
            prev_lat = w.lat;
            prev_lon = w.lon;
            prev_alt = w.alt;
        } else {
            legs.push(None);
        }
    }
    (legs, total_m)
}

/// Generate Mission Planner-style boustrophedon (lawnmower) survey waypoints inside a polygon.
pub fn generate_polygon_survey(
    poly_pts: &[(f64, f64)],
    cfg: &SurveyConfig,
    default_frame: u8,
) -> Vec<Waypoint> {
    if poly_pts.len() < 3 {
        return Vec::new();
    }
    let alt = cfg.alt.max(1.0);
    let spacing = cfg.spacing.max(2.0);
    let angle = cfg.angle.rem_euclid(360.0);
    let overshoot = cfg.overshoot.max(0.0);
    let cam_trigg = cfg.cam_trigg.max(0.0);

    let lat0: f64 = poly_pts.iter().map(|p| p.0).sum::<f64>() / poly_pts.len() as f64;
    let lon0: f64 = poly_pts.iter().map(|p| p.1).sum::<f64>() / poly_pts.len() as f64;
    let m_lat = 111_319.9_f64;
    let m_lon = 111_319.9_f64 * lat0.to_radians().cos().max(0.01);

    let theta = angle.to_radians();
    let (ux, uy) = (theta.sin(), theta.cos());
    let (vx, vy) = (theta.cos(), -theta.sin());

    let poly_sp: Vec<(f64, f64)> = poly_pts
        .iter()
        .map(|&(plat, plon)| {
            let x = (plon - lon0) * m_lon;
            let y = (plat - lat0) * m_lat;
            (x * vx + y * vy, x * ux + y * uy)
        })
        .collect();

    let s_min = poly_sp.iter().map(|sp| sp.0).fold(f64::INFINITY, f64::min);
    let s_max = poly_sp.iter().map(|sp| sp.0).fold(f64::NEG_INFINITY, f64::max);
    if s_max - s_min < 1.0 {
        return Vec::new();
    }

    let mut scans = Vec::new();
    if (s_max - s_min) <= spacing {
        scans.push((s_min + s_max) * 0.5);
    } else {
        let mut s_cur = s_min + spacing * 0.5;
        while s_cur < s_max - 0.5 {
            scans.push(s_cur);
            s_cur += spacing;
        }
        if scans.is_empty() {
            scans.push((s_min + s_max) * 0.5);
        } else if (s_max - *scans.last().unwrap()) > spacing * 0.65 {
            scans.push(s_max - spacing * 0.3);
        }
    }

    let mut wps = Vec::new();
    let mut lane_idx = 0usize;
    let n = poly_sp.len();
    for s_line in scans {
        let mut hits = Vec::new();
        for i in 0..n {
            let (s0, p0) = poly_sp[i];
            let (s1, p1) = poly_sp[(i + 1) % n];
            if (s0 <= s_line && s_line < s1) || (s1 <= s_line && s_line < s0) {
                let t = (s_line - s0) / (s1 - s0);
                hits.push(p0 + t * (p1 - p0));
            }
        }
        if hits.len() < 2 {
            continue;
        }
        hits.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mut segments = Vec::new();
        for pair in hits.chunks_exact(2) {
            let (pa, pb) = (pair[0], pair[1]);
            if pb - pa >= 1.0 {
                segments.push((pa - overshoot, pb + overshoot));
            }
        }
        if segments.is_empty() {
            continue;
        }
        let ordered: Vec<(f64, f64)> = if lane_idx % 2 == 0 {
            segments
        } else {
            segments.into_iter().rev().map(|(a, b)| (b, a)).collect()
        };
        for (p_start, p_end) in ordered {
            for p_pos in [p_start, p_end] {
                let x = s_line * vx + p_pos * ux;
                let y = s_line * vy + p_pos * uy;
                let wlat = lat0 + (y / m_lat);
                let wlon = lon0 + (x / m_lon);
                wps.push(Waypoint::new(wlat, wlon, alt, 16, default_frame, None));
            }
        }
        lane_idx += 1;
    }

    if !wps.is_empty() && cam_trigg > 0.0 {
        let trig = cam_trigg as f32;
        wps.insert(0, Waypoint::new(0.0, 0.0, 0.0, 206, 2, Some([trig, 0.0, 0.0, 0.0])));
        wps.push(Waypoint::new(0.0, 0.0, 0.0, 206, 2, Some([0.0, 0.0, 0.0, 0.0])));
    }
    wps
}

pub fn save_waypoints_file(
    path: &Path,
    wps: &[Waypoint],
    home_lat: f64,
    home_lon: f64,
    home_alt: f64,
) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut out = String::from("QGC WPL 110\n");
    out.push_str(&format!(
        "0\t1\t0\t16\t0\t0\t0\t0\t{:.7}\t{:.7}\t{:.2}\t1\n",
        home_lat, home_lon, home_alt
    ));
    for (i, w) in wps.iter().enumerate() {
        out.push_str(&format!(
            "{}\t0\t{}\t{}\t{}\t{}\t{}\t{}\t{:.7}\t{:.7}\t{:.2}\t1\n",
            i + 1,
            w.frame,
            w.cmd,
            w.p1,
            w.p2,
            w.p3,
            w.p4,
            w.lat,
            w.lon,
            w.alt
        ));
    }
    fs::write(path, out)
}

pub fn load_waypoints_file(path: &Path) -> std::io::Result<(Vec<Waypoint>, Option<(f64, f64, f64)>)> {
    let raw = fs::read_to_string(path)?;
    let mut lines = raw.lines();
    let header = lines.next().unwrap_or("").trim();
    if !header.starts_with("QGC WPL") {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "Invalid QGC WPL header",
        ));
    }
    let mut wps = Vec::new();
    let mut home = None;
    for line in lines {
        let s = line.trim();
        if s.is_empty() || s.starts_with('#') {
            continue;
        }
        let cols: Vec<&str> = s.split('\t').collect();
        if cols.len() < 11 {
            continue;
        }
        let seq: usize = cols[0].parse().unwrap_or(999);
        let cur: u8 = cols[1].parse().unwrap_or(0);
        let frame: u8 = cols[2].parse().unwrap_or(6);
        let cmd: u16 = cols[3].parse().unwrap_or(16);
        let p1: f32 = cols[4].parse().unwrap_or(0.0);
        let p2: f32 = cols[5].parse().unwrap_or(0.0);
        let p3: f32 = cols[6].parse().unwrap_or(0.0);
        let p4: f32 = cols[7].parse().unwrap_or(0.0);
        let lat: f64 = cols[8].parse().unwrap_or(0.0);
        let lon: f64 = cols[9].parse().unwrap_or(0.0);
        let alt: f64 = cols[10].parse().unwrap_or(0.0);
        if seq == 0 && cur == 1 {
            home = Some((lat, lon, alt));
        } else {
            wps.push(Waypoint::new(
                lat,
                lon,
                alt,
                cmd,
                normalize_frame(frame),
                Some([p1, p2, p3, p4]),
            ));
        }
    }
    Ok((wps, home))
}

pub fn save_params_file(path: &Path, params: &BTreeMap<String, f32>) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut out = String::from("# PocketGCS / Mission Planner Parameters\n");
    for (k, v) in params {
        if (*v - v.round()).abs() < 1e-6 && v.abs() < 1e7 {
            out.push_str(&format!("{},{}\n", k, v.round() as i64));
        } else {
            out.push_str(&format!("{},{}\n", k, v));
        }
    }
    fs::write(path, out)
}

pub fn load_params_file(path: &Path) -> std::io::Result<Vec<(String, f32)>> {
    let raw = fs::read_to_string(path)?;
    let mut res = Vec::new();
    for line in raw.lines() {
        let s = line.trim();
        if s.is_empty() || s.starts_with('#') {
            continue;
        }
        let sep = if s.contains(',') { ',' } else { '\t' };
        let mut it = s.splitn(2, sep);
        if let (Some(k), Some(vs)) = (it.next(), it.next()) {
            let k = k.trim();
            if let Ok(v) = vs.trim().parse::<f32>() {
                if !k.is_empty() {
                    res.push((k.to_string(), v));
                }
            }
        }
    }
    Ok(res)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_haversine_bearing_and_tiles() {
        let d = haversine_m(-7.7700, 110.3770, -7.7700, 110.3782);
        assert!(d > 125.0 && d < 140.0, "dist was {}", d);
        let az = bearing_deg(-7.7700, 110.3770, -7.7700, 110.3782);
        assert!((az - 90.0).abs() < 1.0, "az was {}", az);
        let (x, y) = deg2num(-7.7956, 110.3695, 16);
        let (rlat, rlon) = num2deg(x, y, 16);
        assert!((rlat + 7.7956).abs() < 1e-6);
        assert!((rlon - 110.3695).abs() < 1e-6);
    }

    #[test]
    fn test_polygon_survey_and_cam_trigger() {
        let poly = vec![
            (-7.7700, 110.3770),
            (-7.7700, 110.3782),
            (-7.7711, 110.3782),
            (-7.7711, 110.3770),
        ];
        let mut cfg = SurveyConfig {
            alt: 60.0,
            spacing: 35.0,
            angle: 0.0,
            overshoot: 15.0,
            cam_trigg: 0.0,
            replace: true,
        };
        let wps_no_cam = generate_polygon_survey(&poly, &cfg, 6);
        assert_eq!(wps_no_cam.len(), 8);
        assert!(wps_no_cam.iter().all(|w| w.cmd == 16 && (w.alt - 60.0).abs() < 1e-3));

        cfg.angle = 45.0;
        cfg.overshoot = 20.0;
        cfg.cam_trigg = 25.0;
        let wps_cam = generate_polygon_survey(&poly, &cfg, 6);
        assert!(wps_cam.len() >= 10);
        assert_eq!(wps_cam.first().unwrap().cmd, 206);
        assert_eq!(wps_cam.first().unwrap().p1, 25.0);
        assert_eq!(wps_cam.last().unwrap().cmd, 206);
        assert_eq!(wps_cam.last().unwrap().p1, 0.0);

        let degen = generate_polygon_survey(&[(-7.77, 110.37), (-7.77, 110.37)], &cfg, 6);
        assert!(degen.is_empty());
    }

    #[test]
    fn test_waypoints_roundtrip_and_leg_stats() {
        let tmp = std::env::temp_dir().join("pocketgcs_test_wps.waypoints");
        let wps = vec![
            Waypoint::new(-7.7950, 110.3705, 45.0, 84, 6, None),
            Waypoint::new(-7.7950, 110.3720, 65.0, 16, 6, Some([2.0, 15.0, 0.0, 90.0])),
        ];
        save_waypoints_file(&tmp, &wps, -7.7956, 110.3695, 0.0).unwrap();
        let (loaded, home) = load_waypoints_file(&tmp).unwrap();
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.len(), 2);
        assert!(home.is_some());
        let (legs, tot) = compute_leg_stats(&loaded, -7.7956, 110.3695, 0.0);
        assert!(tot > 250.0);
        assert!(legs[0].unwrap().glide_deg > 10.0);
        assert!(legs[1].unwrap().glide_deg > 5.0);
    }
}
