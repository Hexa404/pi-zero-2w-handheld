use crate::types::{ParamEntry, ParamMeta};
use serde::Deserialize;
use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::path::Path;

#[derive(Deserialize)]
struct RawMetaItem {
    #[serde(default)]
    d: String,
    #[serde(default)]
    s: String,
    #[serde(default)]
    u: String,
    #[serde(default)]
    r: String,
    #[serde(default)]
    v: String,
    #[serde(default)]
    b: String,
}

pub struct ParamMetaDb {
    by_vehicle: HashMap<String, HashMap<String, ParamMeta>>,
}

impl ParamMetaDb {
    pub fn load() -> Self {
        let candidates = [
            Path::new("/opt/pocketgcs/params_meta.json"),
            Path::new("assets/params_meta.json"),
            Path::new("pocketgcs-rs/assets/params_meta.json"),
        ];
        let mut by_vehicle = HashMap::new();
        for p in candidates {
            if p.exists() {
                if let Ok(raw) = fs::read_to_string(p) {
                    if let Ok(parsed) =
                        serde_json::from_str::<HashMap<String, HashMap<String, RawMetaItem>>>(&raw)
                    {
                        for (vkey, tbl) in parsed {
                            let mut out = HashMap::with_capacity(tbl.len());
                            for (pname, item) in tbl {
                                out.insert(
                                    pname,
                                    ParamMeta {
                                        display: item.d,
                                        desc: item.s,
                                        units: item.u,
                                        range: item.r,
                                        values: Self::parse_enum(&item.v),
                                        bitmask: Self::parse_bitmask(&item.b),
                                    },
                                );
                            }
                            by_vehicle.insert(vkey, out);
                        }
                        break;
                    }
                }
            }
        }
        Self { by_vehicle }
    }

    fn parse_enum(raw: &str) -> Vec<(i64, String)> {
        let mut out = Vec::new();
        for part in raw.split(',') {
            let s = part.trim();
            if let Some((k, lbl)) = s.split_once(':') {
                if let Ok(n) = k.trim().parse::<i64>() {
                    out.push((n, lbl.trim().to_string()));
                }
            }
        }
        out
    }

    fn parse_bitmask(raw: &str) -> Vec<(u8, String)> {
        let mut out = Vec::new();
        for part in raw.split(',') {
            let s = part.trim();
            if let Some((k, lbl)) = s.split_once(':') {
                if let Ok(bit) = k.trim().parse::<u8>() {
                    if bit < 31 {
                        out.push((bit, lbl.trim().to_string()));
                    }
                }
            }
        }
        out
    }

    pub fn lookup(&self, vehicle_class: char, param_name: &str) -> Option<&ParamMeta> {
        let key = match vehicle_class {
            'C' => "C",
            'R' => "R",
            _ => "P", // Both Plane & VTOL QuadPlane use ArduPlane tree
        };
        self.by_vehicle
            .get(key)
            .and_then(|m| m.get(param_name))
            .or_else(|| self.by_vehicle.get("P").and_then(|m| m.get(param_name)))
    }
}

pub fn param_groups_for(vc: char) -> &'static [&'static str] {
    match vc {
        'C' => &[
            "ALL", "MODIFIED", "ATC_", "PSC_", "MOT_", "WPNAV_", "LOIT_", "RTL_",
            "ARMING_", "BATT_", "COMPASS_", "EK3_", "FENCE_", "FLTMODE", "GPS_",
            "INS_", "RC", "SERIAL", "SERVO",
        ],
        'P' => &[
            "ALL", "MODIFIED", "PTCH_", "RLL_", "TECS_", "ARSPD_", "TRIM_", "RTL_",
            "ARMING_", "BATT_", "COMPASS_", "EK3_", "FENCE_", "FLTMODE", "GPS_",
            "INS_", "RALLY_", "RC", "SERIAL", "SERVO", "WP_",
        ],
        'R' => &[
            "ALL", "MODIFIED", "CRUISE_", "NAVL1_", "ATC_", "WP_", "RTL_",
            "ARMING_", "BATT_", "COMPASS_", "EK3_", "FENCE_", "MODE", "GPS_",
            "INS_", "RC", "SERIAL", "SERVO",
        ],
        _ => &[
            "ALL", "MODIFIED", "Q_", "TECS_", "PTCH_", "RLL_", "ARSPD_", "RTL_",
            "ARMING_", "BATT_", "COMPASS_", "EK3_", "FENCE_", "FLTMODE", "GPS_",
            "INS_", "RALLY_", "RC", "SERIAL", "SERVO", "WP_",
        ],
    }
}

pub fn seed_demo_params(vc: char) -> BTreeMap<String, ParamEntry> {
    let mut presets: Vec<(&str, f32)> = vec![
        ("ARMING_CHECK", 1.0),
        ("BATT_CAPACITY", 5200.0),
        ("BATT_LOW_VOLT", 10.5),
        ("BATT_CRT_VOLT", 9.9),
        ("BATT_FS_LOW_ACT", 2.0),
        ("COMPASS_USE", 1.0),
        ("EK3_ENABLE", 1.0),
        ("FENCE_ENABLE", 1.0),
        ("FENCE_ACTION", 1.0),
        ("FENCE_ALT_MAX", 120.0),
        ("FENCE_RADIUS", 350.0),
        ("GPS_TYPE", 1.0),
        ("INS_ACCEL_FILTER", 20.0),
        ("RTL_ALT", 60.0),
        ("SERIAL1_BAUD", 57.0),
        ("SERIAL1_PROTOCOL", 2.0),
        ("WP_RADIUS", 30.0),
    ];
    match vc {
        'C' => presets.extend([
            ("ATC_RAT_RLL_P", 0.135),
            ("ATC_RAT_PIT_P", 0.135),
            ("FLTMODE1", 0.0),
            ("FLTMODE2", 2.0),
            ("FLTMODE3", 5.0),
            ("FLTMODE4", 3.0),
            ("FLTMODE5", 6.0),
            ("FLTMODE6", 9.0),
            ("LOIT_SPEED", 1250.0),
            ("MOT_SPIN_ARM", 0.10),
            ("PSC_POSXY_P", 1.0),
            ("SERVO1_FUNCTION", 33.0),
            ("WPNAV_SPEED", 800.0),
            ("WPNAV_SPEED_UP", 250.0),
        ]),
        'P' => presets.extend([
            ("ARSPD_FBW_MIN", 11.0),
            ("ARSPD_FBW_MAX", 24.0),
            ("FLTMODE1", 0.0),
            ("FLTMODE2", 5.0),
            ("FLTMODE3", 10.0),
            ("FLTMODE4", 11.0),
            ("FLTMODE5", 12.0),
            ("FLTMODE6", 15.0),
            ("PTCH_LIM_MAX_DEG", 20.0),
            ("Q_ENABLE", 0.0),
            ("RLL_LIM_DEG", 45.0),
            ("RTL_RADIUS", 60.0),
            ("SERVO1_FUNCTION", 4.0),
            ("TECS_CRUISE_THR", 45.0),
        ]),
        'R' => presets.extend([
            ("ATC_STR_RAT_P", 0.2),
            ("CRUISE_SPEED", 2.5),
            ("CRUISE_THROTTLE", 40.0),
            ("MODE1", 0.0),
            ("MODE3", 10.0),
            ("MODE5", 11.0),
            ("NAVL1_PERIOD", 5.0),
            ("SERVO1_FUNCTION", 26.0),
        ]),
        _ => presets.extend([
            ("ARSPD_FBW_MIN", 12.0),
            ("FLTMODE1", 0.0),
            ("FLTMODE2", 5.0),
            ("FLTMODE3", 10.0),
            ("FLTMODE4", 11.0),
            ("FLTMODE5", 17.0),
            ("FLTMODE6", 19.0),
            ("PTCH_LIM_MAX_DEG", 20.0),
            ("Q_ENABLE", 1.0),
            ("Q_A_RAT_RLL_P", 0.135),
            ("Q_A_RAT_PIT_P", 0.135),
            ("Q_TRANSITION_MS", 5000.0),
            ("Q_RTL_ALT", 45.0),
            ("RALLY_LIMIT_KM", 1.0),
            ("RTL_RADIUS", 60.0),
            ("SERVO1_FUNCTION", 77.0),
            ("TECS_CRUISE_THR", 50.0),
        ]),
    }
    let mut map = BTreeMap::new();
    for (idx, &(k, v)) in presets.iter().enumerate() {
        map.insert(
            k.to_string(),
            ParamEntry {
                name: k.to_string(),
                value: v,
                param_type: 9,
                index: idx as u16,
                dirty: false,
            },
        );
    }
    map
}
