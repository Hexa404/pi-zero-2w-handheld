use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::collections::VecDeque;

pub const SCREEN_W: i32 = 512;
pub const SCREEN_H: i32 = 288;
pub const FRAME_BYTES: usize = (SCREEN_W as usize) * (SCREEN_H as usize) * 4;

// Hardware keycodes matching /boot/config.txt gpio-keys
pub const BTN_UP: u16 = 103;
pub const BTN_DOWN: u16 = 108;
pub const BTN_LEFT: u16 = 105;
pub const BTN_RIGHT: u16 = 106;
pub const BTN_A: u16 = 44;      // 'z'
pub const BTN_B: u16 = 45;      // 'x'
pub const BTN_X: u16 = 30;      // 'a'
pub const BTN_Y: u16 = 31;      // 's'
pub const BTN_L1: u16 = 16;     // 'q'
pub const BTN_R1: u16 = 17;     // 'w'
pub const BTN_L2: u16 = 18;     // 'e'
pub const BTN_R2: u16 = 19;     // 'r'
pub const BTN_SELECT: u16 = 54; // right shift
pub const BTN_HOTKEY: u16 = 56; // left alt
pub const BTN_MENU: u16 = 1;    // esc
pub const BTN_START: u16 = 28;  // enter

pub const ALL_BTNS: [u16; 16] = [
    BTN_UP, BTN_DOWN, BTN_LEFT, BTN_RIGHT,
    BTN_A, BTN_B, BTN_X, BTN_Y,
    BTN_L1, BTN_R1, BTN_L2, BTN_R2,
    BTN_SELECT, BTN_HOTKEY, BTN_MENU, BTN_START,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rgb(pub u8, pub u8, pub u8);

// Approved Pi Zero 2 W LCD palette (avoids washed-out bright cyan highlights)
pub const COL_BG: Rgb = Rgb(14, 18, 26);
pub const COL_PANEL: Rgb = Rgb(20, 26, 36);
pub const COL_PANEL_DARK: Rgb = Rgb(15, 23, 42);
pub const COL_BORDER: Rgb = Rgb(71, 85, 105);
pub const COL_SEL_FILL: Rgb = Rgb(24, 52, 118);
pub const COL_GOLD: Rgb = Rgb(250, 204, 21);
pub const COL_YELLOW_HI: Rgb = Rgb(254, 240, 138);
pub const COL_WHITE: Rgb = Rgb(255, 255, 255);
pub const COL_TEXT: Rgb = Rgb(226, 232, 240);
pub const COL_MUTED: Rgb = Rgb(148, 163, 184);
pub const COL_DIM: Rgb = Rgb(100, 116, 139);
pub const COL_CYAN_TEXT: Rgb = Rgb(186, 230, 253);
pub const COL_POLY: Rgb = Rgb(34, 211, 238);
pub const COL_GREEN: Rgb = Rgb(74, 222, 128);
pub const COL_GREEN_BG: Rgb = Rgb(20, 83, 45);
pub const COL_RED: Rgb = Rgb(248, 113, 113);
pub const COL_RED_BG: Rgb = Rgb(127, 29, 29);
pub const COL_ORANGE: Rgb = Rgb(251, 146, 60);

#[derive(Clone, Copy)]
pub struct QuickField {
    pub key: &'static str,
    pub label: &'static str,
    pub color: Rgb,
}

pub const QUICK_FIELDS: [QuickField; 17] = [
    QuickField { key: "alt_rel", label: "Alt (m)", color: COL_GREEN },
    QuickField { key: "groundspeed", label: "GrndSpd", color: Rgb(56, 189, 248) },
    QuickField { key: "airspeed", label: "AirSpd", color: Rgb(125, 211, 252) },
    QuickField { key: "dist_home", label: "DistHome", color: COL_GOLD },
    QuickField { key: "dist_wp", label: "DistWP", color: COL_ORANGE },
    QuickField { key: "heading", label: "Heading", color: COL_TEXT },
    QuickField { key: "climb", label: "Climb", color: Rgb(167, 139, 250) },
    QuickField { key: "batt_v", label: "Batt (V)", color: COL_GREEN },
    QuickField { key: "batt_a", label: "Curr (A)", color: COL_RED },
    QuickField { key: "batt_pct", label: "Batt %", color: COL_GOLD },
    QuickField { key: "throttle", label: "Thr %", color: Rgb(244, 114, 182) },
    QuickField { key: "sats", label: "GPS Sat", color: COL_GREEN },
    QuickField { key: "hdop", label: "HDOP", color: Rgb(56, 189, 248) },
    QuickField { key: "roll_deg", label: "Roll", color: COL_TEXT },
    QuickField { key: "pitch_deg", label: "Pitch", color: COL_TEXT },
    QuickField { key: "wp_seq", label: "Cur WP", color: COL_ORANGE },
    QuickField { key: "link_hz", label: "Link Hz", color: COL_MUTED },
];

pub const FRAME_OPTIONS: [(u8, &str); 4] = [
    (6, "REL (Relative)"),
    (5, "ABS (MSL)"),
    (11, "TERR (Terrain)"),
    (2, "MISS (Mission)"),
];

pub fn frame_short_label(frame_id: u8) -> &'static str {
    match frame_id {
        6 | 3 => "REL",
        5 | 0 => "ABS",
        11 | 10 => "TERR",
        2 => "MISS",
        _ => "OTH",
    }
}

pub fn normalize_frame(frame_id: u8) -> u8 {
    match frame_id {
        0 => 5,
        3 => 6,
        10 => 11,
        x => x,
    }
}

#[derive(Clone, Copy)]
pub struct CmdMeta {
    pub id: u16,
    pub short: &'static str,
    pub full: &'static str,
    pub vehicles: &'static str, // subset of "PVCR"
    pub has_pos: bool,
    pub param_labels: [&'static str; 4],
    pub defaults: [f32; 4],
}

pub const MAV_CMD_CATALOG: &[CmdMeta] = &[
    CmdMeta { id: 16, short: "WAYPOINT", full: "NAV_WAYPOINT", vehicles: "PVCR", has_pos: true, param_labels: ["Hold(s)", "AcceptR", "PassR", "Yaw(deg)"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 17, short: "LOIT_UNLIM", full: "NAV_LOITER_UNLIM", vehicles: "PVC", has_pos: true, param_labels: ["Empty", "Empty", "Radius", "Yaw"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 18, short: "LOIT_TURNS", full: "NAV_LOITER_TURNS", vehicles: "PVC", has_pos: true, param_labels: ["Turns", "HdgReq", "Radius", "Xtrack"], defaults: [1.0, 0.0, 50.0, 0.0] },
    CmdMeta { id: 19, short: "LOIT_TIME", full: "NAV_LOITER_TIME", vehicles: "PVC", has_pos: true, param_labels: ["Time(s)", "HdgReq", "Radius", "Xtrack"], defaults: [10.0, 0.0, 50.0, 0.0] },
    CmdMeta { id: 31, short: "LOIT_TO_ALT", full: "NAV_LOITER_TO_ALT", vehicles: "PV", has_pos: true, param_labels: ["HdgReq", "Radius", "Empty", "Xtrack"], defaults: [0.0, 50.0, 0.0, 0.0] },
    CmdMeta { id: 82, short: "SPLINE_WP", full: "NAV_SPLINE_WAYPOINT", vehicles: "C", has_pos: true, param_labels: ["Hold(s)", "Empty", "Empty", "Empty"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 20, short: "RTL", full: "NAV_RETURN_TO_LAUNCH", vehicles: "PVCR", has_pos: false, param_labels: ["Empty", "Empty", "Empty", "Empty"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 22, short: "TAKEOFF", full: "NAV_TAKEOFF", vehicles: "PVC", has_pos: true, param_labels: ["Pitch", "Empty", "Empty", "Yaw"], defaults: [15.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 21, short: "LAND", full: "NAV_LAND", vehicles: "PVC", has_pos: true, param_labels: ["AbortAlt", "LandMode", "Empty", "Yaw"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 84, short: "VTOL_TOFF", full: "NAV_VTOL_TAKEOFF", vehicles: "V", has_pos: true, param_labels: ["Empty", "TransHdg", "Empty", "Yaw"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 85, short: "VTOL_LAND", full: "NAV_VTOL_LAND", vehicles: "V", has_pos: true, param_labels: ["LandOpt", "Empty", "ApprAlt", "Yaw"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 30, short: "CHG_ALT", full: "NAV_CONTINUE_AND_CHANGE_ALT", vehicles: "PV", has_pos: true, param_labels: ["Action", "Empty", "Empty", "Empty"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 83, short: "ALT_WAIT", full: "NAV_ALTITUDE_WAIT", vehicles: "PV", has_pos: false, param_labels: ["Alt(m)", "Descent", "Wiggle", "Empty"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 92, short: "GUIDED_EN", full: "NAV_GUIDED_ENABLE", vehicles: "PVCR", has_pos: false, param_labels: ["Enable", "Empty", "Empty", "Empty"], defaults: [1.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 93, short: "NAV_DELAY", full: "NAV_DELAY", vehicles: "PVCR", has_pos: false, param_labels: ["Delay(s)", "Hour", "Min", "Sec"], defaults: [5.0, -1.0, -1.0, -1.0] },
    CmdMeta { id: 94, short: "PAYLD_PLC", full: "NAV_PAYLOAD_PLACE", vehicles: "CV", has_pos: true, param_labels: ["MaxDesc", "Empty", "Empty", "Empty"], defaults: [5.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 112, short: "COND_DELAY", full: "CONDITION_DELAY", vehicles: "PVCR", has_pos: false, param_labels: ["Time(s)", "Empty", "Empty", "Empty"], defaults: [5.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 114, short: "COND_DIST", full: "CONDITION_DISTANCE", vehicles: "PVCR", has_pos: false, param_labels: ["Dist(m)", "Empty", "Empty", "Empty"], defaults: [20.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 115, short: "COND_YAW", full: "CONDITION_YAW", vehicles: "CVR", has_pos: false, param_labels: ["Angle", "Speed", "Dir(1/-1)", "Rel(0/1)"], defaults: [0.0, 30.0, 1.0, 0.0] },
    CmdMeta { id: 3000, short: "VTOL_TRANS", full: "DO_VTOL_TRANSITION", vehicles: "V", has_pos: false, param_labels: ["State(3MC/4FW)", "Empty", "Empty", "Empty"], defaults: [4.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 177, short: "DO_JUMP", full: "DO_JUMP", vehicles: "PVCR", has_pos: false, param_labels: ["WP #", "Repeat", "Empty", "Empty"], defaults: [1.0, 1.0, 0.0, 0.0] },
    CmdMeta { id: 178, short: "CHG_SPEED", full: "DO_CHANGE_SPEED", vehicles: "PVCR", has_pos: false, param_labels: ["0Air/1Gnd", "Spd(m/s)", "Thr(%)", "Rel"], defaults: [0.0, 15.0, -1.0, 0.0] },
    CmdMeta { id: 176, short: "SET_MODE", full: "DO_SET_MODE", vehicles: "PVCR", has_pos: false, param_labels: ["Mode", "CustMode", "SubMode", "Empty"], defaults: [1.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 179, short: "SET_HOME", full: "DO_SET_HOME", vehicles: "PVCR", has_pos: true, param_labels: ["UseCur", "Empty", "Empty", "Empty"], defaults: [1.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 183, short: "SET_SERVO", full: "DO_SET_SERVO", vehicles: "PVCR", has_pos: false, param_labels: ["Channel", "PWM(us)", "Empty", "Empty"], defaults: [5.0, 1500.0, 0.0, 0.0] },
    CmdMeta { id: 184, short: "REP_SERVO", full: "DO_REPEAT_SERVO", vehicles: "PVCR", has_pos: false, param_labels: ["Channel", "PWM(us)", "Count", "Cycle(s)"], defaults: [5.0, 1500.0, 2.0, 2.0] },
    CmdMeta { id: 201, short: "SET_ROI", full: "DO_SET_ROI", vehicles: "PVC", has_pos: true, param_labels: ["Mode", "WPIdx", "ROIIdx", "Empty"], defaults: [0.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 203, short: "DIGICAM", full: "DO_DIGICAM_CONTROL", vehicles: "PVCR", has_pos: false, param_labels: ["Sess", "ZoomPos", "ZoomStp", "Shot"], defaults: [0.0, 0.0, 0.0, 1.0] },
    CmdMeta { id: 206, short: "CAM_TRIGG", full: "DO_SET_CAM_TRIGG_DIST", vehicles: "PVCR", has_pos: false, param_labels: ["Dist(m)", "Shutter", "Trigger", "Empty"], defaults: [25.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 207, short: "FENCE_EN", full: "DO_FENCE_ENABLE", vehicles: "PVCR", has_pos: false, param_labels: ["En(0/1/2)", "Empty", "Empty", "Empty"], defaults: [1.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 200, short: "PARACHUTE", full: "DO_PARACHUTE", vehicles: "PVC", has_pos: false, param_labels: ["Act(2Rel)", "Empty", "Empty", "Empty"], defaults: [2.0, 0.0, 0.0, 0.0] },
    CmdMeta { id: 211, short: "GRIPPER", full: "DO_GRIPPER", vehicles: "PVCR", has_pos: false, param_labels: ["Num", "Act(0Rel)", "Empty", "Empty"], defaults: [1.0, 0.0, 0.0, 0.0] },
];

pub fn cmd_meta(cmd_id: u16) -> CmdMeta {
    MAV_CMD_CATALOG
        .iter()
        .copied()
        .find(|m| m.id == cmd_id)
        .unwrap_or(CmdMeta {
            id: cmd_id,
            short: "CUSTOM_CMD",
            full: "MAV_CMD_CUSTOM",
            vehicles: "PVCR",
            has_pos: true,
            param_labels: ["Param1", "Param2", "Param3", "Param4"],
            defaults: [0.0, 0.0, 0.0, 0.0],
        })
}

pub fn vehicle_label(vc: char) -> &'static str {
    match vc {
        'P' => "PLANE",
        'V' => "VTOL",
        'C' => "COPTER",
        'R' => "ROVER",
        _ => "PLANE",
    }
}

pub fn vehicle_short_tag(vc: char) -> &'static str {
    match vc {
        'P' => "PLNE",
        'V' => "VTOL",
        'C' => "CPTR",
        'R' => "ROVR",
        _ => "UNKN",
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Config {
    pub conn_mode: String,
    pub udp_port: u16,
    pub tcp_host: String,
    pub tcp_port: u16,
    pub serial_dev: String,
    pub bt_mac: String,
    pub bt_baud: u32,
    pub map_source: String,
    pub map_zoom: u8,
    pub last_lat: f64,
    pub last_lon: f64,
    pub default_alt: f64,
    pub default_frame: u8,
    pub offline_vehicle: String,
    pub voice_enabled: bool,
    pub tlog_enabled: bool,
    pub batt_low_v: f32,
    pub quick_slots: Vec<String>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            conn_mode: "udp".into(),
            udp_port: 14550,
            tcp_host: "192.168.4.1".into(),
            tcp_port: 5760,
            serial_dev: "/dev/ttyUSB0".into(),
            bt_mac: String::new(),
            bt_baud: 57600,
            map_source: "sat".into(),
            map_zoom: 16,
            last_lat: -7.7956,
            last_lon: 110.3695,
            default_alt: 50.0,
            default_frame: 6,
            offline_vehicle: "V".into(),
            voice_enabled: true,
            tlog_enabled: true,
            batt_low_v: 10.5,
            quick_slots: vec![
                "alt_rel".into(),
                "groundspeed".into(),
                "dist_home".into(),
                "batt_v".into(),
                "sats".into(),
                "heading".into(),
            ],
        }
    }
}

#[derive(Clone, Debug)]
pub struct Waypoint {
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
    pub cmd: u16,
    pub frame: u8,
    pub p1: f32,
    pub p2: f32,
    pub p3: f32,
    pub p4: f32,
}

impl Waypoint {
    pub fn new(lat: f64, lon: f64, alt: f64, cmd: u16, frame: u8, params: Option<[f32; 4]>) -> Self {
        let defs = params.unwrap_or_else(|| cmd_meta(cmd).defaults);
        Self {
            lat,
            lon,
            alt,
            cmd,
            frame,
            p1: defs[0],
            p2: defs[1],
            p3: defs[2],
            p4: defs[3],
        }
    }
}

#[derive(Clone, Debug)]
pub struct SurveyConfig {
    pub alt: f64,
    pub spacing: f64,
    pub angle: f64,
    pub overshoot: f64,
    pub cam_trigg: f64,
    pub replace: bool,
}

impl Default for SurveyConfig {
    fn default() -> Self {
        Self {
            alt: 50.0,
            spacing: 35.0,
            angle: 0.0,
            overshoot: 20.0,
            cam_trigg: 0.0,
            replace: true,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct ParamMeta {
    pub display: String,
    pub desc: String,
    pub units: String,
    pub range: String,
    pub values: Vec<(i64, String)>,
    pub bitmask: Vec<(u8, String)>,
}

#[derive(Clone, Debug)]
pub struct ParamEntry {
    pub name: String,
    pub value: f32,
    pub param_type: u8,
    pub index: u16,
    pub dirty: bool,
}

#[derive(Clone, Debug)]
pub struct TelemetryState {
    pub connected: bool,
    pub link_label: String,
    pub armed: bool,
    pub mode: String,
    pub mav_type: u8,
    pub vehicle_class: char,
    pub vehicle_name: String,
    pub vehicle_identified: bool,
    pub custom_mode: u32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub heading: f32,
    pub alt_rel: f32,
    pub alt_msl: f32,
    pub airspeed: f32,
    pub groundspeed: f32,
    pub climb: f32,
    pub throttle: f32,
    pub lat: f64,
    pub lon: f64,
    pub home_lat: f64,
    pub home_lon: f64,
    pub has_home: bool,
    pub has_gps: bool,
    pub gps_fix: u8,
    pub sats: u8,
    pub hdop: f32,
    pub batt_v: f32,
    pub batt_a: f32,
    pub batt_pct: i8,
    pub wp_seq: u16,
    pub dist_wp: f32,
    pub dist_home: f32,
    pub link_hz: f32,
    pub last_hb: f64,
    pub vibe_x: f32,
    pub vibe_y: f32,
    pub vibe_z: f32,
    pub clip0: u32,
    pub ekf_flags: u16,
    pub ekf_vel_var: f32,
    pub ekf_pos_var: f32,
    pub rc_in: [u16; 8],
    pub trail: VecDeque<(f64, f64)>,
    pub messages: VecDeque<(String, u8, String)>,
    pub statustext: String,
    pub status_sev: u8,
    pub fc_wps: Vec<Waypoint>,
    pub fc_wps_seq: u64,
    pub fc_home_alt: f64,
    pub fence_pts: Vec<(f64, f64)>,
    pub rally_pts: Vec<(f64, f64, f64)>,
    pub params: BTreeMap<String, ParamEntry>,
    pub params_total: u16,
    pub params_seq: u64,
    pub tlog_path: String,
    pub tlog_packets: u64,
}

impl TelemetryState {
    pub fn new(lat: f64, lon: f64, offline_vehicle: char) -> Self {
        Self {
            connected: false,
            link_label: "OFFLINE".into(),
            armed: false,
            mode: "UNKNOWN".into(),
            mav_type: 1,
            vehicle_class: offline_vehicle,
            vehicle_name: vehicle_label(offline_vehicle).into(),
            vehicle_identified: false,
            custom_mode: 0,
            roll_deg: 0.0,
            pitch_deg: 0.0,
            yaw_deg: 0.0,
            heading: 0.0,
            alt_rel: 0.0,
            alt_msl: 0.0,
            airspeed: 0.0,
            groundspeed: 0.0,
            climb: 0.0,
            throttle: 0.0,
            lat,
            lon,
            home_lat: lat,
            home_lon: lon,
            has_home: false,
            has_gps: false,
            gps_fix: 0,
            sats: 0,
            hdop: 99.9,
            batt_v: 0.0,
            batt_a: 0.0,
            batt_pct: -1,
            wp_seq: 0,
            dist_wp: 0.0,
            dist_home: 0.0,
            link_hz: 0.0,
            last_hb: 0.0,
            vibe_x: 0.0,
            vibe_y: 0.0,
            vibe_z: 0.0,
            clip0: 0,
            ekf_flags: 0,
            ekf_vel_var: 0.0,
            ekf_pos_var: 0.0,
            rc_in: [0; 8],
            trail: VecDeque::with_capacity(240),
            messages: VecDeque::with_capacity(64),
            statustext: String::new(),
            status_sev: 6,
            fc_wps: Vec::new(),
            fc_wps_seq: 0,
            fc_home_alt: 0.0,
            fence_pts: Vec::new(),
            rally_pts: Vec::new(),
            params: BTreeMap::new(),
            params_total: 0,
            params_seq: 0,
            tlog_path: String::new(),
            tlog_packets: 0,
        }
    }

    pub fn add_message(&mut self, text: &str, severity: u8, ts: String) {
        let clean: String = text.trim_matches('\0').trim().chars().take(72).collect();
        if clean.is_empty() {
            return;
        }
        self.statustext = clean.clone();
        self.status_sev = severity;
        if self.messages.len() >= 64 {
            self.messages.pop_front();
        }
        self.messages.push_back((ts, severity, clean));
    }

    pub fn metric_value(&self, key: &str) -> f64 {
        match key {
            "alt_rel" => self.alt_rel as f64,
            "groundspeed" => self.groundspeed as f64,
            "airspeed" => self.airspeed as f64,
            "dist_home" => self.dist_home as f64,
            "dist_wp" => self.dist_wp as f64,
            "heading" => self.heading as f64,
            "climb" => self.climb as f64,
            "batt_v" => self.batt_v as f64,
            "batt_a" => self.batt_a as f64,
            "batt_pct" => self.batt_pct as f64,
            "throttle" => self.throttle as f64,
            "sats" => self.sats as f64,
            "hdop" => self.hdop as f64,
            "roll_deg" => self.roll_deg as f64,
            "pitch_deg" => self.pitch_deg as f64,
            "wp_seq" => self.wp_seq as f64,
            "link_hz" => self.link_hz as f64,
            _ => 0.0,
        }
    }

    pub fn format_quick_metric(&self, key: &str) -> String {
        let v = self.metric_value(key);
        match key {
            "alt_rel" | "groundspeed" | "airspeed" | "roll_deg" | "pitch_deg" => format!("{:.1}", v),
            "dist_home" | "dist_wp" => format!("{:.0}m", v),
            "heading" => format!("{:.0}d", v),
            "climb" => format!("{:+.1}", v),
            "batt_v" | "hdop" => format!("{:.2}", v),
            "batt_a" => format!("{:.1}", v),
            "batt_pct" | "throttle" => format!("{:.0}%", v),
            "sats" => format!("{}", self.sats),
            "wp_seq" => format!("#{}", self.wp_seq),
            "link_hz" => format!("{:.0}", v),
            _ => format!("{:.1}", v),
        }
    }
}
