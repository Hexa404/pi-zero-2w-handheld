mod audio;
mod canvas;
mod geo;
mod input;
mod mav;
mod params;
mod tiles;
mod types;
mod ui;

use audio::AudioAlert;
use canvas::{Canvas, Fonts, Rect};
use geo::{
    deg2num, generate_polygon_survey, load_params_file, load_waypoints_file, num2deg,
    save_params_file, save_waypoints_file,
};
use input::EvdevReader;
use mav::{MavlinkWorker, WorkerCmd};
use params::{param_groups_for, ParamMetaDb};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use tiles::TileCache;
use types::*;
use ui::data::{draw_health_panel, draw_hud, draw_messages_panel, draw_quick_grid};
use ui::dialogs::{
    action_modes_for, draw_actions_dialog, draw_cmd_picker, draw_numpad, draw_survey_dialog,
    draw_wp_editor, filtered_commands, format_edit_num, ED_STEPS, NUMPAD_ROWS, PICKER_FILTERS,
};
use ui::params::{
    draw_bitmask_dialog, draw_enum_picker, draw_params_screen, draw_search_kbd, SEARCH_KEYS,
};
use ui::plan::{draw_mission_grid, draw_plan_side_panel, PlanSubMode};
use ui::{draw_footer, draw_map, draw_menu_overlay, draw_toast, draw_topbar};

fn cache_dir() -> PathBuf {
    #[cfg(target_os = "linux")]
    {
        PathBuf::from("/home/pi/.cache/pocketgcs")
    }
    #[cfg(not(target_os = "linux"))]
    {
        std::env::temp_dir().join("pocketgcs_cache")
    }
}

fn load_config(base: &Path) -> Config {
    let p = base.join("config.json");
    if let Ok(raw) = fs::read_to_string(&p) {
        if let Ok(mut c) = serde_json::from_str::<Config>(&raw) {
            if c.quick_slots.len() != 6 {
                c.quick_slots = Config::default().quick_slots;
            }
            return c;
        }
    }
    Config::default()
}

fn save_config(base: &Path, cfg: &Config) {
    let _ = fs::create_dir_all(base);
    if let Ok(raw) = serde_json::to_string_pretty(cfg) {
        let _ = fs::write(base.join("config.json"), raw);
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum OverlayMode {
    None,
    WpEdit,
    CmdPick,
    Survey,
    Actions,
    Numpad,
    ParamEnum,
    ParamBitmask,
    ParamSearch,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum MenuKind {
    Main,
    Conn,
    PlanOpts,
    Files,
    ParamMenu,
}

#[derive(Clone)]
enum NumpadTarget {
    WpParam(usize), // 2..5 -> p1..p4
    WpAlt,
    WpLat,
    WpLon,
    CustomCmdId,
    DefaultAlt,
    SurveyAlt,
    SurveySpacing,
    SurveyAngle,
    SurveyOvershoot,
    SurveyCamTrigg,
    GuidedAlt,
    JumpWpSeq,
    ParamValue { name: String, param_type: u8 },
}

struct NumpadState {
    title: String,
    buf: String,
    fresh: bool,
    r: usize,
    c: usize,
    allow_neg: bool,
    allow_dot: bool,
    ret_overlay: OverlayMode,
    ret_menu: Option<MenuKind>,
    target: Option<NumpadTarget>,
}

impl Default for NumpadState {
    fn default() -> Self {
        Self {
            title: String::new(),
            buf: "0".into(),
            fresh: true,
            r: 0,
            c: 0,
            allow_neg: true,
            allow_dot: true,
            ret_overlay: OverlayMode::None,
            ret_menu: None,
            target: None,
        }
    }
}

fn run_self_test(out_dir: &Path) -> i32 {
    let _ = fs::create_dir_all(out_dir);
    let mut c = Canvas::new(false);
    let mut f = Fonts::load();
    let cfg = Config::default();
    let tiles = TileCache::new(cache_dir().join("tiles"), false);
    let meta_db = ParamMetaDb::load();

    let st_arc = Arc::new(Mutex::new(TelemetryState::new(cfg.last_lat, cfg.last_lon, 'V')));
    let mut worker = MavlinkWorker::new(Arc::clone(&st_arc), cfg.clone());
    worker.start("demo");
    thread::sleep(Duration::from_millis(320));
    let mut st = st_arc.lock().unwrap().clone();
    worker.stop();

    let vtol_wps = vec![
        Waypoint::new(st.home_lat + 0.0002, st.home_lon + 0.0028, 30.0, 84, 6, Some([0.0, 15.0, 0.0, 0.0])),
        Waypoint::new(0.0, 0.0, 0.0, 3000, 2, Some([4.0, 0.0, 0.0, 0.0])),
        Waypoint::new(st.home_lat + 0.0022, st.home_lon + 0.0048, 80.0, 16, 6, Some([2.0, 15.0, 0.0, 90.0])),
        Waypoint::new(st.home_lat + 0.0006, st.home_lon + 0.0054, 25.0, 85, 6, Some([0.0, 0.0, 20.0, 0.0])),
    ];
    st.fence_pts = vec![
        (st.home_lat + 0.0012, st.home_lon - 0.0005),
        (st.home_lat + 0.0012, st.home_lon + 0.0038),
        (st.home_lat - 0.0012, st.home_lon + 0.0038),
        (st.home_lat - 0.0012, st.home_lon - 0.0005),
    ];
    st.rally_pts = vec![(st.home_lat - 0.0007, st.home_lon + 0.0004, 35.0)];

    // 1. HUD + MAP
    let left = Rect::new(0, 24, 256, SCREEN_H - 42);
    let right = Rect::new(256, 24, 256, SCREEN_H - 42);
    c.clear(COL_BG);
    draw_topbar(&mut c, &mut f, &st, "DATA", "1/5 MAP");
    draw_hud(&mut c, &mut f, left, &st);
    draw_map(&mut c, &mut f, right, &tiles, &cfg.map_source, st.lat, st.lon, 16, &st, &st.fc_wps, -1, false, None, &[], -1, &st.fence_pts, &st.rally_pts);
    draw_footer(&mut c, &mut f, "L1/R1:View  L2/R2:Zoom  A:Actions  Y:Tab  SEL:Quick  START:Menu");
    c.save_png(&out_dir.join("rs_hud_map.png")).unwrap();

    // 2. HUD + HEALTH (Vibration / EKF / RC CH1-8)
    c.clear(COL_BG);
    draw_topbar(&mut c, &mut f, &st, "DATA", "4/5 HLTH");
    draw_hud(&mut c, &mut f, left, &st);
    draw_health_panel(&mut c, &mut f, right, &st);
    draw_footer(&mut c, &mut f, "L1/R1:View  A:Actions  Y:Tab  START:Menu");
    c.save_png(&out_dir.join("rs_health_rc.png")).unwrap();

    // 3. Actions Dialog
    draw_actions_dialog(&mut c, &mut f, &st, 1, 6, 50.0, 2, false);
    c.save_png(&out_dir.join("rs_actions.png")).unwrap();

    // 4. Polygon + Auto-WP Survey + GeoFence/Rally
    let poly_demo = vec![
        (st.home_lat + 0.0005, st.home_lon + 0.0012),
        (st.home_lat + 0.0006, st.home_lon + 0.0026),
        (st.home_lat - 0.0005, st.home_lon + 0.0028),
        (st.home_lat - 0.0006, st.home_lon + 0.0013),
    ];
    let scfg = SurveyConfig { alt: 60.0, spacing: 35.0, angle: 45.0, overshoot: 15.0, cam_trigg: 25.0, replace: true };
    let auto_wps = generate_polygon_survey(&poly_demo, &scfg, 6);
    let mrect = Rect::new(0, 24, 344, SCREEN_H - 42);
    let lrect = Rect::new(344, 24, SCREEN_W - 344, SCREEN_H - 42);
    c.clear(COL_BG);
    draw_topbar(&mut c, &mut f, &st, "PLAN", "POLY");
    draw_map(&mut c, &mut f, mrect, &tiles, &cfg.map_source, st.home_lat, st.home_lon + 0.0016, 16, &st, &auto_wps, 1, true, Some((st.home_lat, st.home_lon)), &poly_demo, 1, &st.fence_pts, &st.rally_pts);
    draw_plan_side_panel(&mut c, &mut f, lrect, PlanSubMode::PolySurvey, &st, &cfg, st.home_lat, st.home_lon, &auto_wps, 1, st.home_lat, st.home_lon, 0.0, &poly_demo, 1, auto_wps.len(), &st.fence_pts, &st.rally_pts, false, 0);
    draw_footer(&mut c, &mut f, "POLY: D-Pad:Map  A:+Point  X:Del  B:Survey  START:Menu");
    c.save_png(&out_dir.join("rs_polygon_survey.png")).unwrap();

    // 5. Survey Config Overlay
    draw_survey_dialog(&mut c, &mut f, &scfg, poly_demo.len(), 2, auto_wps.len());
    c.save_png(&out_dir.join("rs_survey_cfg.png")).unwrap();

    // 6. Mission Grid Review (Dist + AZ + Angle)
    c.clear(COL_BG);
    draw_topbar(&mut c, &mut f, &st, "PLAN", "GRID");
    draw_mission_grid(&mut c, &mut f, &vtol_wps, 2, st.home_lat, st.home_lon, 0.0, &st, &cfg);
    draw_footer(&mut c, &mut f, "U/D:Select  A:EditDetail  L1/R1:Order  SEL:Map  START:Menu");
    c.save_png(&out_dir.join("rs_mission_grid.png")).unwrap();

    // 7. WP Edit + Virtual Numpad
    c.clear(COL_BG);
    draw_topbar(&mut c, &mut f, &st, "PLAN", "");
    draw_wp_editor(&mut c, &mut f, &vtol_wps[2], 2, 6, 1, 'V');
    draw_numpad(&mut c, &mut f, "Enter Altitude (m)", "125.5", 1, 1, true);
    draw_footer(&mut c, &mut f, "D-Pad:Pick  A:Press  X:Del  Y:OK  B:Cancel");
    c.save_png(&out_dir.join("rs_numpad.png")).unwrap();

    // 8. Full Parameter Editor (Mission Planner XML Metadata)
    let keys: Vec<String> = st.params.keys().cloned().collect();
    let flt_idx = keys.iter().position(|k| k == "FLTMODE1").unwrap_or(0);
    c.clear(COL_BG);
    draw_topbar(&mut c, &mut f, &st, "PARAMS", "");
    draw_params_screen(&mut c, &mut f, &st, &meta_db, &keys, flt_idx, 0, "");
    draw_footer(&mut c, &mut f, "U/D:Param  L1/R1:Group  SEL:Search  A:Edit  B:Close  START:Menu");
    c.save_png(&out_dir.join("rs_params_full.png")).unwrap();

    // 9. Enum Option Picker on FLTMODE1
    if let Some(m) = meta_db.lookup('V', "FLTMODE1") {
        if !m.values.is_empty() {
            draw_enum_picker(&mut c, &mut f, "FLTMODE1", &m.values, 2);
            c.save_png(&out_dir.join("rs_params_enum.png")).unwrap();
        }
    }

    // 10. Adaptive Multi-Vehicle Check: Multicopter (Demo 'C')
    let mut cfg_c = cfg.clone();
    cfg_c.offline_vehicle = "C".into();
    let st_c_arc = Arc::new(Mutex::new(TelemetryState::new(cfg.last_lat, cfg.last_lon, 'C')));
    let mut w_c = MavlinkWorker::new(Arc::clone(&st_c_arc), cfg_c);
    w_c.start("demo");
    thread::sleep(Duration::from_millis(250));
    let st_c = st_c_arc.lock().unwrap().clone();
    w_c.stop();
    c.clear(COL_BG);
    draw_topbar(&mut c, &mut f, &st_c, "DATA", "1/5 MAP");
    draw_hud(&mut c, &mut f, left, &st_c);
    draw_map(&mut c, &mut f, right, &tiles, &cfg.map_source, st_c.lat, st_c.lon, 16, &st_c, &st_c.fc_wps, -1, false, None, &[], -1, &[], &[]);
    draw_footer(&mut c, &mut f, "L1/R1:View  L2/R2:Zoom  A:Actions  Y:Tab  SEL:Quick  START:Menu");
    c.save_png(&out_dir.join("rs_copter_hud.png")).unwrap();

    let keys_c: Vec<String> = st_c.params.keys().cloned().collect();
    c.clear(COL_BG);
    draw_topbar(&mut c, &mut f, &st_c, "PARAMS", "");
    draw_params_screen(&mut c, &mut f, &st_c, &meta_db, &keys_c, 0, 0, "");
    draw_footer(&mut c, &mut f, "U/D:Param  L1/R1:Grup  SEL:Cari  A:Edit  X:Numpad  Y:Tab  START:Menu");
    c.save_png(&out_dir.join("rs_copter_params.png")).unwrap();

    println!("RUST_SELFTEST_OK: {}", out_dir.display());
    0
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if let Some(pos) = args.iter().position(|a| a == "--self-test") {
        let out_dir = args
            .get(pos + 1)
            .filter(|s| !s.starts_with('-'))
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                #[cfg(target_os = "linux")]
                {
                    PathBuf::from("/tmp/pocketgcs_selftest")
                }
                #[cfg(not(target_os = "linux"))]
                {
                    std::env::temp_dir().join("pocketgcs_selftest_rs")
                }
            });
        std::process::exit(run_self_test(&out_dir));
    }

    let base_cache = cache_dir();
    let missions_dir = base_cache.join("missions");
    let params_dir = base_cache.join("params");
    let draft_path = missions_dir.join("autosave_draft.waypoints");
    let _ = fs::create_dir_all(&missions_dir);
    let _ = fs::create_dir_all(&params_dir);

    let mut cfg = load_config(&base_cache);
    let offline_vc = cfg.offline_vehicle.chars().next().unwrap_or('V');
    let st_arc = Arc::new(Mutex::new(TelemetryState::new(cfg.last_lat, cfg.last_lon, offline_vc)));
    let mut worker = MavlinkWorker::new(Arc::clone(&st_arc), cfg.clone());
    worker.start(&cfg.conn_mode);

    let tiles = TileCache::new(base_cache.join("tiles"), true);
    let meta_db = ParamMetaDb::load();
    let mut audio = AudioAlert::new(cfg.voice_enabled, true);
    let mut ev = EvdevReader::new(true);
    let mut canvas = Canvas::new(true);
    let mut fonts = Fonts::load();

    // App state
    let mut tab = "DATA"; // "DATA" | "PLAN" | "PARAMS"
    let mut prev_tab = "DATA";
    let fd_views = ["HUD+MAP", "HUD+QUICK", "HUD+MSG", "HUD+HEALTH", "FULL MAP"];
    let mut fd_idx = 0usize;
    let mut edit_quick = false;
    let mut quick_slot = 0usize;

    let mut plan_wps: Vec<Waypoint> = Vec::new();
    let mut sel_wp = 0usize;
    let mut plan_view = "map"; // "map" | "grid"
    let mut plan_sub = PlanSubMode::Waypoints;
    let mut plan_home_lat = cfg.last_lat;
    let mut plan_home_lon = cfg.last_lon;
    let mut plan_home_alt = 0.0;
    let mut cursor_lat = cfg.last_lat;
    let mut cursor_lon = cfg.last_lon;
    let mut zoom = cfg.map_zoom.clamp(12, 18);
    let mut map_src = cfg.map_source.clone();

    if draft_path.exists() {
        if let Ok((d_wps, home_opt)) = load_waypoints_file(&draft_path) {
            if !d_wps.is_empty() {
                plan_wps = d_wps;
                if let Some((hla, hlo, halt)) = home_opt {
                    if hla.abs() > 1e-4 || hlo.abs() > 1e-4 {
                        plan_home_lat = hla;
                        plan_home_lon = hlo;
                        plan_home_alt = halt;
                    }
                }
                if let Some(fp) = plan_wps.iter().find(|w| cmd_meta(w.cmd).has_pos && (w.lat.abs() > 1e-4 || w.lon.abs() > 1e-4)) {
                    cursor_lat = fp.lat;
                    cursor_lon = fp.lon;
                }
            }
        }
    }

    let mut poly_pts: Vec<(f64, f64)> = Vec::new();
    let mut poly_sel = 0usize;
    let mut survey_cfg = SurveyConfig {
        alt: cfg.default_alt,
        ..SurveyConfig::default()
    };
    let mut survey_row = 0usize;

    let mut fence_pts: Vec<(f64, f64)> = Vec::new();
    let mut rally_pts: Vec<(f64, f64, f64)> = Vec::new();
    let mut fr_kind_rally = false;
    let mut fr_sel = 0usize;

    let mut overlay = OverlayMode::None;
    let mut ed_row = 0usize;
    let mut ed_step_idx = 1usize;
    let mut pick_filter_idx = 0usize;
    let mut pick_sel = 0usize;
    let mut pick_custom_id = 16u16;

    let mut action_row = 0usize;
    let mut action_mode_idx = 3usize;
    let mut action_guided_alt = cfg.default_alt;
    let mut action_jump_wp = 1u16;
    let mut action_confirm_arm = false;

    let mut param_group_idx = 0usize;
    let mut param_search = String::new();
    let mut param_sel = 0usize;
    let mut enum_sel = 0usize;
    let mut bitmask_sel = 0usize;
    let mut bitmask_val = 0u64;
    let mut search_buf = String::new();
    let mut search_rc = (0usize, 0usize);

    let mut numpad = NumpadState::default();
    let mut menu_kind: Option<MenuKind> = None;
    let mut menu_items: Vec<String> = Vec::new();
    let mut menu_sel = 0usize;
    let mut file_entries: Vec<String> = Vec::new();

    let mut last_fc_wps_seq = 0u64;
    let mut pending_read_apply = false;
    let mut last_seen_status = String::new();
    let mut toast_text = String::new();
    let mut toast_sev = 6u8;
    let mut toast_until = Instant::now();

    // Audio alert state trackers
    let mut was_connected = false;
    let mut prev_armed = false;
    let mut prev_mode = String::from("UNKNOWN");
    let mut prev_gps_fix = 0u8;
    let mut prev_wp_seq = 0u16;

    let save_draft = |wps: &[Waypoint], hla: f64, hlo: f64, halt: f64| {
        let _ = save_waypoints_file(&draft_path, wps, hla, hlo, halt);
    };

    let build_menu = |kind: MenuKind,
                      tab: &str,
                      plan_view: &str,
                      plan_sub: PlanSubMode,
                      cfg: &Config,
                      map_src: &str,
                      missions_dir: &Path,
                      params_dir: &Path,
                      file_entries: &mut Vec<String>|
     -> Vec<String> {
        match kind {
            MenuKind::Main => {
                if tab == "DATA" {
                    vec![
                        "ACTIONS (Arm/Mode/Guided/Cam)".into(),
                        "Switch to FLIGHT PLAN Tab".into(),
                        "Full Parameter Editor (MP)".into(),
                        "Customize QUICK Grid".into(),
                        format!("Map Source: {}", map_src.to_uppercase()),
                        "Pre-Cache Offline Map (This Area)".into(),
                        format!("Voice Alerts: {}", if cfg.voice_enabled { "ON" } else { "OFF" }),
                        "Select Connection (WiFi/BT/Demo)".into(),
                        "Center Map on Drone".into(),
                        "Exit to RetroPie".into(),
                    ]
                } else {
                    let mut items = match plan_sub {
                        PlanSubMode::PolySurvey => vec![
                            "Generate Auto-WP Survey...".into(),
                            "Return to Waypoint Mode".into(),
                            "Clear All Polygon Points".into(),
                        ],
                        PlanSubMode::FenceRally => vec![
                            "Return to Waypoint Mode".into(),
                            "Upload Fence & Rally to FC".into(),
                            "Clear Fence & Rally".into(),
                        ],
                        PlanSubMode::Waypoints => vec![
                            "Polygon & Auto-WP Mode (Survey)".into(),
                            "GeoFence & Rally Points Mode".into(),
                        ],
                    };
                    items.extend([
                        "Full Parameter Editor (MP)".into(),
                        "ACTIONS (Arm/Mode/Guided/Cam)".into(),
                        "Edit WP Detail (Cmd/Frame/P1-4)".into(),
                        format!("Mission Review Table ({})", if plan_view == "grid" { "ACTIVE" } else { "OPEN" }),
                        "Insert Takeoff (Vehicle-Adaptive)".into(),
                        "Insert WP at Cursor".into(),
                        "Duplicate Selected WP".into(),
                        "Move WP Up".into(),
                        "Move WP Down".into(),
                        "Read WPs from FC".into(),
                        "Write WPs to FC".into(),
                        format!("Plan Options (DefAlt {}m)", cfg.default_alt as i32),
                        "Offline Mission Files (.waypoints)".into(),
                        "Clear All WPs (Clear Mission)".into(),
                        "Pre-Cache Offline Map".into(),
                        format!("Voice Alerts: {}", if cfg.voice_enabled { "ON" } else { "OFF" }),
                        "Select Connection (WiFi/BT/Demo)".into(),
                        "Switch to FLIGHT DATA Tab".into(),
                        "Exit to RetroPie".into(),
                    ]);
                    items
                }
            }
            MenuKind::PlanOpts => {
                let dalt = format_edit_num(cfg.default_alt, 1);
                let dfrm = frame_short_label(cfg.default_frame);
                let ov = vehicle_label(cfg.offline_vehicle.chars().next().unwrap_or('V'));
                vec![
                    format!("Enter Default Alt ({}m) [Numpad]", dalt),
                    format!("Default Alt +10m (Current: {}m)", dalt),
                    format!("Default Alt -10m (Current: {}m)", dalt),
                    format!("Default Frame: {}", dfrm),
                    "Apply Default Alt & Frame to All WPs".into(),
                    format!("Offline Vehicle: {}", ov),
                    "Set Planned Home at Cursor".into(),
                    "Center Map to Planned Home / Drone".into(),
                ]
            }
            MenuKind::Files => {
                file_entries.clear();
                if let Ok(rd) = fs::read_dir(missions_dir) {
                    for ent in rd.flatten() {
                        let name = ent.file_name().to_string_lossy().into_owned();
                        if name.ends_with(".waypoints") || name.ends_with(".txt") {
                            file_entries.push(name);
                        }
                    }
                    file_entries.sort();
                }
                let mut res = vec![
                    "Save New Mission (mission_...waypoints)".into(),
                    "Save to Main Draft".into(),
                ];
                for fnm in file_entries.iter() {
                    res.push(format!("Load: {}", fnm));
                }
                res
            }
            MenuKind::Conn => vec![
                format!("Wi-Fi UDP Listen (:{})", cfg.udp_port),
                format!("Wi-Fi TCP ({}:{})", cfg.tcp_host, cfg.tcp_port),
                "DEMO Simulator Mode".into(),
                "USB Telemetry Radio (57600 baud)".into(),
                "USB Direct FC / RFD900 (115200 baud)".into(),
                "BT SPP (/dev/rfcomm0)".into(),
            ],
            MenuKind::ParamMenu => {
                file_entries.clear();
                if let Ok(rd) = fs::read_dir(params_dir) {
                    for ent in rd.flatten() {
                        let name = ent.file_name().to_string_lossy().into_owned();
                        if name.ends_with(".param") {
                            file_entries.push(name);
                        }
                    }
                    file_entries.sort();
                }
                let mut res = vec![
                    "Refresh All Params from FC".into(),
                    "Save New .param File".into(),
                    "Return to Previous Tab".into(),
                ];
                for fnm in file_entries.iter() {
                    res.push(format!("Load .param: {}", fnm));
                }
                res
            }
        }
    };

    let open_numpad_fn = |title: &str,
                          init: f64,
                          decimals: usize,
                          allow_neg: bool,
                          allow_dot: bool,
                          target: NumpadTarget,
                          overlay: &mut OverlayMode,
                          menu_kind: &mut Option<MenuKind>,
                          numpad: &mut NumpadState| {
        numpad.title = title.to_string();
        numpad.buf = if allow_dot {
            if decimals >= 6 {
                format!("{:.*}", decimals, init)
            } else {
                format_edit_num(init, decimals)
            }
        } else {
            format!("{}", init.round() as i64)
        };
        numpad.fresh = true;
        numpad.r = 0;
        numpad.c = 0;
        numpad.allow_neg = allow_neg;
        numpad.allow_dot = allow_dot;
        numpad.ret_overlay = *overlay;
        numpad.ret_menu = *menu_kind;
        numpad.target = Some(target);
        *menu_kind = None;
        *overlay = OverlayMode::Numpad;
    };

    'main_loop: loop {
        ev.poll();
        let st = st_arc.lock().unwrap().clone();

        // Audio & toast reactive monitors
        if st.connected {
            if !was_connected {
                was_connected = true;
                prev_armed = st.armed;
                prev_mode = st.mode.clone();
                prev_gps_fix = st.gps_fix;
                prev_wp_seq = st.wp_seq;
                if st.armed {
                    audio.play("armed", 1);
                }
            } else {
                if st.armed != prev_armed {
                    prev_armed = st.armed;
                    audio.play(if st.armed { "armed" } else { "disarmed" }, 1);
                }
                if st.mode != prev_mode && st.mode != "UNKNOWN" {
                    prev_mode = st.mode.clone();
                    audio.play_mode(&st.mode);
                }
                if st.gps_fix >= 3 && prev_gps_fix < 3 {
                    audio.play("gps_3d_fix", 5);
                }
                prev_gps_fix = st.gps_fix;
                if st.wp_seq != prev_wp_seq && st.wp_seq > 0 && st.armed {
                    prev_wp_seq = st.wp_seq;
                    audio.play("wp_reached", 2);
                }
            }
            if st.batt_v > 1.0 && st.batt_v < cfg.batt_low_v {
                audio.play("batt_low", 15);
            }
        } else {
            was_connected = false;
        }
        if !st.statustext.is_empty() && st.statustext != last_seen_status {
            last_seen_status = st.statustext.clone();
            toast_text = st.statustext.clone();
            toast_sev = st.status_sev;
            toast_until = Instant::now() + Duration::from_secs(4);
            let low_msg = toast_text.to_lowercase();
            if low_msg.contains("prearm") && st.status_sev <= 4 {
                audio.play("prearm_fail", 8);
            } else if low_msg.contains("failsafe") {
                audio.play("failsafe", 10);
            } else if low_msg.contains("accepted") || low_msg.contains("uploaded") {
                audio.play("mission_uploaded", 2);
            }
        }
        if pending_read_apply && st.fc_wps_seq != last_fc_wps_seq {
            last_fc_wps_seq = st.fc_wps_seq;
            pending_read_apply = false;
            plan_wps = st.fc_wps.clone();
            sel_wp = 0;
            if st.has_home {
                plan_home_lat = st.home_lat;
                plan_home_lon = st.home_lon;
                plan_home_alt = st.fc_home_alt;
            }
            if let Some(fp) = plan_wps.iter().find(|w| cmd_meta(w.cmd).has_pos && (w.lat.abs() > 1e-4 || w.lon.abs() > 1e-4)) {
                cursor_lat = fp.lat;
                cursor_lon = fp.lon;
            }
            save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
        }

        // Compute filtered parameter keys when on PARAMS tab
        let filtered_params: Vec<String> = if tab == "PARAMS" {
            let groups = param_groups_for(st.vehicle_class);
            let grp = groups[param_group_idx % groups.len()];
            let srch = param_search.to_uppercase();
            st.params
                .values()
                .filter(|p| {
                    let g_ok = match grp {
                        "ALL" => true,
                        "MODIFIED" => p.dirty,
                        prefix => p.name.starts_with(prefix),
                    };
                    g_ok && (srch.is_empty() || p.name.contains(&srch))
                })
                .map(|p| p.name.clone())
                .collect()
        } else {
            Vec::new()
        };
        if !filtered_params.is_empty() && param_sel >= filtered_params.len() {
            param_sel = filtered_params.len() - 1;
        }

        // Exit shortcut
        if ev.jp(BTN_MENU) || (ev.is_held(BTN_HOTKEY) && ev.jp(BTN_START)) {
            if overlay == OverlayMode::Numpad {
                overlay = numpad.ret_overlay;
                if let Some(mk) = numpad.ret_menu.take() {
                    menu_kind = Some(mk);
                    menu_sel = 0;
                    menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                }
            } else if overlay != OverlayMode::None {
                overlay = OverlayMode::None;
                action_confirm_arm = false;
            } else if menu_kind.is_some() {
                menu_kind = None;
            } else if edit_quick {
                edit_quick = false;
                save_config(&base_cache, &cfg);
            } else {
                break 'main_loop;
            }
        } else if overlay == OverlayMode::Numpad {
            if ev.jp(BTN_UP) {
                numpad.r = (numpad.r + 3) % 4;
            } else if ev.jp(BTN_DOWN) {
                numpad.r = (numpad.r + 1) % 4;
            } else if ev.jp(BTN_LEFT) {
                numpad.c = (numpad.c + 3) % 4;
            } else if ev.jp(BTN_RIGHT) {
                numpad.c = (numpad.c + 1) % 4;
            } else if ev.jp(BTN_B) {
                overlay = numpad.ret_overlay;
                if let Some(mk) = numpad.ret_menu.take() {
                    menu_kind = Some(mk);
                    menu_sel = 0;
                    menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                }
            } else if ev.jp(BTN_X) {
                numpad.fresh = false;
                numpad.buf.pop();
            } else {
                let confirm_now = ev.jp(BTN_Y);
                let press_now = ev.jp(BTN_A) || ev.jp(BTN_START);
                if confirm_now || press_now {
                    let lbl = if confirm_now { "OK" } else { NUMPAD_ROWS[numpad.r][numpad.c] };
                    match lbl {
                        "BTL" => {
                            overlay = numpad.ret_overlay;
                            if let Some(mk) = numpad.ret_menu.take() {
                                menu_kind = Some(mk);
                                menu_sel = 0;
                                menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                            }
                        }
                        "DEL" => {
                            numpad.fresh = false;
                            numpad.buf.pop();
                        }
                        "CLR" => {
                            numpad.fresh = false;
                            numpad.buf.clear();
                        }
                        "+/-" => {
                            numpad.fresh = false;
                            if numpad.allow_neg {
                                if numpad.buf.starts_with('-') {
                                    numpad.buf.remove(0);
                                } else {
                                    numpad.buf.insert(0, '-');
                                }
                            }
                        }
                        "." => {
                            if numpad.allow_dot {
                                if numpad.fresh {
                                    numpad.buf = "0.".into();
                                    numpad.fresh = false;
                                } else if !numpad.buf.contains('.') {
                                    if numpad.buf == "-" {
                                        numpad.buf = "-0.".into();
                                    } else if numpad.buf.is_empty() {
                                        numpad.buf = "0.".into();
                                    } else {
                                        numpad.buf.push('.');
                                    }
                                }
                            }
                        }
                        "OK" => {
                            if let Ok(val) = numpad.buf.parse::<f64>() {
                                if let Some(tgt) = numpad.target.take() {
                                    match tgt {
                                        NumpadTarget::WpParam(idx) => {
                                            if let Some(w) = plan_wps.get_mut(sel_wp) {
                                                let rval = (val * 10000.0).round() as f32 / 10000.0;
                                                match idx {
                                                    2 => w.p1 = rval,
                                                    3 => w.p2 = rval,
                                                    4 => w.p3 = rval,
                                                    _ => w.p4 = rval,
                                                }
                                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                            }
                                        }
                                        NumpadTarget::WpAlt => {
                                            if let Some(w) = plan_wps.get_mut(sel_wp) {
                                                w.alt = (val * 100.0).round() / 100.0;
                                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                            }
                                        }
                                        NumpadTarget::WpLat => {
                                            if let Some(w) = plan_wps.get_mut(sel_wp) {
                                                w.lat = val.clamp(-85.0, 85.0);
                                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                            }
                                        }
                                        NumpadTarget::WpLon => {
                                            if let Some(w) = plan_wps.get_mut(sel_wp) {
                                                w.lon = val.clamp(-180.0, 180.0);
                                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                            }
                                        }
                                        NumpadTarget::CustomCmdId => {
                                            pick_custom_id = val.round().max(1.0) as u16;
                                        }
                                        NumpadTarget::DefaultAlt => {
                                            cfg.default_alt = val.clamp(1.0, 2000.0);
                                            save_config(&base_cache, &cfg);
                                            toast_text = format!("Default Alt: {}m", format_edit_num(cfg.default_alt, 1));
                                            toast_sev = 6;
                                            toast_until = Instant::now() + Duration::from_secs(3);
                                        }
                                        NumpadTarget::SurveyAlt => survey_cfg.alt = val.clamp(1.0, 2000.0),
                                        NumpadTarget::SurveySpacing => survey_cfg.spacing = val.clamp(2.0, 1000.0),
                                        NumpadTarget::SurveyAngle => survey_cfg.angle = val.rem_euclid(360.0),
                                        NumpadTarget::SurveyOvershoot => survey_cfg.overshoot = val.clamp(0.0, 500.0),
                                        NumpadTarget::SurveyCamTrigg => survey_cfg.cam_trigg = val.clamp(0.0, 1000.0),
                                        NumpadTarget::GuidedAlt => action_guided_alt = val.clamp(2.0, 2000.0),
                                        NumpadTarget::JumpWpSeq => action_jump_wp = val.round().max(0.0) as u16,
                                        NumpadTarget::ParamValue { name, param_type } => {
                                            worker.send(WorkerCmd::SetParam {
                                                name: name.clone(),
                                                value: val as f32,
                                                param_type,
                                            });
                                            toast_text = format!("Set {} = {}", name, format_edit_num(val, 4));
                                            toast_sev = 6;
                                            toast_until = Instant::now() + Duration::from_secs(3);
                                        }
                                    }
                                }
                                overlay = numpad.ret_overlay;
                                if let Some(mk) = numpad.ret_menu.take() {
                                    menu_kind = Some(mk);
                                    menu_sel = 0;
                                    menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                                }
                            } else {
                                toast_text = "Angka tidak valid!".into();
                                toast_sev = 4;
                                toast_until = Instant::now() + Duration::from_secs(2);
                            }
                        }
                        digit => {
                            if numpad.fresh {
                                numpad.buf = digit.to_string();
                                numpad.fresh = false;
                            } else if numpad.buf.len() < 15 {
                                if numpad.buf == "0" {
                                    numpad.buf = digit.to_string();
                                } else if numpad.buf == "-0" {
                                    numpad.buf = format!("-{}", digit);
                                } else {
                                    numpad.buf.push_str(digit);
                                }
                            }
                        }
                    }
                }
            }
        } else if overlay == OverlayMode::CmdPick && !plan_wps.is_empty() {
            let fmode = PICKER_FILTERS[pick_filter_idx];
            let cmds = filtered_commands(fmode, st.vehicle_class);
            if ev.jp(BTN_L1) {
                pick_filter_idx = (pick_filter_idx + PICKER_FILTERS.len() - 1) % PICKER_FILTERS.len();
                pick_sel = 0;
            } else if ev.jp(BTN_R1) {
                pick_filter_idx = (pick_filter_idx + 1) % PICKER_FILTERS.len();
                pick_sel = 0;
            } else if ev.jp(BTN_B) {
                overlay = OverlayMode::WpEdit;
            } else if fmode == "CUSTOM" {
                if ev.jp(BTN_LEFT) {
                    pick_custom_id = pick_custom_id.saturating_sub(1).max(1);
                } else if ev.jp(BTN_RIGHT) {
                    pick_custom_id = pick_custom_id.saturating_add(1);
                } else if ev.jp(BTN_L2) {
                    pick_custom_id = pick_custom_id.saturating_sub(100).max(1);
                } else if ev.jp(BTN_R2) {
                    pick_custom_id = pick_custom_id.saturating_add(100);
                } else if ev.jp(BTN_Y) || ev.jp(BTN_SELECT) {
                    open_numpad_fn(
                        "Ketik MAV_CMD ID",
                        pick_custom_id as f64,
                        0,
                        false,
                        false,
                        NumpadTarget::CustomCmdId,
                        &mut overlay,
                        &mut menu_kind,
                        &mut numpad,
                    );
                } else if ev.jp(BTN_A) || ev.jp(BTN_START) {
                    let meta = cmd_meta(pick_custom_id);
                    if let Some(w) = plan_wps.get_mut(sel_wp) {
                        w.cmd = pick_custom_id;
                        w.p1 = meta.defaults[0];
                        w.p2 = meta.defaults[1];
                        w.p3 = meta.defaults[2];
                        w.p4 = meta.defaults[3];
                    }
                    save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                    overlay = OverlayMode::WpEdit;
                }
            } else if !cmds.is_empty() {
                if ev.jp(BTN_UP) {
                    pick_sel = (pick_sel + cmds.len() - 1) % cmds.len();
                } else if ev.jp(BTN_DOWN) {
                    pick_sel = (pick_sel + 1) % cmds.len();
                } else if ev.jp(BTN_L2) {
                    pick_sel = pick_sel.saturating_sub(5);
                } else if ev.jp(BTN_R2) {
                    pick_sel = (pick_sel + 5).min(cmds.len() - 1);
                } else if ev.jp(BTN_A) || ev.jp(BTN_START) {
                    let row = cmds[pick_sel];
                    if let Some(w) = plan_wps.get_mut(sel_wp) {
                        w.cmd = row.id;
                        w.p1 = row.defaults[0];
                        w.p2 = row.defaults[1];
                        w.p3 = row.defaults[2];
                        w.p4 = row.defaults[3];
                        if row.has_pos && w.lat.abs() < 1e-4 && w.lon.abs() < 1e-4 {
                            w.lat = cursor_lat;
                            w.lon = cursor_lon;
                            if w.alt == 0.0 {
                                w.alt = cfg.default_alt;
                            }
                        }
                    }
                    save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                    overlay = OverlayMode::WpEdit;
                }
            }
        } else if overlay == OverlayMode::WpEdit && !plan_wps.is_empty() {
            if ev.jp(BTN_UP) {
                ed_row = (ed_row + 8) % 9;
            } else if ev.jp(BTN_DOWN) {
                ed_row = (ed_row + 1) % 9;
            } else if ev.jp(BTN_L1) {
                ed_step_idx = (ed_step_idx + ED_STEPS.len() - 1) % ED_STEPS.len();
            } else if ev.jp(BTN_R1) {
                ed_step_idx = (ed_step_idx + 1) % ED_STEPS.len();
            } else if ev.jp(BTN_B) {
                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                overlay = OverlayMode::None;
            } else if ev.jp(BTN_A) || ev.jp(BTN_START) {
                let w = &plan_wps[sel_wp];
                match ed_row {
                    0 => {
                        pick_custom_id = w.cmd;
                        overlay = OverlayMode::CmdPick;
                    }
                    1 => {
                        let fids: Vec<u8> = FRAME_OPTIONS.iter().map(|x| x.0).collect();
                        let cur = fids.iter().position(|&id| id == w.frame).unwrap_or(0);
                        plan_wps[sel_wp].frame = fids[(cur + 1) % fids.len()];
                        save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                    }
                    2..=5 => {
                        let p = match ed_row {
                            2 => w.p1,
                            3 => w.p2,
                            4 => w.p3,
                            _ => w.p4,
                        } as f64;
                        let lbl = cmd_meta(w.cmd).param_labels[ed_row - 2];
                        open_numpad_fn(
                            &format!("Ketik P{}: {}", ed_row - 1, lbl),
                            p,
                            3,
                            true,
                            true,
                            NumpadTarget::WpParam(ed_row),
                            &mut overlay,
                            &mut menu_kind,
                            &mut numpad,
                        );
                    }
                    6 => open_numpad_fn(
                        "Ketik Altitude (m)",
                        w.alt,
                        2,
                        true,
                        true,
                        NumpadTarget::WpAlt,
                        &mut overlay,
                        &mut menu_kind,
                        &mut numpad,
                    ),
                    7 => open_numpad_fn(
                        "Ketik Latitude (deg)",
                        w.lat,
                        6,
                        true,
                        true,
                        NumpadTarget::WpLat,
                        &mut overlay,
                        &mut menu_kind,
                        &mut numpad,
                    ),
                    _ => open_numpad_fn(
                        "Ketik Longitude (deg)",
                        w.lon,
                        6,
                        true,
                        true,
                        NumpadTarget::WpLon,
                        &mut overlay,
                        &mut menu_kind,
                        &mut numpad,
                    ),
                }
            } else if ev.jp(BTN_X) {
                if let Some(w) = plan_wps.get_mut(sel_wp) {
                    match ed_row {
                        1 => w.frame = 6,
                        2 => w.p1 = 0.0,
                        3 => w.p2 = 0.0,
                        4 => w.p3 = 0.0,
                        5 => w.p4 = 0.0,
                        6 => w.alt = 0.0,
                        _ => {}
                    }
                }
                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
            } else if ev.jp(BTN_LEFT) || ev.jp(BTN_RIGHT) {
                let sign = if ev.jp(BTN_LEFT) { -1.0 } else { 1.0 };
                let (_, step_val, step_deg) = ED_STEPS[ed_step_idx];
                if let Some(w) = plan_wps.get_mut(sel_wp) {
                    match ed_row {
                        0 => {
                            let acmds = filtered_commands("AUTO", st.vehicle_class);
                            if !acmds.is_empty() {
                                let cur = acmds.iter().position(|m| m.id == w.cmd).unwrap_or(0) as isize;
                                let nxt = (cur + sign as isize).rem_euclid(acmds.len() as isize) as usize;
                                let m = acmds[nxt];
                                w.cmd = m.id;
                                w.p1 = m.defaults[0];
                                w.p2 = m.defaults[1];
                                w.p3 = m.defaults[2];
                                w.p4 = m.defaults[3];
                            }
                        }
                        1 => {
                            let fids: Vec<u8> = FRAME_OPTIONS.iter().map(|x| x.0).collect();
                            let cur = fids.iter().position(|&id| id == w.frame).unwrap_or(0) as isize;
                            w.frame = fids[(cur + sign as isize).rem_euclid(fids.len() as isize) as usize];
                        }
                        2 => w.p1 += (sign * step_val) as f32,
                        3 => w.p2 += (sign * step_val) as f32,
                        4 => w.p3 += (sign * step_val) as f32,
                        5 => w.p4 += (sign * step_val) as f32,
                        6 => w.alt += sign * step_val,
                        7 => w.lat = (w.lat + sign * step_deg).clamp(-85.0, 85.0),
                        _ => w.lon = (w.lon + sign * step_deg).clamp(-180.0, 180.0),
                    }
                }
                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
            }
        } else if overlay == OverlayMode::Survey {
            if ev.jp(BTN_UP) {
                survey_row = (survey_row + 6) % 7;
            } else if ev.jp(BTN_DOWN) {
                survey_row = (survey_row + 1) % 7;
            } else if ev.jp(BTN_B) {
                overlay = OverlayMode::None;
            } else if ev.jp(BTN_LEFT) || ev.jp(BTN_RIGHT) {
                let sgn = if ev.jp(BTN_LEFT) { -1.0 } else { 1.0 };
                match survey_row {
                    0 => survey_cfg.alt = (survey_cfg.alt + sgn * 5.0).max(5.0),
                    1 => survey_cfg.spacing = (survey_cfg.spacing + sgn * 5.0).max(5.0),
                    2 => survey_cfg.angle = (survey_cfg.angle + sgn * 15.0).rem_euclid(360.0),
                    3 => survey_cfg.overshoot = (survey_cfg.overshoot + sgn * 5.0).max(0.0),
                    4 => survey_cfg.cam_trigg = (survey_cfg.cam_trigg + sgn * 5.0).max(0.0),
                    5 => survey_cfg.replace = !survey_cfg.replace,
                    _ => {}
                }
            } else if ev.jp(BTN_A) || ev.jp(BTN_START) {
                match survey_row {
                    0 => open_numpad_fn("Survey Alt (m)", survey_cfg.alt, 2, false, true, NumpadTarget::SurveyAlt, &mut overlay, &mut menu_kind, &mut numpad),
                    1 => open_numpad_fn("Jarak Jalur (m)", survey_cfg.spacing, 2, false, true, NumpadTarget::SurveySpacing, &mut overlay, &mut menu_kind, &mut numpad),
                    2 => open_numpad_fn("Sudut Grid (deg)", survey_cfg.angle, 2, true, true, NumpadTarget::SurveyAngle, &mut overlay, &mut menu_kind, &mut numpad),
                    3 => open_numpad_fn("Overshoot (m)", survey_cfg.overshoot, 2, false, true, NumpadTarget::SurveyOvershoot, &mut overlay, &mut menu_kind, &mut numpad),
                    4 => open_numpad_fn("Cam Trigger Dist (m)", survey_cfg.cam_trigg, 2, false, true, NumpadTarget::SurveyCamTrigg, &mut overlay, &mut menu_kind, &mut numpad),
                    5 => survey_cfg.replace = !survey_cfg.replace,
                    _ => {
                        let new_wps = generate_polygon_survey(&poly_pts, &survey_cfg, cfg.default_frame);
                        if new_wps.is_empty() {
                            toast_text = "Polygon terlalu kecil / tidak valid!".into();
                            toast_sev = 4;
                            toast_until = Instant::now() + Duration::from_secs(3);
                        } else {
                            let added = new_wps.len();
                            if survey_cfg.replace {
                                plan_wps = new_wps;
                                sel_wp = 0;
                            } else {
                                sel_wp = plan_wps.len();
                                plan_wps.extend(new_wps);
                            }
                            save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                            overlay = OverlayMode::None;
                            plan_sub = PlanSubMode::Waypoints;
                            toast_text = format!("Auto-WP Survey dibuat: +{} WP", added);
                            toast_sev = 6;
                            toast_until = Instant::now() + Duration::from_secs(4);
                        }
                    }
                }
            }
        } else if overlay == OverlayMode::Actions {
            if ev.jp(BTN_UP) {
                action_row = (action_row + 5) % 6;
                action_confirm_arm = false;
            } else if ev.jp(BTN_DOWN) {
                action_row = (action_row + 1) % 6;
                action_confirm_arm = false;
            } else if ev.jp(BTN_B) {
                overlay = OverlayMode::None;
                action_confirm_arm = false;
            } else if ev.jp(BTN_LEFT) || ev.jp(BTN_RIGHT) {
                let sgn = if ev.jp(BTN_LEFT) { -1 } else { 1 };
                let modes = action_modes_for(st.vehicle_class);
                match action_row {
                    1 => action_mode_idx = (action_mode_idx as isize + sgn).rem_euclid(modes.len() as isize) as usize,
                    2 => action_guided_alt = (action_guided_alt + sgn as f64 * 5.0).max(5.0),
                    3 => action_jump_wp = ((action_jump_wp as isize + sgn).max(0)) as u16,
                    _ => {}
                }
            } else if ev.jp(BTN_X) {
                if action_row == 2 {
                    open_numpad_fn("Guided Alt (m)", action_guided_alt, 1, false, true, NumpadTarget::GuidedAlt, &mut overlay, &mut menu_kind, &mut numpad);
                } else if action_row == 3 {
                    open_numpad_fn("Jump Ke WP #", action_jump_wp as f64, 0, false, false, NumpadTarget::JumpWpSeq, &mut overlay, &mut menu_kind, &mut numpad);
                }
            } else if ev.jp(BTN_A) || ev.jp(BTN_START) {
                let modes = action_modes_for(st.vehicle_class);
                match action_row {
                    0 => {
                        if !action_confirm_arm {
                            action_confirm_arm = true;
                        } else {
                            worker.send(WorkerCmd::ArmDisarm { arm: !st.armed });
                            action_confirm_arm = false;
                            overlay = OverlayMode::None;
                        }
                    }
                    1 => {
                        let mname = modes[action_mode_idx % modes.len()];
                        worker.send(WorkerCmd::SetMode { mode_name: mname.into() });
                        overlay = OverlayMode::None;
                    }
                    2 => {
                        let (gla, glo) = if tab == "PLAN" { (cursor_lat, cursor_lon) } else { (st.lat, st.lon) };
                        worker.send(WorkerCmd::GuidedGoto { lat: gla, lon: glo, alt_rel: action_guided_alt as f32 });
                        overlay = OverlayMode::None;
                    }
                    3 => {
                        worker.send(WorkerCmd::SetCurrentWp { seq: action_jump_wp });
                        overlay = OverlayMode::None;
                    }
                    4 => {
                        worker.send(WorkerCmd::TriggerCamera);
                        overlay = OverlayMode::None;
                    }
                    _ => {
                        worker.send(WorkerCmd::ReadWps);
                        overlay = OverlayMode::None;
                    }
                }
            }
        } else if overlay == OverlayMode::ParamEnum {
            if let Some(pname) = filtered_params.get(param_sel) {
                if let Some(m) = meta_db.lookup(st.vehicle_class, pname) {
                    let n = m.values.len().max(1);
                    if ev.jp(BTN_UP) {
                        enum_sel = (enum_sel + n - 1) % n;
                    } else if ev.jp(BTN_DOWN) {
                        enum_sel = (enum_sel + 1) % n;
                    } else if ev.jp(BTN_B) {
                        overlay = OverlayMode::None;
                    } else if ev.jp(BTN_A) || ev.jp(BTN_START) {
                        if let Some(&(v, ref lbl)) = m.values.get(enum_sel) {
                            let ptype = st.params.get(pname).map(|p| p.param_type).unwrap_or(9);
                            worker.send(WorkerCmd::SetParam { name: pname.clone(), value: v as f32, param_type: ptype });
                            toast_text = format!("{} = {} ({})", pname, v, lbl);
                            toast_sev = 6;
                            toast_until = Instant::now() + Duration::from_secs(3);
                        }
                        overlay = OverlayMode::None;
                    }
                }
            }
        } else if overlay == OverlayMode::ParamBitmask {
            if let Some(pname) = filtered_params.get(param_sel) {
                if let Some(m) = meta_db.lookup(st.vehicle_class, pname) {
                    let n = m.bitmask.len().max(1);
                    if ev.jp(BTN_UP) {
                        bitmask_sel = (bitmask_sel + n - 1) % n;
                    } else if ev.jp(BTN_DOWN) {
                        bitmask_sel = (bitmask_sel + 1) % n;
                    } else if ev.jp(BTN_B) {
                        overlay = OverlayMode::None;
                    } else if ev.jp(BTN_A) {
                        if let Some(&(b, _)) = m.bitmask.get(bitmask_sel) {
                            bitmask_val ^= 1_u64 << b;
                        }
                    } else if ev.jp(BTN_X) {
                        let ptype = st.params.get(pname).map(|p| p.param_type).unwrap_or(9);
                        open_numpad_fn(
                            &format!("Ketik {}", pname),
                            bitmask_val as f64,
                            0,
                            false,
                            false,
                            NumpadTarget::ParamValue { name: pname.clone(), param_type: ptype },
                            &mut overlay,
                            &mut menu_kind,
                            &mut numpad,
                        );
                    } else if ev.jp(BTN_Y) || ev.jp(BTN_START) {
                        let ptype = st.params.get(pname).map(|p| p.param_type).unwrap_or(9);
                        worker.send(WorkerCmd::SetParam { name: pname.clone(), value: bitmask_val as f32, param_type: ptype });
                        toast_text = format!("{} = {}", pname, bitmask_val);
                        toast_sev = 6;
                        toast_until = Instant::now() + Duration::from_secs(3);
                        overlay = OverlayMode::None;
                    }
                }
            }
        } else if overlay == OverlayMode::ParamSearch {
            if ev.jp(BTN_UP) {
                search_rc.0 = (search_rc.0 + 4) % 5;
            } else if ev.jp(BTN_DOWN) {
                search_rc.0 = (search_rc.0 + 1) % 5;
            } else if ev.jp(BTN_LEFT) {
                search_rc.1 = (search_rc.1 + 6) % 7;
            } else if ev.jp(BTN_RIGHT) {
                search_rc.1 = (search_rc.1 + 1) % 7;
            } else if ev.jp(BTN_B) {
                overlay = OverlayMode::None;
            } else if ev.jp(BTN_Y) {
                param_search = search_buf.clone();
                param_sel = 0;
                overlay = OverlayMode::None;
            } else if ev.jp(BTN_A) || ev.jp(BTN_START) {
                let k = SEARCH_KEYS[search_rc.0][search_rc.1];
                match k {
                    "DEL" => { search_buf.pop(); }
                    "CLR" => { search_buf.clear(); }
                    "OK" => {
                        param_search = search_buf.clone();
                        param_sel = 0;
                        overlay = OverlayMode::None;
                    }
                    ch => {
                        if search_buf.len() < 16 {
                            search_buf.push_str(ch);
                        }
                    }
                }
            }
        } else if let Some(mk) = menu_kind {
            if !menu_items.is_empty() {
                if ev.jp(BTN_UP) {
                    menu_sel = (menu_sel + menu_items.len() - 1) % menu_items.len();
                } else if ev.jp(BTN_DOWN) {
                    menu_sel = (menu_sel + 1) % menu_items.len();
                } else if ev.jp(BTN_B) {
                    if mk != MenuKind::Main && mk != MenuKind::ParamMenu {
                        let new_mk = MenuKind::Main;
                        menu_kind = Some(new_mk);
                        menu_sel = 0;
                        menu_items = build_menu(new_mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                    } else {
                        menu_kind = None;
                    }
                } else if ev.jp(BTN_A) || ev.jp(BTN_START) {
                    let choice = menu_items[menu_sel].clone();
                    match mk {
                        MenuKind::Main => {
                            if choice.contains("ACTIONS") {
                                menu_kind = None;
                                action_confirm_arm = false;
                                overlay = OverlayMode::Actions;
                            } else if choice.contains("Full Parameter Editor") {
                                prev_tab = tab;
                                tab = "PARAMS";
                                menu_kind = None;
                                if st.params.is_empty() {
                                    worker.send(WorkerCmd::ReadParams);
                                }
                            } else if choice.contains("FLIGHT PLAN") {
                                tab = "PLAN";
                                if st.has_gps {
                                    cursor_lat = st.lat;
                                    cursor_lon = st.lon;
                                    plan_home_lat = st.home_lat;
                                    plan_home_lon = st.home_lon;
                                }
                                if plan_wps.is_empty() && !st.fc_wps.is_empty() {
                                    plan_wps = st.fc_wps.clone();
                                }
                                menu_kind = None;
                            } else if choice.contains("FLIGHT DATA") {
                                tab = "DATA";
                                menu_kind = None;
                            } else if choice.contains("Customize QUICK") {
                                fd_idx = 1;
                                edit_quick = true;
                                menu_kind = None;
                            } else if choice.contains("Map Source") {
                                map_src = if map_src == "sat" { "osm".into() } else { "sat".into() };
                                cfg.map_source = map_src.clone();
                                save_config(&base_cache, &cfg);
                                menu_kind = None;
                            } else if choice.contains("Pre-Cache") {
                                let (la, lo) = if tab == "PLAN" { (cursor_lat, cursor_lon) } else { (st.lat, st.lon) };
                                let cnt = tiles.precache_area(&map_src, la, lo, &[14, 15, 16, 17]);
                                toast_text = format!("Map cache done (+{} tiles)", cnt);
                                toast_sev = 6;
                                toast_until = Instant::now() + Duration::from_secs(4);
                                menu_kind = None;
                            } else if choice.contains("Voice Alerts") {
                                cfg.voice_enabled = !cfg.voice_enabled;
                                audio.enabled = cfg.voice_enabled;
                                save_config(&base_cache, &cfg);
                                menu_kind = None;
                            } else if choice.contains("Select Connection") {
                                let new_mk = MenuKind::Conn;
                                menu_kind = Some(new_mk);
                                menu_sel = 0;
                                menu_items = build_menu(new_mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                            } else if choice.contains("Center Map on Drone") {
                                cursor_lat = st.lat;
                                cursor_lon = st.lon;
                                menu_kind = None;
                            } else if choice.contains("Polygon & Auto-WP") {
                                plan_sub = PlanSubMode::PolySurvey;
                                plan_view = "map";
                                menu_kind = None;
                            } else if choice.contains("GeoFence & Rally") {
                                plan_sub = PlanSubMode::FenceRally;
                                plan_view = "map";
                                menu_kind = None;
                            } else if choice.contains("Return to Waypoint") {
                                plan_sub = PlanSubMode::Waypoints;
                                menu_kind = None;
                            } else if choice.contains("Generate Auto-WP Survey") {
                                menu_kind = None;
                                if poly_pts.len() >= 3 {
                                    survey_row = 0;
                                    overlay = OverlayMode::Survey;
                                } else {
                                    toast_text = "Need at least 3 polygon points (press A)".into();
                                    toast_sev = 4;
                                    toast_until = Instant::now() + Duration::from_secs(3);
                                }
                            } else if choice.contains("Clear All Polygon") {
                                poly_pts.clear();
                                poly_sel = 0;
                                menu_kind = None;
                            } else if choice.contains("Upload Fence") {
                                worker.send(WorkerCmd::WriteFence { pts: fence_pts.clone() });
                                worker.send(WorkerCmd::WriteRally { pts: rally_pts.clone() });
                                menu_kind = None;
                            } else if choice.contains("Clear Fence") {
                                fence_pts.clear();
                                rally_pts.clear();
                                fr_sel = 0;
                                menu_kind = None;
                            } else if choice.contains("Edit WP Detail") {
                                menu_kind = None;
                                if !plan_wps.is_empty() {
                                    ed_row = 0;
                                    overlay = OverlayMode::WpEdit;
                                }
                            } else if choice.contains("Review Table") {
                                plan_view = if plan_view == "grid" { "map" } else { "grid" };
                                menu_kind = None;
                            } else if choice.contains("Insert Takeoff") {
                                let (tcmd, talt, tp) = match st.vehicle_class {
                                    'V' => (84u16, 30.0_f64, [0.0, 0.0, 0.0, 0.0]),
                                    'C' => (22u16, 15.0_f64, [0.0, 0.0, 0.0, 0.0]),
                                    'P' => (22u16, 35.0_f64, [15.0, 0.0, 0.0, 0.0]),
                                    _ => (16u16, 0.0_f64, [0.0, 0.0, 0.0, 0.0]),
                                };
                                let w = Waypoint::new(cursor_lat, cursor_lon, talt, tcmd, cfg.default_frame, Some(tp));
                                plan_wps.insert(sel_wp.min(plan_wps.len()), w);
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                menu_kind = None;
                            } else if choice.contains("Insert WP at Cursor") {
                                let w = Waypoint::new(cursor_lat, cursor_lon, cfg.default_alt, 16, cfg.default_frame, None);
                                plan_wps.insert(sel_wp.min(plan_wps.len()), w);
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                menu_kind = None;
                            } else if choice.contains("Duplicate Selected") && !plan_wps.is_empty() {
                                let dup = plan_wps[sel_wp].clone();
                                plan_wps.insert(sel_wp + 1, dup);
                                sel_wp += 1;
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                menu_kind = None;
                            } else if choice.contains("Move WP Up") && sel_wp > 0 {
                                plan_wps.swap(sel_wp - 1, sel_wp);
                                sel_wp -= 1;
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                menu_kind = None;
                            } else if choice.contains("Move WP Down") && sel_wp + 1 < plan_wps.len() {
                                plan_wps.swap(sel_wp, sel_wp + 1);
                                sel_wp += 1;
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                menu_kind = None;
                            } else if choice.contains("Read WPs") {
                                last_fc_wps_seq = st.fc_wps_seq;
                                if worker.send(WorkerCmd::ReadWps) {
                                    pending_read_apply = true;
                                }
                                menu_kind = None;
                            } else if choice.contains("Write WPs") {
                                if plan_wps.is_empty() {
                                    toast_text = "Mission empty! Add WP or use Clear".into();
                                    toast_sev = 4;
                                    toast_until = Instant::now() + Duration::from_secs(3);
                                } else {
                                    worker.send(WorkerCmd::WriteWps {
                                        wps: plan_wps.clone(),
                                        home: Some((plan_home_lat, plan_home_lon, plan_home_alt)),
                                    });
                                }
                                menu_kind = None;
                            } else if choice.contains("Plan Options") {
                                let new_mk = MenuKind::PlanOpts;
                                menu_kind = Some(new_mk);
                                menu_sel = 0;
                                menu_items = build_menu(new_mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                            } else if choice.contains("Offline Mission Files") {
                                let new_mk = MenuKind::Files;
                                menu_kind = Some(new_mk);
                                menu_sel = 0;
                                menu_items = build_menu(new_mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                            } else if choice.contains("Clear All WPs") {
                                plan_wps.clear();
                                sel_wp = 0;
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                menu_kind = None;
                            } else if choice.contains("Exit to RetroPie") {
                                break 'main_loop;
                            }
                        }
                        MenuKind::PlanOpts => {
                            if choice.contains("Enter Default Alt") {
                                open_numpad_fn(
                                    "Enter Default Alt (m)",
                                    cfg.default_alt,
                                    2,
                                    false,
                                    true,
                                    NumpadTarget::DefaultAlt,
                                    &mut overlay,
                                    &mut menu_kind,
                                    &mut numpad,
                                );
                            } else if choice.contains("+10m") {
                                cfg.default_alt = (cfg.default_alt + 10.0).min(2000.0);
                                save_config(&base_cache, &cfg);
                                menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                            } else if choice.contains("-10m") {
                                cfg.default_alt = (cfg.default_alt - 10.0).max(5.0);
                                save_config(&base_cache, &cfg);
                                menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                            } else if choice.contains("Default Frame") {
                                let fids = [6u8, 5, 11];
                                let cur = fids.iter().position(|&id| id == cfg.default_frame).unwrap_or(0);
                                cfg.default_frame = fids[(cur + 1) % fids.len()];
                                save_config(&base_cache, &cfg);
                                menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                            } else if choice.contains("Apply Default") {
                                for w in &mut plan_wps {
                                    if cmd_meta(w.cmd).has_pos {
                                        w.alt = cfg.default_alt;
                                        w.frame = cfg.default_frame;
                                    }
                                }
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                menu_kind = None;
                            } else if choice.contains("Offline Vehicle") {
                                let vo = ["V", "C", "P", "R"];
                                let cur = vo.iter().position(|&v| v == cfg.offline_vehicle).unwrap_or(0);
                                let nxt = vo[(cur + 1) % vo.len()];
                                cfg.offline_vehicle = nxt.into();
                                if let Ok(mut s) = st_arc.lock() {
                                    if !s.connected {
                                        s.vehicle_class = nxt.chars().next().unwrap_or('V');
                                    }
                                }
                                save_config(&base_cache, &cfg);
                                worker.update_config(cfg.clone());
                                if cfg.conn_mode == "demo" {
                                    worker.start("demo");
                                }
                                menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
                            } else if choice.contains("Set Planned Home") {
                                plan_home_lat = cursor_lat;
                                plan_home_lon = cursor_lon;
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                menu_kind = None;
                            } else if choice.contains("Center Map") {
                                if st.connected || st.has_gps {
                                    cursor_lat = st.lat;
                                    cursor_lon = st.lon;
                                } else {
                                    cursor_lat = plan_home_lat;
                                    cursor_lon = plan_home_lon;
                                }
                                menu_kind = None;
                            }
                        }
                        MenuKind::Files => {
                            if menu_sel == 0 {
                                let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
                                let p = missions_dir.join(format!("mission_{}.waypoints", secs));
                                let _ = save_waypoints_file(&p, &plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                toast_text = "New mission saved!".into();
                                toast_sev = 6;
                                toast_until = Instant::now() + Duration::from_secs(3);
                            } else if menu_sel == 1 {
                                save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                            } else if let Some(fnm) = file_entries.get(menu_sel - 2) {
                                if let Ok((wps, h_opt)) = load_waypoints_file(&missions_dir.join(fnm)) {
                                    plan_wps = wps;
                                    sel_wp = 0;
                                    if let Some((hla, hlo, halt)) = h_opt {
                                        if hla.abs() > 1e-4 {
                                            plan_home_lat = hla;
                                            plan_home_lon = hlo;
                                            plan_home_alt = halt;
                                        }
                                    }
                                    save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                }
                            }
                            menu_kind = None;
                        }
                        MenuKind::Conn => {
                            let new_m = match menu_sel {
                                0 => "udp",
                                1 => "tcp",
                                2 => "demo",
                                3 => {
                                    cfg.bt_baud = 57600;
                                    "usb"
                                }
                                4 => {
                                    cfg.bt_baud = 115200;
                                    "usb"
                                }
                                _ => "bt",
                            };
                            cfg.conn_mode = new_m.into();
                            save_config(&base_cache, &cfg);
                            worker.update_config(cfg.clone());
                            worker.start(new_m);
                            menu_kind = None;
                        }
                        MenuKind::ParamMenu => {
                            if menu_sel == 0 {
                                worker.send(WorkerCmd::ReadParams);
                                menu_kind = None;
                            } else if menu_sel == 1 {
                                let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
                                let map_save: BTreeMap<String, f32> = st.params.iter().map(|(k, v)| (k.clone(), v.value)).collect();
                                let _ = save_params_file(&params_dir.join(format!("backup_{}.param", secs)), &map_save);
                                toast_text = format!("Params saved ({} entries)", map_save.len());
                                toast_sev = 6;
                                toast_until = Instant::now() + Duration::from_secs(3);
                                menu_kind = None;
                            } else if menu_sel == 2 {
                                tab = prev_tab;
                                menu_kind = None;
                            } else if let Some(fnm) = file_entries.get(menu_sel - 3) {
                                if let Ok(pairs) = load_params_file(&params_dir.join(fnm)) {
                                    let n = pairs.len();
                                    for (k, v) in pairs {
                                        let pt = st.params.get(&k).map(|p| p.param_type).unwrap_or(9);
                                        worker.send(WorkerCmd::SetParam { name: k, value: v, param_type: pt });
                                    }
                                    toast_text = format!("Loaded & sent: {} params", n);
                                    toast_sev = 6;
                                    toast_until = Instant::now() + Duration::from_secs(4);
                                }
                                menu_kind = None;
                            }
                        }
                    }
                }
            }
        } else {
            // Top-level Tab Handling
            if ev.jp(BTN_START) {
                let mk = if tab == "PARAMS" { MenuKind::ParamMenu } else { MenuKind::Main };
                menu_kind = Some(mk);
                menu_sel = 0;
                menu_items = build_menu(mk, tab, plan_view, plan_sub, &cfg, &map_src, &missions_dir, &params_dir, &mut file_entries);
            } else if ev.jp(BTN_Y) && !edit_quick {
                prev_tab = tab;
                tab = match tab {
                    "DATA" => "PLAN",
                    "PLAN" => "PARAMS",
                    _ => "DATA",
                };
                if tab == "PLAN" {
                    if st.has_gps {
                        cursor_lat = st.lat;
                        cursor_lon = st.lon;
                        plan_home_lat = st.home_lat;
                        plan_home_lon = st.home_lon;
                    }
                    if plan_wps.is_empty() && !st.fc_wps.is_empty() {
                        plan_wps = st.fc_wps.clone();
                    }
                } else if tab == "PARAMS" && st.params.is_empty() {
                    worker.send(WorkerCmd::ReadParams);
                }
            } else if tab == "PARAMS" {
                if ev.jp(BTN_B) {
                    tab = prev_tab;
                } else if ev.jp(BTN_L1) {
                    let glen = param_groups_for(st.vehicle_class).len();
                    param_group_idx = (param_group_idx + glen - 1) % glen;
                    param_sel = 0;
                } else if ev.jp(BTN_R1) {
                    let glen = param_groups_for(st.vehicle_class).len();
                    param_group_idx = (param_group_idx + 1) % glen;
                    param_sel = 0;
                } else if ev.jp(BTN_UP) && !filtered_params.is_empty() {
                    param_sel = (param_sel + filtered_params.len() - 1) % filtered_params.len();
                } else if ev.jp(BTN_DOWN) && !filtered_params.is_empty() {
                    param_sel = (param_sel + 1) % filtered_params.len();
                } else if ev.jp(BTN_L2) && !filtered_params.is_empty() {
                    param_sel = param_sel.saturating_sub(8);
                } else if ev.jp(BTN_R2) && !filtered_params.is_empty() {
                    param_sel = (param_sel + 8).min(filtered_params.len() - 1);
                } else if ev.jp(BTN_SELECT) {
                    search_buf = param_search.clone();
                    search_rc = (0, 0);
                    overlay = OverlayMode::ParamSearch;
                } else if ev.jp(BTN_X) {
                    if !param_search.is_empty() {
                        param_search.clear();
                        param_sel = 0;
                    } else if let Some(pname) = filtered_params.get(param_sel) {
                        if let Some(pe) = st.params.get(pname) {
                            open_numpad_fn(
                                &format!("Set {}", pname),
                                pe.value as f64,
                                4,
                                true,
                                true,
                                NumpadTarget::ParamValue { name: pname.clone(), param_type: pe.param_type },
                                &mut overlay,
                                &mut menu_kind,
                                &mut numpad,
                            );
                        }
                    }
                } else if ev.jp(BTN_A) {
                    if let Some(pname) = filtered_params.get(param_sel) {
                        if let Some(pe) = st.params.get(pname) {
                            let meta = meta_db.lookup(st.vehicle_class, pname);
                            if let Some(m) = meta {
                                if !m.bitmask.is_empty() {
                                    bitmask_val = pe.value.round().max(0.0) as u64;
                                    bitmask_sel = 0;
                                    overlay = OverlayMode::ParamBitmask;
                                } else if !m.values.is_empty() {
                                    enum_sel = m.values.iter().position(|&(v, _)| (v as f32 - pe.value).abs() < 0.01).unwrap_or(0);
                                    overlay = OverlayMode::ParamEnum;
                                } else {
                                    open_numpad_fn(
                                        &format!("Set {}", pname),
                                        pe.value as f64,
                                        4,
                                        true,
                                        true,
                                        NumpadTarget::ParamValue { name: pname.clone(), param_type: pe.param_type },
                                        &mut overlay,
                                        &mut menu_kind,
                                        &mut numpad,
                                    );
                                }
                            } else {
                                open_numpad_fn(
                                    &format!("Set {}", pname),
                                    pe.value as f64,
                                    4,
                                    true,
                                    true,
                                    NumpadTarget::ParamValue { name: pname.clone(), param_type: pe.param_type },
                                    &mut overlay,
                                    &mut menu_kind,
                                    &mut numpad,
                                );
                            }
                        }
                    }
                }
            } else if tab == "DATA" {
                if ev.jp(BTN_SELECT) {
                    if fd_idx != 1 {
                        fd_idx = 1;
                        edit_quick = true;
                    } else {
                        edit_quick = !edit_quick;
                        if !edit_quick {
                            save_config(&base_cache, &cfg);
                        }
                    }
                } else if edit_quick {
                    if ev.jp(BTN_LEFT) {
                        quick_slot = (quick_slot + 5) % 6;
                    } else if ev.jp(BTN_RIGHT) {
                        quick_slot = (quick_slot + 1) % 6;
                    } else if ev.jp(BTN_UP) || ev.jp(BTN_DOWN) {
                        let cur_k = &cfg.quick_slots[quick_slot];
                        let cur_i = QUICK_FIELDS.iter().position(|q| q.key == cur_k).unwrap_or(0) as isize;
                        let step = if ev.jp(BTN_UP) { -1 } else { 1 };
                        let nxt = (cur_i + step).rem_euclid(QUICK_FIELDS.len() as isize) as usize;
                        cfg.quick_slots[quick_slot] = QUICK_FIELDS[nxt].key.into();
                    } else if ev.jp(BTN_A) || ev.jp(BTN_B) {
                        edit_quick = false;
                        save_config(&base_cache, &cfg);
                    }
                } else if ev.jp(BTN_A) {
                    action_confirm_arm = false;
                    overlay = OverlayMode::Actions;
                } else if ev.jp(BTN_L1) {
                    fd_idx = (fd_idx + fd_views.len() - 1) % fd_views.len();
                } else if ev.jp(BTN_R1) {
                    fd_idx = (fd_idx + 1) % fd_views.len();
                } else if ev.jp(BTN_L2) {
                    zoom = zoom.saturating_sub(1).max(12);
                    cfg.map_zoom = zoom;
                } else if ev.jp(BTN_R2) {
                    zoom = (zoom + 1).min(18);
                    cfg.map_zoom = zoom;
                }
            } else {
                // tab == "PLAN"
                if ev.jp(BTN_SELECT) {
                    plan_view = if plan_view == "map" { "grid" } else { "map" };
                } else if plan_view == "grid" {
                    if ev.jp(BTN_UP) && !plan_wps.is_empty() {
                        sel_wp = (sel_wp + plan_wps.len() - 1) % plan_wps.len();
                    } else if ev.jp(BTN_DOWN) && !plan_wps.is_empty() {
                        sel_wp = (sel_wp + 1) % plan_wps.len();
                    } else if ev.jp(BTN_A) && !plan_wps.is_empty() {
                        ed_row = 0;
                        overlay = OverlayMode::WpEdit;
                    } else if ev.jp(BTN_B) {
                        plan_view = "map";
                    } else if ev.jp(BTN_L1) && sel_wp > 0 {
                        plan_wps.swap(sel_wp - 1, sel_wp);
                        sel_wp -= 1;
                        save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                    } else if ev.jp(BTN_R1) && sel_wp + 1 < plan_wps.len() {
                        plan_wps.swap(sel_wp, sel_wp + 1);
                        sel_wp += 1;
                        save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                    } else if ev.jp(BTN_L2) && !plan_wps.is_empty() {
                        plan_wps[sel_wp].alt = (plan_wps[sel_wp].alt - 10.0).max(0.0);
                        save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                    } else if ev.jp(BTN_R2) && !plan_wps.is_empty() {
                        plan_wps[sel_wp].alt += 10.0;
                        save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                    } else if ev.jp(BTN_X) && !plan_wps.is_empty() {
                        plan_wps.remove(sel_wp);
                        if sel_wp >= plan_wps.len() && !plan_wps.is_empty() {
                            sel_wp = plan_wps.len() - 1;
                        }
                        save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                    }
                } else {
                    let (mut fx, mut fy) = deg2num(cursor_lat, cursor_lon, zoom);
                    let mut moved = false;
                    if ev.is_held(BTN_LEFT) { fx -= 0.035; moved = true; }
                    if ev.is_held(BTN_RIGHT) { fx += 0.035; moved = true; }
                    if ev.is_held(BTN_UP) { fy -= 0.035; moved = true; }
                    if ev.is_held(BTN_DOWN) { fy += 0.035; moved = true; }
                    if moved {
                        let (nla, nlo) = num2deg(fx, fy, zoom);
                        cursor_lat = nla;
                        cursor_lon = nlo;
                    }
                    if ev.jp(BTN_L2) {
                        zoom = zoom.saturating_sub(1).max(12);
                    } else if ev.jp(BTN_R2) {
                        zoom = (zoom + 1).min(18);
                    } else {
                        match plan_sub {
                            PlanSubMode::PolySurvey => {
                                if ev.jp(BTN_A) {
                                    poly_pts.push((cursor_lat, cursor_lon));
                                    poly_sel = poly_pts.len() - 1;
                                } else if ev.jp(BTN_B) {
                                    if poly_pts.len() >= 3 {
                                        survey_row = 0;
                                        overlay = OverlayMode::Survey;
                                    } else {
                                        toast_text = "Butuh min 3 titik polygon (tekan A)".into();
                                        toast_sev = 4;
                                        toast_until = Instant::now() + Duration::from_secs(3);
                                    }
                                } else if ev.jp(BTN_X) && !poly_pts.is_empty() {
                                    poly_pts.remove(poly_sel);
                                    if poly_sel >= poly_pts.len() && !poly_pts.is_empty() {
                                        poly_sel = poly_pts.len() - 1;
                                    }
                                } else if ev.jp(BTN_L1) && !poly_pts.is_empty() {
                                    poly_sel = (poly_sel + poly_pts.len() - 1) % poly_pts.len();
                                } else if ev.jp(BTN_R1) && !poly_pts.is_empty() {
                                    poly_sel = (poly_sel + 1) % poly_pts.len();
                                }
                            }
                            PlanSubMode::FenceRally => {
                                if ev.jp(BTN_L1) || ev.jp(BTN_R1) {
                                    fr_kind_rally = !fr_kind_rally;
                                    fr_sel = 0;
                                } else if ev.jp(BTN_A) {
                                    if !fr_kind_rally {
                                        fence_pts.push((cursor_lat, cursor_lon));
                                        fr_sel = fence_pts.len() - 1;
                                    } else {
                                        rally_pts.push((cursor_lat, cursor_lon, cfg.default_alt));
                                        fr_sel = rally_pts.len() - 1;
                                    }
                                } else if ev.jp(BTN_X) {
                                    if !fr_kind_rally && !fence_pts.is_empty() {
                                        fence_pts.remove(fr_sel.min(fence_pts.len() - 1));
                                        if fr_sel >= fence_pts.len() && !fence_pts.is_empty() {
                                            fr_sel = fence_pts.len() - 1;
                                        }
                                    } else if fr_kind_rally && !rally_pts.is_empty() {
                                        rally_pts.remove(fr_sel.min(rally_pts.len() - 1));
                                        if fr_sel >= rally_pts.len() && !rally_pts.is_empty() {
                                            fr_sel = rally_pts.len() - 1;
                                        }
                                    }
                                } else if ev.jp(BTN_B) {
                                    worker.send(WorkerCmd::WriteFence { pts: fence_pts.clone() });
                                    worker.send(WorkerCmd::WriteRally { pts: rally_pts.clone() });
                                }
                            }
                            PlanSubMode::Waypoints => {
                                if ev.jp(BTN_A) {
                                    plan_wps.push(Waypoint::new(cursor_lat, cursor_lon, cfg.default_alt, 16, cfg.default_frame, None));
                                    sel_wp = plan_wps.len() - 1;
                                    save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                } else if ev.jp(BTN_B) && !plan_wps.is_empty() {
                                    ed_row = 0;
                                    overlay = OverlayMode::WpEdit;
                                } else if ev.jp(BTN_X) && !plan_wps.is_empty() {
                                    plan_wps.remove(sel_wp);
                                    if sel_wp >= plan_wps.len() && !plan_wps.is_empty() {
                                        sel_wp = plan_wps.len() - 1;
                                    }
                                    save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
                                } else if ev.jp(BTN_L1) && !plan_wps.is_empty() {
                                    sel_wp = (sel_wp + plan_wps.len() - 1) % plan_wps.len();
                                } else if ev.jp(BTN_R1) && !plan_wps.is_empty() {
                                    sel_wp = (sel_wp + 1) % plan_wps.len();
                                }
                            }
                        }
                    }
                }
            }
        }

        // Render UI Frame
        canvas.clear(COL_BG);
        let fd_view = fd_views[fd_idx];
        let sub_lbl_owned: String = if tab == "DATA" {
            let short = match fd_idx {
                0 => "MAP",
                1 => "QCK",
                2 => "MSG",
                3 => "HLTH",
                _ => "FULL",
            };
            format!("{}/5 {}", fd_idx + 1, short)
        } else if tab == "PLAN" {
            if plan_view == "grid" {
                "GRID".into()
            } else {
                match plan_sub {
                    PlanSubMode::PolySurvey => "POLY".into(),
                    PlanSubMode::FenceRally => "FNCE".into(),
                    PlanSubMode::Waypoints => "MAP".into(),
                }
            }
        } else {
            String::new()
        };
        draw_topbar(&mut canvas, &mut fonts, &st, tab, &sub_lbl_owned);

        let mut hint: &str;
        if tab == "DATA" {
            let left = Rect::new(0, 24, 256, SCREEN_H - 42);
            let right = Rect::new(256, 24, 256, SCREEN_H - 42);
            let full = Rect::new(0, 24, SCREEN_W, SCREEN_H - 42);
            match fd_view {
                "HUD+MAP" => {
                    draw_hud(&mut canvas, &mut fonts, left, &st);
                    draw_map(&mut canvas, &mut fonts, right, &tiles, &map_src, st.lat, st.lon, zoom, &st, &st.fc_wps, -1, false, None, &[], -1, &fence_pts, &rally_pts);
                }
                "HUD+QUICK" => {
                    draw_hud(&mut canvas, &mut fonts, left, &st);
                    draw_quick_grid(&mut canvas, &mut fonts, right, &st, &cfg.quick_slots, edit_quick, quick_slot);
                }
                "HUD+MSG" => {
                    draw_hud(&mut canvas, &mut fonts, left, &st);
                    draw_messages_panel(&mut canvas, &mut fonts, right, &st);
                }
                "HUD+HEALTH" => {
                    draw_hud(&mut canvas, &mut fonts, left, &st);
                    draw_health_panel(&mut canvas, &mut fonts, right, &st);
                }
                _ => {
                    draw_map(&mut canvas, &mut fonts, full, &tiles, &map_src, st.lat, st.lon, zoom, &st, &st.fc_wps, -1, false, None, &[], -1, &fence_pts, &rally_pts);
                }
            }
            hint = if edit_quick {
                "EDIT QUICK: L/R=Slot  U/D=Field  A/SEL=Save"
            } else {
                "L1/R1:View  L2/R2:Zoom  A:Actions  Y:Tab  SEL:Quick  START:Menu"
            };
        } else if tab == "PARAMS" {
            draw_params_screen(&mut canvas, &mut fonts, &st, &meta_db, &filtered_params, param_sel, param_group_idx, &param_search);
            hint = if param_search.is_empty() {
                "U/D:Param  L1/R1:Group  SEL:Search  A:Edit  X:Numpad  Y:Tab  START:Menu"
            } else {
                "U/D:Param  L1/R1:Group  SEL:Search  X:Clear  A:Edit  Y:Tab  START:Menu"
            };
        } else if plan_view == "grid" {
            draw_mission_grid(&mut canvas, &mut fonts, &plan_wps, sel_wp, plan_home_lat, plan_home_lon, plan_home_alt, &st, &cfg);
            hint = "U/D:Select  A:EditDetail  L1/R1:Order  SEL:Map  Y:Tab  START:Menu";
        } else {
            let mrect = Rect::new(0, 24, 344, SCREEN_H - 42);
            let lrect = Rect::new(344, 24, SCREEN_W - 344, SCREEN_H - 42);
            let psel = if plan_sub == PlanSubMode::PolySurvey { poly_sel as isize } else { -1 };
            let est_wps = if poly_pts.len() >= 3 {
                generate_polygon_survey(&poly_pts, &survey_cfg, cfg.default_frame).len()
            } else {
                0
            };
            draw_map(
                &mut canvas,
                &mut fonts,
                mrect,
                &tiles,
                &map_src,
                cursor_lat,
                cursor_lon,
                zoom,
                &st,
                &plan_wps,
                sel_wp as isize,
                true,
                Some((plan_home_lat, plan_home_lon)),
                &poly_pts,
                psel,
                &fence_pts,
                &rally_pts,
            );
            draw_plan_side_panel(
                &mut canvas,
                &mut fonts,
                lrect,
                plan_sub,
                &st,
                &cfg,
                cursor_lat,
                cursor_lon,
                &plan_wps,
                sel_wp,
                plan_home_lat,
                plan_home_lon,
                plan_home_alt,
                &poly_pts,
                poly_sel,
                est_wps,
                &fence_pts,
                &rally_pts,
                fr_kind_rally,
                fr_sel,
            );
            hint = match plan_sub {
                PlanSubMode::PolySurvey => "POLY: D-Pad:Map A:+Point X:Del L1/R1:Pick B:Survey START:Menu",
                PlanSubMode::FenceRally => "FENCE/RALLY: D-Pad:Map A:+Point X:Del L1/R1:Toggle B:Upload START:Menu",
                PlanSubMode::Waypoints => "D-Pad:Map  A:+WP  B:Detail  SEL:Table  X:Del  START:Menu",
            };
        }

        // Overlays
        match overlay {
            OverlayMode::WpEdit if !plan_wps.is_empty() => {
                draw_wp_editor(&mut canvas, &mut fonts, &plan_wps[sel_wp], sel_wp, ed_row, ed_step_idx, st.vehicle_class);
                hint = "U/D:Row  L/R:Adjust  A:Cmd/Numpad  L1/R1:Step  X:Zero  B:Close";
            }
            OverlayMode::CmdPick if !plan_wps.is_empty() => {
                let fmode = PICKER_FILTERS[pick_filter_idx];
                let cmds = filtered_commands(fmode, st.vehicle_class);
                draw_cmd_picker(&mut canvas, &mut fonts, &cmds, pick_sel, fmode, st.vehicle_class, pick_custom_id);
                hint = "U/D:Cmd  L1/R1:FilterClass  Y:CustomID  A:Apply  B:Cancel";
            }
            OverlayMode::Survey => {
                let est = generate_polygon_survey(&poly_pts, &survey_cfg, cfg.default_frame).len();
                draw_survey_dialog(&mut canvas, &mut fonts, &survey_cfg, poly_pts.len(), survey_row, est);
                hint = "U/D:Row  L/R:Adjust  A:Numpad/Generate  B:Close";
            }
            OverlayMode::Actions => {
                draw_actions_dialog(&mut canvas, &mut fonts, &st, action_row, action_mode_idx, action_guided_alt, action_jump_wp, action_confirm_arm);
                hint = "U/D:Select  L/R:Value  X:Numpad  A:Execute  B:Close";
            }
            OverlayMode::Numpad => {
                match numpad.ret_overlay {
                    OverlayMode::WpEdit if !plan_wps.is_empty() => draw_wp_editor(&mut canvas, &mut fonts, &plan_wps[sel_wp], sel_wp, ed_row, ed_step_idx, st.vehicle_class),
                    OverlayMode::CmdPick if !plan_wps.is_empty() => {
                        let fmode = PICKER_FILTERS[pick_filter_idx];
                        let cmds = filtered_commands(fmode, st.vehicle_class);
                        draw_cmd_picker(&mut canvas, &mut fonts, &cmds, pick_sel, fmode, st.vehicle_class, pick_custom_id);
                    }
                    OverlayMode::Survey => {
                        let est = generate_polygon_survey(&poly_pts, &survey_cfg, cfg.default_frame).len();
                        draw_survey_dialog(&mut canvas, &mut fonts, &survey_cfg, poly_pts.len(), survey_row, est);
                    }
                    OverlayMode::Actions => {
                        draw_actions_dialog(&mut canvas, &mut fonts, &st, action_row, action_mode_idx, action_guided_alt, action_jump_wp, action_confirm_arm);
                    }
                    _ => {}
                }
                draw_numpad(&mut canvas, &mut fonts, &numpad.title, &numpad.buf, numpad.r, numpad.c, numpad.fresh);
                hint = "D-Pad:Select  A:Press  X:Del  Y:OK  B:Cancel";
            }
            OverlayMode::ParamEnum => {
                if let Some(pname) = filtered_params.get(param_sel) {
                    if let Some(m) = meta_db.lookup(st.vehicle_class, pname) {
                        draw_enum_picker(&mut canvas, &mut fonts, pname, &m.values, enum_sel);
                    }
                }
                hint = "U/D:Option  A:SendFC  B:Cancel";
            }
            OverlayMode::ParamBitmask => {
                if let Some(pname) = filtered_params.get(param_sel) {
                    if let Some(m) = meta_db.lookup(st.vehicle_class, pname) {
                        draw_bitmask_dialog(&mut canvas, &mut fonts, pname, &m.bitmask, bitmask_val, bitmask_sel);
                    }
                }
                hint = "A:Toggle  Y:SendFC  X:Numpad  B:Cancel";
            }
            OverlayMode::ParamSearch => {
                draw_search_kbd(&mut canvas, &mut fonts, &search_buf, search_rc.0, search_rc.1);
                hint = "D-Pad:Char  A:Type  Y:ApplyFilter  B:Close";
            }
            _ => {}
        }

        if Instant::now() < toast_until && !toast_text.is_empty() && overlay == OverlayMode::None && menu_kind.is_none() {
            draw_toast(&mut canvas, &mut fonts, &toast_text, toast_sev);
        }
        draw_footer(&mut canvas, &mut fonts, hint);

        if let Some(mk) = menu_kind {
            let mtitle = match mk {
                MenuKind::Main => "POCKETGCS MENU",
                MenuKind::Conn => "SELECT TELEMETRY LINK",
                MenuKind::PlanOpts => "FLIGHT PLAN OPTIONS",
                MenuKind::Files => "MISSION FILES (.WAYPOINTS)",
                MenuKind::ParamMenu => "PARAMETER MENU (.PARAM)",
            };
            draw_menu_overlay(&mut canvas, &mut fonts, mtitle, &menu_items, menu_sel);
        }

        canvas.present();
        thread::sleep(Duration::from_millis(66)); // ~15 fps crisp & low CPU on Pi Zero 2W
    }

    canvas.clear(Rgb(0, 0, 0));
    canvas.present();
    if let Ok(final_st) = st_arc.lock() {
        cfg.last_lat = if final_st.connected || final_st.has_gps { final_st.lat } else { cursor_lat };
        cfg.last_lon = if final_st.connected || final_st.has_gps { final_st.lon } else { cursor_lon };
    }
    save_config(&base_cache, &cfg);
    save_draft(&plan_wps, plan_home_lat, plan_home_lon, plan_home_alt);
    worker.stop();
}
