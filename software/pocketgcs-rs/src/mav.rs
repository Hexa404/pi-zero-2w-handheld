use crate::geo::haversine_m;
use crate::params::seed_demo_params;
use crate::types::{normalize_frame, Config, ParamEntry, TelemetryState, Waypoint};
use mavlink::ardupilotmega::{
    MavCmd, MavFrame, MavMessage, MavMissionResult, MavModeFlag, MavParamType,
    PositionTargetTypemask, RallyFlags, COMMAND_LONG_DATA, FENCE_POINT_DATA,
    MISSION_ACK_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MISSION_REQUEST_INT_DATA,
    MISSION_REQUEST_LIST_DATA, MISSION_SET_CURRENT_DATA, PARAM_REQUEST_LIST_DATA,
    PARAM_REQUEST_READ_DATA, PARAM_SET_DATA, RALLY_POINT_DATA, REQUEST_DATA_STREAM_DATA,
    SET_POSITION_TARGET_GLOBAL_INT_DATA,
};
use mavlink::peek_reader::PeekReader;
use mavlink::{read_versioned_msg, write_versioned_msg, MavConnection, MavHeader, MavlinkVersion};
use num_traits::FromPrimitive;
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufWriter, Cursor, Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::ops::DerefMut;
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

#[derive(Clone, Debug)]
pub enum WorkerCmd {
    ReadWps,
    WriteWps { wps: Vec<Waypoint>, home: Option<(f64, f64, f64)> },
    WriteFence { pts: Vec<(f64, f64)> },
    WriteRally { pts: Vec<(f64, f64, f64)> },
    ReadParams,
    SetParam { name: String, value: f32, param_type: u8 },
    ArmDisarm { arm: bool },
    SetMode { mode_name: String },
    GuidedGoto { lat: f64, lon: f64, alt_rel: f32 },
    SetCurrentWp { seq: u16 },
    TriggerCamera,
    Stop,
}

struct UdpMavConn {
    sock: UdpSocket,
    peer: Mutex<Option<SocketAddr>>,
    rx_buf: Mutex<Vec<u8>>,
    protocol_version: MavlinkVersion,
}

impl UdpMavConn {
    fn bind(port: u16) -> io::Result<Self> {
        let sock = UdpSocket::bind(("0.0.0.0", port))?;
        sock.set_read_timeout(Some(Duration::from_millis(80)))?;
        Ok(Self {
            sock,
            peer: Mutex::new(None),
            rx_buf: Mutex::new(Vec::new()),
            protocol_version: MavlinkVersion::V2,
        })
    }
}

impl MavConnection<MavMessage> for UdpMavConn {
    fn recv(&self) -> Result<(MavHeader, MavMessage), mavlink::error::MessageReadError> {
        let mut buf = [0u8; 2048];
        let mut rx_q = self.rx_buf.lock().unwrap();
        let start_t = Instant::now();
        loop {
            while !rx_q.is_empty() && rx_q[0] != 0xFD && rx_q[0] != 0xFE {
                rx_q.remove(0);
            }
            let pkt_len = if rx_q.len() >= 3 && rx_q[0] == 0xFD {
                let sig = if (rx_q[2] & 1) != 0 { 13 } else { 0 };
                Some(12 + rx_q[1] as usize + sig)
            } else if rx_q.len() >= 2 && rx_q[0] == 0xFE {
                Some(8 + rx_q[1] as usize)
            } else {
                None
            };
            if let Some(plen) = pkt_len {
                if rx_q.len() >= plen {
                    let pkt_bytes: Vec<u8> = rx_q.drain(..plen).collect();
                    let mut pr = PeekReader::new(Cursor::new(pkt_bytes.as_slice()));
                    if let Ok(pkt) = read_versioned_msg(&mut pr, self.protocol_version) {
                        return Ok(pkt);
                    }
                    continue;
                }
            }
            if rx_q.len() > 2048 {
                rx_q.clear();
            }
            if start_t.elapsed() > Duration::from_millis(90) {
                return Err(mavlink::error::MessageReadError::Io(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "udp recv timeout",
                )));
            }
            match self.sock.recv_from(&mut buf) {
                Ok((n, src)) => {
                    *self.peer.lock().unwrap() = Some(src);
                    rx_q.extend_from_slice(&buf[..n]);
                }
                Err(e) => return Err(mavlink::error::MessageReadError::Io(e)),
            }
        }
    }

    fn send(&self, header: &MavHeader, data: &MavMessage) -> Result<usize, mavlink::error::MessageWriteError> {
        let peer_opt = *self.peer.lock().unwrap();
        let Some(peer) = peer_opt else {
            return Ok(0);
        };
        let mut out = Vec::with_capacity(128);
        let n = write_versioned_msg(&mut out, self.protocol_version, *header, data)?;
        self.sock.send_to(&out, peer).map_err(mavlink::error::MessageWriteError::Io)?;
        Ok(n)
    }

    fn set_protocol_version(&mut self, version: MavlinkVersion) {
        self.protocol_version = version;
    }

    fn get_protocol_version(&self) -> MavlinkVersion {
        self.protocol_version
    }
}

struct TcpMavConn {
    reader: Mutex<PeekReader<TcpStream>>,
    writer: Mutex<TcpStream>,
    protocol_version: MavlinkVersion,
}

impl TcpMavConn {
    fn connect_host(host: &str, port: u16) -> io::Result<Self> {
        let addr = format!("{}:{}", host, port)
            .to_socket_addrs()?
            .next()
            .ok_or_else(|| io::Error::new(io::ErrorKind::AddrNotAvailable, "no tcp addr"))?;
        let stream = TcpStream::connect_timeout(&addr, Duration::from_secs(2))?;
        stream.set_read_timeout(Some(Duration::from_millis(80)))?;
        let w = stream.try_clone()?;
        Ok(Self {
            reader: Mutex::new(PeekReader::new(stream)),
            writer: Mutex::new(w),
            protocol_version: MavlinkVersion::V2,
        })
    }
}

impl MavConnection<MavMessage> for TcpMavConn {
    fn recv(&self) -> Result<(MavHeader, MavMessage), mavlink::error::MessageReadError> {
        let mut r = self.reader.lock().unwrap();
        let start_t = Instant::now();
        loop {
            match read_versioned_msg(r.deref_mut(), self.protocol_version) {
                ok @ Ok(..) => return ok,
                Err(mavlink::error::MessageReadError::Io(e)) => {
                    if matches!(e.kind(), io::ErrorKind::UnexpectedEof | io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut)
                        || start_t.elapsed() > Duration::from_millis(90)
                    {
                        return Err(mavlink::error::MessageReadError::Io(e));
                    }
                }
                Err(e) => {
                    if start_t.elapsed() > Duration::from_millis(90) {
                        return Err(e);
                    }
                }
            }
        }
    }

    fn send(&self, header: &MavHeader, data: &MavMessage) -> Result<usize, mavlink::error::MessageWriteError> {
        let mut w = self.writer.lock().unwrap();
        write_versioned_msg(w.deref_mut(), self.protocol_version, *header, data)
    }

    fn set_protocol_version(&mut self, version: MavlinkVersion) {
        self.protocol_version = version;
    }

    fn get_protocol_version(&self) -> MavlinkVersion {
        self.protocol_version
    }
}

struct LinuxSerialConn {
    reader: Mutex<PeekReader<File>>,
    writer: Mutex<File>,
    protocol_version: MavlinkVersion,
}

impl LinuxSerialConn {
    fn open(dev: &str, baud: u32) -> io::Result<Self> {
        let rf = File::open(dev)?;
        let wf = OpenOptions::new().write(true).open(dev)?;
        #[cfg(target_os = "linux")]
        {
            let _ = std::process::Command::new("stty")
                .args(["-F", dev, &baud.to_string(), "raw", "clocal", "-echo", "-echoe", "-echok", "min", "0", "time", "1"])
                .status();
        }
        Ok(Self {
            reader: Mutex::new(PeekReader::new(rf)),
            writer: Mutex::new(wf),
            protocol_version: MavlinkVersion::V2,
        })
    }
}

impl MavConnection<MavMessage> for LinuxSerialConn {
    fn recv(&self) -> Result<(MavHeader, MavMessage), mavlink::error::MessageReadError> {
        let mut r = self.reader.lock().unwrap();
        match read_versioned_msg(r.deref_mut(), self.protocol_version) {
            ok @ Ok(..) => ok,
            Err(mavlink::error::MessageReadError::Io(e)) => Err(mavlink::error::MessageReadError::Io(e)),
            Err(e) => Err(e),
        }
    }

    fn send(&self, header: &MavHeader, data: &MavMessage) -> Result<usize, mavlink::error::MessageWriteError> {
        let mut w = self.writer.lock().unwrap();
        write_versioned_msg(w.deref_mut(), self.protocol_version, *header, data)
    }

    fn set_protocol_version(&mut self, version: MavlinkVersion) {
        self.protocol_version = version;
    }

    fn get_protocol_version(&self) -> MavlinkVersion {
        self.protocol_version
    }
}

pub struct MavlinkWorker {
    pub state: Arc<Mutex<TelemetryState>>,
    cfg: Arc<Mutex<Config>>,
    cmd_tx: Option<Sender<WorkerCmd>>,
    handle: Option<thread::JoinHandle<()>>,
}

impl MavlinkWorker {
    pub fn new(state: Arc<Mutex<TelemetryState>>, cfg: Config) -> Self {
        Self {
            state,
            cfg: Arc::new(Mutex::new(cfg)),
            cmd_tx: None,
            handle: None,
        }
    }

    pub fn update_config(&self, new_cfg: Config) {
        if let Ok(mut g) = self.cfg.lock() {
            *g = new_cfg;
        }
    }

    pub fn start(&mut self, mode: &str) {
        self.stop();
        if let Ok(mut c) = self.cfg.lock() {
            c.conn_mode = mode.to_string();
        }
        let (tx, rx) = mpsc::channel();
        self.cmd_tx = Some(tx);
        let st = Arc::clone(&self.state);
        let cfg = Arc::clone(&self.cfg);
        let mode_s = mode.to_string();
        let h = thread::spawn(move || {
            if mode_s == "demo" {
                Self::run_demo(st, cfg, rx);
            } else {
                Self::run_live(st, cfg, rx);
            }
        });
        self.handle = Some(h);
    }

    pub fn stop(&mut self) {
        if let Some(tx) = self.cmd_tx.take() {
            let _ = tx.send(WorkerCmd::Stop);
        }
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }

    pub fn send(&self, cmd: WorkerCmd) -> bool {
        if let Some(ref tx) = self.cmd_tx {
            tx.send(cmd).is_ok()
        } else {
            false
        }
    }

    fn now_hms() -> String {
        let secs = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let h = (secs / 3600) % 24;
        let m = (secs / 60) % 60;
        let s = secs % 60;
        format!("{:02}:{:02}:{:02}", h, m, s)
    }

    fn mode_id_for(vehicle_class: char, mode_name: &str) -> Option<u32> {
        let up = mode_name.to_uppercase();
        if vehicle_class == 'C' {
            match up.as_str() {
                "STABILIZE" => Some(0),
                "ALT_HOLD" => Some(2),
                "AUTO" => Some(3),
                "GUIDED" => Some(4),
                "LOITER" => Some(5),
                "RTL" => Some(6),
                "LAND" => Some(9),
                _ => None,
            }
        } else if vehicle_class == 'R' {
            match up.as_str() {
                "MANUAL" => Some(0),
                "AUTO" => Some(10),
                "RTL" => Some(11),
                "GUIDED" => Some(15),
                _ => None,
            }
        } else {
            match up.as_str() {
                "MANUAL" => Some(0),
                "STABILIZE" => Some(2),
                "FBWA" => Some(5),
                "AUTO" => Some(10),
                "RTL" => Some(11),
                "LOITER" => Some(12),
                "GUIDED" => Some(15),
                "QSTABILIZE" => Some(17),
                "QHOVER" => Some(18),
                "QLOITER" => Some(19),
                "QLAND" => Some(20),
                "QRTL" => Some(21),
                _ => None,
            }
        }
    }

    fn mode_name_for(mav_type: u8, custom_mode: u32) -> &'static str {
        if matches!(mav_type, 2 | 3 | 4 | 13 | 14 | 15) {
            match custom_mode {
                0 => "STABILIZE",
                1 => "ACRO",
                2 => "ALT_HOLD",
                3 => "AUTO",
                4 => "GUIDED",
                5 => "LOITER",
                6 => "RTL",
                9 => "LAND",
                _ => "COPTER",
            }
        } else if matches!(mav_type, 10 | 11) {
            match custom_mode {
                0 => "MANUAL",
                4 => "HOLD",
                10 => "AUTO",
                11 => "RTL",
                15 => "GUIDED",
                _ => "ROVER",
            }
        } else {
            match custom_mode {
                0 => "MANUAL",
                2 => "STABILIZE",
                5 => "FBWA",
                6 => "FBWB",
                10 => "AUTO",
                11 => "RTL",
                12 => "LOITER",
                15 => "GUIDED",
                17 => "QSTABILIZE",
                18 => "QHOVER",
                19 => "QLOITER",
                20 => "QLAND",
                21 => "QRTL",
                _ => "PLANE",
            }
        }
    }

    fn identify_vehicle(mav_type: u8, q_enable: Option<bool>, custom_mode: u32) -> (char, &'static str) {
        match mav_type {
            2 => ('C', "QUADROTOR"),
            3 => ('C', "COAXIAL"),
            4 => ('C', "HELICOPTER"),
            13 => ('C', "HEXAROTOR"),
            14 => ('C', "OCTOROTOR"),
            15 => ('C', "TRICOPTER"),
            19..=25 => ('V', "VTOL_QUADPLANE"),
            10 => ('R', "GROUND_ROVER"),
            11 => ('R', "SURFACE_BOAT"),
            1 | 16 => {
                if q_enable == Some(true) || (17..=25).contains(&custom_mode) {
                    ('V', "QUADPLANE")
                } else {
                    ('P', "FIXED_WING")
                }
            }
            _ => ('P', "AIRCRAFT"),
        }
    }

    fn open_tlog(enabled: bool) -> Option<(BufWriter<File>, String)> {
        if !enabled {
            return None;
        }
        let dir = PathBuf::from("/home/pi/.cache/pocketgcs/logs");
        let _ = fs::create_dir_all(&dir);
        let secs = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let p = dir.join(format!("flight_{}.tlog", secs));
        OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .open(&p)
            .ok()
            .map(|f| (BufWriter::new(f), p.to_string_lossy().into_owned()))
    }

    fn record_tlog(tlog: &mut Option<BufWriter<File>>, header: &MavHeader, msg: &MavMessage) -> bool {
        if let Some(ref mut w) = tlog {
            let us = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_micros() as u64)
                .unwrap_or(0);
            let mut pkt = Vec::with_capacity(128);
            if mavlink::write_v2_msg(&mut pkt, *header, msg).is_ok() {
                if w.write_all(&us.to_be_bytes()).is_ok() && w.write_all(&pkt).is_ok() {
                    return true;
                }
            }
        }
        false
    }

    fn run_demo(st: Arc<Mutex<TelemetryState>>, cfg: Arc<Mutex<Config>>, rx: Receiver<WorkerCmd>) {
        let mut t = 0.0_f64;
        let demo_vc = cfg
            .lock()
            .map(|g| g.offline_vehicle.chars().next().unwrap_or('V'))
            .unwrap_or('V');
        let (base_lat, base_lon) = if let Ok(g) = st.lock() {
            (g.home_lat, g.home_lon)
        } else {
            (-7.7956, 110.3695)
        };
        let (d_mtype, d_vname, d_mode, mut wps) = match demo_vc {
            'C' => (
                2u8,
                "QUADROTOR",
                "LOITER",
                vec![
                    Waypoint::new(base_lat, base_lon, 15.0, 22, 6, None),
                    Waypoint::new(base_lat + 0.0005, base_lon + 0.0012, 25.0, 82, 6, None),
                    Waypoint::new(base_lat - 0.0005, base_lon + 0.0012, 25.0, 16, 6, None),
                    Waypoint::new(base_lat, base_lon, 0.0, 21, 6, None),
                ],
            ),
            'P' => (
                1u8,
                "FIXED_WING",
                "FBWA",
                vec![
                    Waypoint::new(base_lat, base_lon + 0.0008, 40.0, 22, 6, Some([15.0, 0.0, 0.0, 0.0])),
                    Waypoint::new(base_lat + 0.0008, base_lon + 0.0024, 75.0, 16, 6, None),
                    Waypoint::new(base_lat - 0.0006, base_lon + 0.0024, 75.0, 16, 6, None),
                    Waypoint::new(0.0, 0.0, 0.0, 20, 6, None),
                ],
            ),
            'R' => (
                10u8,
                "GROUND_ROVER",
                "AUTO",
                vec![
                    Waypoint::new(base_lat + 0.0003, base_lon + 0.0006, 0.0, 16, 6, None),
                    Waypoint::new(base_lat - 0.0003, base_lon + 0.0006, 0.0, 16, 6, None),
                ],
            ),
            _ => (
                22u8,
                "QUADPLANE",
                "QLOITER",
                vec![
                    Waypoint::new(base_lat, base_lon, 30.0, 84, 6, Some([0.0, 0.0, 0.0, 0.0])),
                    Waypoint::new(0.0, 0.0, 0.0, 3000, 2, Some([4.0, 0.0, 0.0, 0.0])),
                    Waypoint::new(base_lat + 0.0005, base_lon + 0.0020, 80.0, 16, 6, None),
                    Waypoint::new(base_lat - 0.0005, base_lon + 0.0020, 60.0, 16, 6, None),
                    Waypoint::new(base_lat + 0.0002, base_lon - 0.0005, 25.0, 85, 6, None),
                ],
            ),
        };
        let mut params = seed_demo_params(demo_vc);

        if let Ok(mut s) = st.lock() {
            s.connected = true;
            s.link_label = "DEMO".into();
            s.mode = d_mode.into();
            s.armed = true;
            s.mav_type = d_mtype;
            s.vehicle_class = demo_vc;
            s.vehicle_name = d_vname.into();
            s.vehicle_identified = true;
            s.has_home = true;
            s.has_gps = true;
            s.gps_fix = 3;
            s.sats = 16;
            s.hdop = 0.72;
            s.link_hz = 18.0;
            s.fc_wps = wps.clone();
            s.fc_wps_seq += 1;
            s.params = params.clone();
            s.params_total = params.len() as u16;
            s.params_seq += 1;
            s.add_message("PreArm: Waiting 3D GPS Fix", 4, Self::now_hms());
            s.add_message(&format!("Vehicle: {} ({})", crate::types::vehicle_label(demo_vc), d_vname), 6, Self::now_hms());
        }

        loop {
            while let Ok(cmd) = rx.try_recv() {
                match cmd {
                    WorkerCmd::Stop => return,
                    WorkerCmd::ReadWps => {
                        if let Ok(mut s) = st.lock() {
                            s.fc_wps = wps.clone();
                            s.fc_wps_seq += 1;
                            s.add_message(&format!("Demo Read {} WPs", wps.len()), 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::WriteWps { wps: new_w, home } => {
                        wps = new_w;
                        if let Ok(mut s) = st.lock() {
                            if let Some((hla, hlo, halt)) = home {
                                s.home_lat = hla;
                                s.home_lon = hlo;
                                s.fc_home_alt = halt;
                                s.has_home = true;
                            }
                            s.fc_wps = wps.clone();
                            s.fc_wps_seq += 1;
                            s.add_message(&format!("Mission Accepted ({} WPs)", wps.len()), 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::WriteFence { pts } => {
                        if let Ok(mut s) = st.lock() {
                            s.fence_pts = pts;
                            s.add_message("GeoFence saved (Demo)", 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::WriteRally { pts } => {
                        if let Ok(mut s) = st.lock() {
                            s.rally_pts = pts;
                            s.add_message("Rally Points saved (Demo)", 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::ReadParams => {
                        if let Ok(mut s) = st.lock() {
                            s.params = params.clone();
                            s.params_total = params.len() as u16;
                            s.params_seq += 1;
                            s.add_message(&format!("Demo Loaded {} Params", params.len()), 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::SetParam { name, value, param_type } => {
                        if let Some(pe) = params.get_mut(&name) {
                            pe.value = value;
                            pe.dirty = false;
                        } else {
                            params.insert(
                                name.clone(),
                                ParamEntry {
                                    name: name.clone(),
                                    value,
                                    param_type,
                                    index: params.len() as u16,
                                    dirty: false,
                                },
                            );
                        }
                        if let Ok(mut s) = st.lock() {
                            s.params = params.clone();
                            s.params_seq += 1;
                            s.add_message(&format!("PARAM {} = {}", name, value), 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::ArmDisarm { arm } => {
                        if let Ok(mut s) = st.lock() {
                            s.armed = arm;
                            s.add_message(if arm { "Throttle armed" } else { "Disarming motors" }, 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::SetMode { mode_name } => {
                        if let Ok(mut s) = st.lock() {
                            s.mode = mode_name.clone();
                            s.add_message(&format!("Mode -> {}", mode_name), 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::GuidedGoto { lat, lon, alt_rel } => {
                        if let Ok(mut s) = st.lock() {
                            s.mode = "GUIDED".into();
                            s.add_message(&format!("Guided -> {:.4},{:.4} {}m", lat, lon, alt_rel as i32), 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::SetCurrentWp { seq } => {
                        if let Ok(mut s) = st.lock() {
                            s.wp_seq = seq;
                            s.add_message(&format!("Current WP -> #{}", seq), 6, Self::now_hms());
                        }
                    }
                    WorkerCmd::TriggerCamera => {
                        if let Ok(mut s) = st.lock() {
                            s.add_message("Camera Trigger Sent (DO_203)", 6, Self::now_hms());
                        }
                    }
                }
            }

            let lat = base_lat + 0.0014 * (t * 0.25).sin();
            let lon = base_lon + 0.0018 * (t * 0.25).cos();
            let vlat = 0.0014 * 0.25 * (t * 0.25).cos();
            let vlon = -0.0018 * 0.25 * (t * 0.25).sin();
            let hdg = (vlon.atan2(vlat).to_degrees() + 360.0) % 360.0;

            if let Ok(mut s) = st.lock() {
                s.roll_deg = 12.0 * (t * 0.7).sin() as f32;
                s.pitch_deg = 4.5 * (t * 0.5).cos() as f32;
                s.heading = hdg as f32;
                s.alt_rel = (65.0 + 6.0 * (t * 0.3).sin()) as f32;
                s.alt_msl = s.alt_rel + 120.0;
                s.airspeed = (18.4 + 1.2 * (t * 0.8).sin()) as f32;
                s.groundspeed = (17.2 + 1.0 * (t * 0.4).cos()) as f32;
                s.climb = (0.8 * (t * 0.3).cos()) as f32;
                s.throttle = 54.0;
                s.lat = lat;
                s.lon = lon;
                s.dist_home = haversine_m(lat, lon, base_lat, base_lon) as f32;
                s.wp_seq = (((t / 6.0) as u16) % 4) + 1;
                s.dist_wp = ((85.0 + 40.0 * (t * 0.5).sin()) as f32).max(0.0);
                s.batt_v = 11.78;
                s.batt_a = 12.4;
                s.batt_pct = 78;
                s.vibe_x = 12.4 + (t.sin().abs() as f32) * 3.0;
                s.vibe_y = 14.1 + (t.cos().abs() as f32) * 2.5;
                s.vibe_z = 18.2;
                s.ekf_vel_var = 0.14;
                s.ekf_pos_var = 0.11;
                s.rc_in = [
                    1500 + (80.0 * (t * 0.7).sin()) as u16,
                    1500 + (60.0 * (t * 0.5).cos()) as u16,
                    1580,
                    1500,
                    1750,
                    1100,
                    1500,
                    1900,
                ];
                if s.trail.len() >= 240 {
                    s.trail.pop_front();
                }
                if s.trail.back().map(|&(a, b)| (a - lat).abs() > 1e-5 || (b - lon).abs() > 1e-5).unwrap_or(true) {
                    s.trail.push_back((lat, lon));
                }
            }
            thread::sleep(Duration::from_millis(80));
            t += 0.08;
        }
    }

    fn connect_mav(cfg: &Config) -> Option<(Box<dyn MavConnection<MavMessage> + Send + Sync>, String)> {
        match cfg.conn_mode.as_str() {
            "udp" => {
                let conn = UdpMavConn::bind(cfg.udp_port).ok()?;
                Some((Box::new(conn), format!("UDP:{}", cfg.udp_port)))
            }
            "tcp" => {
                let conn = TcpMavConn::connect_host(&cfg.tcp_host, cfg.tcp_port).ok()?;
                Some((Box::new(conn), "TCP".into()))
            }
            "usb" => {
                let mut cands: Vec<String> = Vec::new();
                if let Ok(rd) = std::fs::read_dir("/dev") {
                    for ent in rd.flatten() {
                        let nm = ent.file_name().to_string_lossy().into_owned();
                        if nm.starts_with("ttyUSB") || nm.starts_with("ttyACM") {
                            cands.push(format!("/dev/{}", nm));
                        }
                    }
                }
                cands.sort();
                if !cfg.serial_dev.is_empty() && !cands.contains(&cfg.serial_dev) {
                    cands.insert(0, cfg.serial_dev.clone());
                }
                let baud = cfg.bt_baud.max(57600);
                for cand in cands {
                    if std::path::Path::new(&cand).exists() {
                        if let Ok(sc) = LinuxSerialConn::open(&cand, baud) {
                            let tag = if baud >= 115200 { "USB 115k" } else { "USB 57k" };
                            return Some((Box::new(sc), tag.into()));
                        }
                    }
                }
                None
            }
            "bt" => {
                let dev = "/dev/rfcomm0";
                if std::path::Path::new(dev).exists() {
                    if let Ok(sc) = LinuxSerialConn::open(dev, cfg.bt_baud.max(57600)) {
                        return Some((Box::new(sc), "BT SPP".into()));
                    }
                }
                None
            }
            _ => None,
        }
    }

    fn send_msg(conn: &dyn MavConnection<MavMessage>, target: &mut Option<BufWriter<File>>, msg: &MavMessage) -> bool {
        let hdr = MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 0,
        };
        let _ = Self::record_tlog(target, &hdr, msg);
        conn.send(&hdr, msg).is_ok()
    }

    fn run_live(st: Arc<Mutex<TelemetryState>>, cfg: Arc<Mutex<Config>>, rx: Receiver<WorkerCmd>) {
        loop {
            if let Ok(WorkerCmd::Stop) = rx.try_recv() {
                return;
            }
            let cur_cfg = cfg.lock().map(|g| g.clone()).unwrap_or_default();
            if cur_cfg.conn_mode == "demo" {
                Self::run_demo(st, cfg, rx);
                return;
            }
            let conn_opt = Self::connect_mav(&cur_cfg);
            let (conn, lbl) = match conn_opt {
                Some(v) => v,
                None => {
                    if let Ok(mut s) = st.lock() {
                        s.connected = false;
                        s.link_label = "WAIT LINK".into();
                    }
                    thread::sleep(Duration::from_millis(800));
                    continue;
                }
            };

            let (mut tlog_writer, tlog_name) = match Self::open_tlog(cur_cfg.tlog_enabled) {
                Some((w, p)) => (Some(w), p),
                None => (None, String::new()),
            };
            if let Ok(mut s) = st.lock() {
                s.link_label = lbl.clone();
                s.tlog_path = tlog_name;
            }

            let mut target_sys = 1u8;
            let mut target_comp = 1u8;
            let mut streams_sent = false;
            let mut q_enable: Option<bool> = None;
            let mut ident_probe_at: Option<Instant> = None;
            let mut ident_logged = false;
            let mut pkt_count = 0u32;
            let mut hz_win = Instant::now();
            let mut last_hb_rx = Instant::now();

            // Active mission upload/download state machines
            let mut dl_expected: Option<usize> = None;
            let mut dl_wps: Vec<Waypoint> = Vec::new();
            let mut ul_wps: Option<Vec<Waypoint>> = None;

            loop {
                while let Ok(cmd) = rx.try_recv() {
                    match cmd {
                        WorkerCmd::Stop => return,
                        WorkerCmd::ReadWps => {
                            dl_expected = None;
                            dl_wps.clear();
                            let msg = MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
                                target_system: target_sys,
                                target_component: target_comp,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                        }
                        WorkerCmd::WriteWps { wps, home } => {
                            if let Some((hla, hlo, halt)) = home {
                                if let Ok(mut s) = st.lock() {
                                    s.home_lat = hla;
                                    s.home_lon = hlo;
                                    s.fc_home_alt = halt;
                                    s.has_home = true;
                                }
                            }
                            let count = (wps.len() + 1) as u16;
                            let mut full = Vec::with_capacity(count as usize);
                            let (hla, hlo, halt) = home.unwrap_or_else(|| {
                                let g = st.lock().unwrap();
                                (g.home_lat, g.home_lon, g.fc_home_alt)
                            });
                            full.push(Waypoint::new(hla, hlo, halt, 16, 0, None));
                            full.extend(wps);
                            ul_wps = Some(full);
                            let msg = MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                                count,
                                target_system: target_sys,
                                target_component: target_comp,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                        }
                        WorkerCmd::WriteFence { pts } => {
                            let mut pid = [0u8; 16];
                            pid[..11].copy_from_slice(b"FENCE_TOTAL");
                            let pset = MavMessage::PARAM_SET(PARAM_SET_DATA {
                                param_value: pts.len() as f32,
                                target_system: target_sys,
                                target_component: target_comp,
                                param_id: pid.into(),
                                param_type: MavParamType::MAV_PARAM_TYPE_INT8,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &pset);
                            let cnt = pts.len().min(255) as u8;
                            for (idx, &(la, lo)) in pts.iter().take(255).enumerate() {
                                let fp = MavMessage::FENCE_POINT(FENCE_POINT_DATA {
                                    lat: la as f32,
                                    lng: lo as f32,
                                    target_system: target_sys,
                                    target_component: target_comp,
                                    idx: idx as u8,
                                    count: cnt,
                                });
                                Self::send_msg(conn.as_ref(), &mut tlog_writer, &fp);
                            }
                            if let Ok(mut s) = st.lock() {
                                s.fence_pts = pts;
                            }
                        }
                        WorkerCmd::WriteRally { pts } => {
                            let mut pid = [0u8; 16];
                            pid[..11].copy_from_slice(b"RALLY_TOTAL");
                            let pset = MavMessage::PARAM_SET(PARAM_SET_DATA {
                                param_value: pts.len() as f32,
                                target_system: target_sys,
                                target_component: target_comp,
                                param_id: pid.into(),
                                param_type: MavParamType::MAV_PARAM_TYPE_INT8,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &pset);
                            let cnt = pts.len().min(255) as u8;
                            for (idx, &(la, lo, alt)) in pts.iter().take(255).enumerate() {
                                let rp = MavMessage::RALLY_POINT(RALLY_POINT_DATA {
                                    lat: (la * 1e7).round() as i32,
                                    lng: (lo * 1e7).round() as i32,
                                    alt: alt.round() as i16,
                                    break_alt: 0,
                                    land_dir: 0,
                                    target_system: target_sys,
                                    target_component: target_comp,
                                    idx: idx as u8,
                                    count: cnt,
                                    flags: RallyFlags::from_bits_truncate(0),
                                });
                                Self::send_msg(conn.as_ref(), &mut tlog_writer, &rp);
                            }
                            if let Ok(mut s) = st.lock() {
                                s.rally_pts = pts;
                            }
                        }
                        WorkerCmd::ReadParams => {
                            let msg = MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
                                target_system: target_sys,
                                target_component: target_comp,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                        }
                        WorkerCmd::SetParam { name, value, param_type } => {
                            let mut pid = [0u8; 16];
                            let b = name.as_bytes();
                            let n = b.len().min(16);
                            pid[..n].copy_from_slice(&b[..n]);
                            let ptype = MavParamType::from_u8(param_type)
                                .unwrap_or(MavParamType::MAV_PARAM_TYPE_REAL32);
                            let msg = MavMessage::PARAM_SET(PARAM_SET_DATA {
                                param_value: value,
                                target_system: target_sys,
                                target_component: target_comp,
                                param_id: pid.into(),
                                param_type: ptype,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                        }
                        WorkerCmd::ArmDisarm { arm } => {
                            let msg = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
                                param1: if arm { 1.0 } else { 0.0 },
                                param2: 0.0,
                                param3: 0.0,
                                param4: 0.0,
                                param5: 0.0,
                                param6: 0.0,
                                param7: 0.0,
                                command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                                target_system: target_sys,
                                target_component: target_comp,
                                confirmation: 0,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                        }
                        WorkerCmd::SetMode { mode_name } => {
                            let vc = st.lock().map(|s| s.vehicle_class).unwrap_or('P');
                            if let Some(cid) = Self::mode_id_for(vc, &mode_name) {
                                let msg = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
                                    param1: 1.0,
                                    param2: cid as f32,
                                    param3: 0.0,
                                    param4: 0.0,
                                    param5: 0.0,
                                    param6: 0.0,
                                    param7: 0.0,
                                    command: MavCmd::MAV_CMD_DO_SET_MODE,
                                    target_system: target_sys,
                                    target_component: target_comp,
                                    confirmation: 0,
                                });
                                Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                            }
                        }
                        WorkerCmd::GuidedGoto { lat, lon, alt_rel } => {
                            let msg = MavMessage::SET_POSITION_TARGET_GLOBAL_INT(SET_POSITION_TARGET_GLOBAL_INT_DATA {
                                time_boot_ms: 0,
                                lat_int: (lat * 1e7) as i32,
                                lon_int: (lon * 1e7) as i32,
                                alt: alt_rel,
                                vx: 0.0,
                                vy: 0.0,
                                vz: 0.0,
                                afx: 0.0,
                                afy: 0.0,
                                afz: 0.0,
                                yaw: 0.0,
                                yaw_rate: 0.0,
                                type_mask: PositionTargetTypemask::from_bits_truncate(0b0000_1111_1111_1000),
                                target_system: target_sys,
                                target_component: target_comp,
                                coordinate_frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                        }
                        WorkerCmd::SetCurrentWp { seq } => {
                            let msg = MavMessage::MISSION_SET_CURRENT(MISSION_SET_CURRENT_DATA {
                                seq,
                                target_system: target_sys,
                                target_component: target_comp,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                        }
                        WorkerCmd::TriggerCamera => {
                            let msg = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
                                param1: 0.0,
                                param2: 0.0,
                                param3: 0.0,
                                param4: 0.0,
                                param5: 1.0,
                                param6: 0.0,
                                param7: 0.0,
                                command: MavCmd::MAV_CMD_DO_DIGICAM_CONTROL,
                                target_system: target_sys,
                                target_component: target_comp,
                                confirmation: 0,
                            });
                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &msg);
                        }
                    }
                }

                match conn.recv() {
                    Ok((hdr, msg)) => {
                        let logged = Self::record_tlog(&mut tlog_writer, &hdr, &msg);
                        pkt_count += 1;
                        if hz_win.elapsed() >= Duration::from_secs(1) {
                            let hz = pkt_count as f32 / hz_win.elapsed().as_secs_f32().max(0.1);
                            pkt_count = 0;
                            hz_win = Instant::now();
                            if let Ok(mut s) = st.lock() {
                                s.link_hz = hz;
                                if logged {
                                    s.tlog_packets += 1;
                                }
                            }
                        } else if logged {
                            if let Ok(mut s) = st.lock() {
                                s.tlog_packets += 1;
                            }
                        }

                        match msg {
                            MavMessage::HEARTBEAT(hb) => {
                                if hdr.system_id != 255 {
                                    target_sys = hdr.system_id;
                                    target_comp = hdr.component_id;
                                    last_hb_rx = Instant::now();
                                    let armed = hb.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
                                    let mtype = hb.mavtype as u8;
                                    if matches!(mtype, 1 | 16) && (17..=25).contains(&hb.custom_mode) {
                                        q_enable = Some(true);
                                    }
                                    let is_plain_fw = matches!(mtype, 1 | 16);
                                    if is_plain_fw && q_enable.is_none() {
                                        if let Some(t0) = ident_probe_at {
                                            if t0.elapsed() > Duration::from_secs(2) {
                                                q_enable = Some(false);
                                            }
                                        }
                                    }
                                    let (vc, vname) = Self::identify_vehicle(mtype, q_enable, hb.custom_mode);
                                    let identified = !is_plain_fw || q_enable.is_some();
                                    let mname = Self::mode_name_for(mtype, hb.custom_mode);
                                    if let Ok(mut s) = st.lock() {
                                        s.connected = true;
                                        s.armed = armed;
                                        s.mav_type = mtype;
                                        s.vehicle_class = vc;
                                        s.vehicle_name = vname.into();
                                        s.vehicle_identified = identified;
                                        s.custom_mode = hb.custom_mode;
                                        s.mode = mname.into();
                                        if identified && !ident_logged {
                                            ident_logged = true;
                                            s.add_message(
                                                &format!("Vehicle: {} ({})", crate::types::vehicle_label(vc), vname),
                                                6,
                                                Self::now_hms(),
                                            );
                                        }
                                    }
                                    if !streams_sent {
                                        streams_sent = true;
                                        let req = MavMessage::REQUEST_DATA_STREAM(REQUEST_DATA_STREAM_DATA {
                                            req_message_rate: 4,
                                            target_system: target_sys,
                                            target_component: target_comp,
                                            req_stream_id: 0,
                                            start_stop: 1,
                                        });
                                        Self::send_msg(conn.as_ref(), &mut tlog_writer, &req);
                                        if is_plain_fw && q_enable.is_none() {
                                            ident_probe_at = Some(Instant::now());
                                            let mut qid = [0u8; 16];
                                            qid[..8].copy_from_slice(b"Q_ENABLE");
                                            let qreq = MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                                                param_index: -1,
                                                target_system: target_sys,
                                                target_component: target_comp,
                                                param_id: qid,
                                            });
                                            Self::send_msg(conn.as_ref(), &mut tlog_writer, &qreq);
                                        }
                                    }
                                }
                            }
                            MavMessage::ATTITUDE(att) => {
                                if let Ok(mut s) = st.lock() {
                                    s.roll_deg = att.roll.to_degrees();
                                    s.pitch_deg = att.pitch.to_degrees();
                                    s.yaw_deg = att.yaw.to_degrees();
                                }
                            }
                            MavMessage::VFR_HUD(hud) => {
                                if let Ok(mut s) = st.lock() {
                                    s.airspeed = hud.airspeed;
                                    s.groundspeed = hud.groundspeed;
                                    s.heading = hud.heading as f32;
                                    s.throttle = hud.throttle as f32;
                                    s.climb = hud.climb;
                                }
                            }
                            MavMessage::GLOBAL_POSITION_INT(gp) => {
                                let lat = gp.lat as f64 / 1e7;
                                let lon = gp.lon as f64 / 1e7;
                                if let Ok(mut s) = st.lock() {
                                    s.lat = lat;
                                    s.lon = lon;
                                    s.alt_msl = gp.alt as f32 / 1000.0;
                                    s.alt_rel = gp.relative_alt as f32 / 1000.0;
                                    s.has_gps = lat.abs() > 1e-4 || lon.abs() > 1e-4;
                                    if s.has_home {
                                        s.dist_home = haversine_m(lat, lon, s.home_lat, s.home_lon) as f32;
                                    }
                                    if s.trail.len() >= 240 {
                                        s.trail.pop_front();
                                    }
                                    if s.trail.back().map(|&(a, b)| (a - lat).abs() > 1e-5 || (b - lon).abs() > 1e-5).unwrap_or(true) {
                                        s.trail.push_back((lat, lon));
                                    }
                                }
                            }
                            MavMessage::GPS_RAW_INT(gr) => {
                                if let Ok(mut s) = st.lock() {
                                    s.gps_fix = gr.fix_type as u8;
                                    s.sats = gr.satellites_visible;
                                    s.hdop = if gr.eph < 65535 { gr.eph as f32 / 100.0 } else { 99.9 };
                                }
                            }
                            MavMessage::SYS_STATUS(ss) => {
                                if let Ok(mut s) = st.lock() {
                                    s.batt_v = ss.voltage_battery as f32 / 1000.0;
                                    s.batt_a = if ss.current_battery >= 0 { ss.current_battery as f32 / 100.0 } else { 0.0 };
                                    s.batt_pct = ss.battery_remaining;
                                }
                            }
                            MavMessage::NAV_CONTROLLER_OUTPUT(nc) => {
                                if let Ok(mut s) = st.lock() {
                                    s.dist_wp = nc.wp_dist as f32;
                                }
                            }
                            MavMessage::MISSION_CURRENT(mc) => {
                                if let Ok(mut s) = st.lock() {
                                    s.wp_seq = mc.seq;
                                }
                            }
                            MavMessage::HOME_POSITION(hp) => {
                                if let Ok(mut s) = st.lock() {
                                    s.home_lat = hp.latitude as f64 / 1e7;
                                    s.home_lon = hp.longitude as f64 / 1e7;
                                    s.fc_home_alt = hp.altitude as f64 / 1000.0;
                                    s.has_home = true;
                                }
                            }
                            MavMessage::VIBRATION(vb) => {
                                if let Ok(mut s) = st.lock() {
                                    s.vibe_x = vb.vibration_x;
                                    s.vibe_y = vb.vibration_y;
                                    s.vibe_z = vb.vibration_z;
                                    s.clip0 = vb.clipping_0;
                                }
                            }
                            MavMessage::EKF_STATUS_REPORT(ekf) => {
                                if let Ok(mut s) = st.lock() {
                                    s.ekf_flags = ekf.flags.bits();
                                    s.ekf_vel_var = ekf.velocity_variance;
                                    s.ekf_pos_var = ekf.pos_horiz_variance;
                                }
                            }
                            MavMessage::RC_CHANNELS(rc) => {
                                if let Ok(mut s) = st.lock() {
                                    s.rc_in = [
                                        rc.chan1_raw, rc.chan2_raw, rc.chan3_raw, rc.chan4_raw,
                                        rc.chan5_raw, rc.chan6_raw, rc.chan7_raw, rc.chan8_raw,
                                    ];
                                }
                            }
                            MavMessage::STATUSTEXT(stx) => {
                                let txt = String::from_utf8_lossy(&stx.text).trim_matches('\0').to_string();
                                if let Ok(mut s) = st.lock() {
                                    s.add_message(&txt, stx.severity as u8, Self::now_hms());
                                }
                            }
                            MavMessage::PARAM_VALUE(pv) => {
                                let pname = String::from_utf8_lossy(&pv.param_id).trim_matches('\0').to_string();
                                if pname == "Q_ENABLE" {
                                    let is_vtol = pv.param_value > 0.5;
                                    q_enable = Some(is_vtol);
                                    if let Ok(mut s) = st.lock() {
                                        let (vc, vname) = Self::identify_vehicle(s.mav_type, q_enable, s.custom_mode);
                                        s.vehicle_class = vc;
                                        s.vehicle_name = vname.into();
                                        s.vehicle_identified = true;
                                        if !ident_logged {
                                            ident_logged = true;
                                            s.add_message(
                                                &format!("Vehicle: {} ({})", crate::types::vehicle_label(vc), vname),
                                                6,
                                                Self::now_hms(),
                                            );
                                        }
                                    }
                                }
                                if let Ok(mut s) = st.lock() {
                                    s.params_total = pv.param_count;
                                    s.params.insert(
                                        pname.clone(),
                                        ParamEntry {
                                            name: pname,
                                            value: pv.param_value,
                                            param_type: pv.param_type as u8,
                                            index: pv.param_index,
                                            dirty: false,
                                        },
                                    );
                                    s.params_seq += 1;
                                }
                            }
                            MavMessage::MISSION_COUNT(mc) => {
                                dl_wps.clear();
                                dl_expected = Some(mc.count as usize);
                                if mc.count == 0 {
                                    if let Ok(mut s) = st.lock() {
                                        s.fc_wps.clear();
                                        s.fc_wps_seq += 1;
                                        s.add_message("FC Mission Kosong (0 WP)", 6, Self::now_hms());
                                    }
                                    dl_expected = None;
                                } else {
                                    let req = MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
                                        seq: 0,
                                        target_system: target_sys,
                                        target_component: target_comp,
                                    });
                                    Self::send_msg(conn.as_ref(), &mut tlog_writer, &req);
                                }
                            }
                            MavMessage::MISSION_ITEM_INT(mi) => {
                                if let Some(exp) = dl_expected {
                                    let wp = Waypoint::new(
                                        mi.x as f64 / 1e7,
                                        mi.y as f64 / 1e7,
                                        mi.z as f64,
                                        mi.command as u16,
                                        normalize_frame(mi.frame as u8),
                                        Some([mi.param1, mi.param2, mi.param3, mi.param4]),
                                    );
                                    if mi.seq == 0 {
                                        if let Ok(mut s) = st.lock() {
                                            if mi.x != 0 || mi.y != 0 {
                                                s.home_lat = wp.lat;
                                                s.home_lon = wp.lon;
                                                s.fc_home_alt = wp.alt;
                                                s.has_home = true;
                                            }
                                        }
                                    } else {
                                        dl_wps.push(wp);
                                    }
                                    let next_seq = mi.seq as usize + 1;
                                    if next_seq < exp {
                                        let req = MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
                                            seq: next_seq as u16,
                                            target_system: target_sys,
                                            target_component: target_comp,
                                        });
                                        Self::send_msg(conn.as_ref(), &mut tlog_writer, &req);
                                    } else {
                                        let ack = MavMessage::MISSION_ACK(MISSION_ACK_DATA {
                                            target_system: target_sys,
                                            target_component: target_comp,
                                            mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
                                        });
                                        Self::send_msg(conn.as_ref(), &mut tlog_writer, &ack);
                                        if let Ok(mut s) = st.lock() {
                                            let cnt = dl_wps.len();
                                            s.fc_wps = dl_wps.clone();
                                            s.fc_wps_seq += 1;
                                            s.add_message(&format!("Read {} WPs from FC OK", cnt), 6, Self::now_hms());
                                        }
                                        dl_expected = None;
                                    }
                                }
                            }
                            MavMessage::MISSION_REQUEST_INT(mr) => {
                                if let Some(ref list) = ul_wps {
                                    if let Some(w) = list.get(mr.seq as usize) {
                                        let item = MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
                                            param1: w.p1,
                                            param2: w.p2,
                                            param3: w.p3,
                                            param4: w.p4,
                                            x: (w.lat * 1e7).round() as i32,
                                            y: (w.lon * 1e7).round() as i32,
                                            z: w.alt as f32,
                                            seq: mr.seq,
                                            command: MavCmd::from_u16(w.cmd).unwrap_or(MavCmd::MAV_CMD_NAV_WAYPOINT),
                                            target_system: target_sys,
                                            target_component: target_comp,
                                            frame: MavFrame::from_u8(w.frame).unwrap_or(MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT),
                                            current: if mr.seq == 0 { 1 } else { 0 },
                                            autocontinue: 1,
                                        });
                                        Self::send_msg(conn.as_ref(), &mut tlog_writer, &item);
                                    }
                                }
                            }
                            MavMessage::MISSION_REQUEST(mr) => {
                                if let Some(ref list) = ul_wps {
                                    if let Some(w) = list.get(mr.seq as usize) {
                                        let item = MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
                                            param1: w.p1,
                                            param2: w.p2,
                                            param3: w.p3,
                                            param4: w.p4,
                                            x: (w.lat * 1e7).round() as i32,
                                            y: (w.lon * 1e7).round() as i32,
                                            z: w.alt as f32,
                                            seq: mr.seq,
                                            command: MavCmd::from_u16(w.cmd).unwrap_or(MavCmd::MAV_CMD_NAV_WAYPOINT),
                                            target_system: target_sys,
                                            target_component: target_comp,
                                            frame: MavFrame::from_u8(w.frame).unwrap_or(MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT),
                                            current: if mr.seq == 0 { 1 } else { 0 },
                                            autocontinue: 1,
                                        });
                                        Self::send_msg(conn.as_ref(), &mut tlog_writer, &item);
                                    }
                                }
                            }
                            MavMessage::COMMAND_ACK(ack) => {
                                let sev = if (ack.result as u8) == 0 { 6 } else { 4 };
                                if let Ok(mut s) = st.lock() {
                                    s.add_message(&format!("CMD {}: {:?}", ack.command as u16, ack.result), sev, Self::now_hms());
                                }
                            }
                            MavMessage::MISSION_ACK(ack) => {
                                if ul_wps.take().is_some() {
                                    if let Ok(mut s) = st.lock() {
                                        s.add_message(&format!("Mission Upload Ack: {:?}", ack.mavtype), 6, Self::now_hms());
                                    }
                                }
                            }
                            _ => {}
                        }
                    }
                    Err(_) => {
                        if last_hb_rx.elapsed() > Duration::from_secs(5) {
                            if let Ok(mut s) = st.lock() {
                                s.connected = false;
                            }
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::param_groups_for;

    #[test]
    fn test_adaptive_vehicle_identification() {
        assert_eq!(MavlinkWorker::identify_vehicle(2, None, 5), ('C', "QUADROTOR"));
        assert_eq!(MavlinkWorker::identify_vehicle(13, None, 3), ('C', "HEXAROTOR"));
        assert_eq!(MavlinkWorker::identify_vehicle(1, Some(false), 5), ('P', "FIXED_WING"));
        assert_eq!(MavlinkWorker::identify_vehicle(1, Some(true), 5), ('V', "QUADPLANE"));
        assert_eq!(MavlinkWorker::identify_vehicle(1, None, 19), ('V', "QUADPLANE"));
        assert_eq!(MavlinkWorker::identify_vehicle(22, None, 19), ('V', "VTOL_QUADPLANE"));
        assert_eq!(MavlinkWorker::identify_vehicle(10, None, 10), ('R', "GROUND_ROVER"));
        assert!(param_groups_for('C').contains(&"ATC_"));
        assert!(!param_groups_for('C').contains(&"Q_"));
        assert!(param_groups_for('P').contains(&"TECS_"));
        assert!(param_groups_for('V').contains(&"Q_"));
    }
}
