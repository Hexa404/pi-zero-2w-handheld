#!/usr/bin/env python3
"""PocketGCS - Lightweight Mission Planner-style Flight Data & Flight Plan UI.

Designed for 512x288 Raspberry Pi Zero 2 W handheld framebuffer (/dev/fb0) with
gpio-keys D-Pad + ABXY navigation, Wi-Fi (UDP/TCP) & Bluetooth SPP MAVLink.
"""

import argparse
import glob
import json
import math
import os
import queue
import re
import select
import struct
import subprocess
import sys
import threading
import time
import urllib.request

LIB_DIR = "/opt/pocketgcs/lib"
if os.path.isdir(LIB_DIR) and LIB_DIR not in sys.path:
    sys.path.insert(0, LIB_DIR)

os.environ.setdefault("SDL_VIDEODRIVER", "fbcon")
os.environ.setdefault("SDL_FBDEV", "/dev/fb0")
os.environ.setdefault("SDL_NOMOUSE", "1")

import pygame  # noqa: E402
from pymavlink import mavutil  # noqa: E402

SCREEN_W, SCREEN_H = 512, 288
CACHE_DIR = "/home/pi/.cache/pocketgcs"
TILE_DIR = os.path.join(CACHE_DIR, "tiles")
MISSIONS_DIR = os.path.join(CACHE_DIR, "missions")
DRAFT_PATH = os.path.join(MISSIONS_DIR, "autosave_draft.waypoints")
CONFIG_PATH = os.path.join(CACHE_DIR, "config.json")

# Hardware keycodes from /boot/config.txt gpio-keys
BTN_UP = 103
BTN_DOWN = 108
BTN_LEFT = 105
BTN_RIGHT = 106
BTN_A = 44       # 'z'
BTN_B = 45       # 'x'
BTN_X = 30       # 'a'
BTN_Y = 31       # 's'
BTN_L1 = 16      # 'q'
BTN_R1 = 17      # 'w'
BTN_L2 = 18      # 'e'
BTN_R2 = 19      # 'r'
BTN_SELECT = 54  # right shift
BTN_HOTKEY = 56  # left alt
BTN_MENU = 1     # esc
BTN_START = 28   # enter

ALL_BTNS = (
    BTN_UP, BTN_DOWN, BTN_LEFT, BTN_RIGHT,
    BTN_A, BTN_B, BTN_X, BTN_Y,
    BTN_L1, BTN_R1, BTN_L2, BTN_R2,
    BTN_SELECT, BTN_HOTKEY, BTN_MENU, BTN_START,
)

QUICK_FIELDS = [
    ("alt_rel", "Alt (m)", "{:.1f}", (74, 222, 128)),
    ("groundspeed", "GrndSpd", "{:.1f}", (56, 189, 248)),
    ("airspeed", "AirSpd", "{:.1f}", (125, 211, 252)),
    ("dist_home", "DistHome", "{:.0f}m", (250, 204, 21)),
    ("dist_wp", "DistWP", "{:.0f}m", (251, 146, 60)),
    ("heading", "Heading", "{:.0f}d", (226, 232, 240)),
    ("climb", "Climb", "{:+.1f}", (167, 139, 250)),
    ("batt_v", "Batt (V)", "{:.2f}", (74, 222, 128)),
    ("batt_a", "Curr (A)", "{:.1f}", (248, 113, 113)),
    ("batt_pct", "Batt %", "{:.0f}%", (250, 204, 21)),
    ("throttle", "Thr %", "{:.0f}%", (244, 114, 182)),
    ("sats", "GPS Sat", "{:d}", (74, 222, 128)),
    ("hdop", "HDOP", "{:.2f}", (56, 189, 248)),
    ("roll_deg", "Roll", "{:+.1f}", (226, 232, 240)),
    ("pitch_deg", "Pitch", "{:+.1f}", (226, 232, 240)),
    ("wp_seq", "Cur WP", "#{:d}", (251, 146, 60)),
    ("link_hz", "Link Hz", "{:.0f}", (148, 163, 184)),
]

DEFAULT_CONFIG = {
    "conn_mode": "udp",
    "udp_port": 14550,
    "tcp_host": "192.168.4.1",
    "tcp_port": 5760,
    "bt_mac": "",
    "bt_baud": 57600,
    "map_source": "sat",
    "map_zoom": 16,
    "last_lat": -7.7956,
    "last_lon": 110.3695,
    "default_alt": 50.0,
    "default_frame": 6,
    "offline_vehicle": "V",
    "quick_slots": ["alt_rel", "groundspeed", "dist_home", "batt_v", "sats", "heading"],
}

FRAME_OPTIONS = [
    (6, "REL (Relative)"),
    (5, "ABS (MSL)"),
    (11, "TERR (Terrain)"),
    (2, "MISS (Mission)"),
]

# Complete ArduPilot/Mission Planner MAV_CMD catalog:
# (cmd_id, short_name, full_name, vehicles_set, has_pos, (p1_lbl, p2_lbl, p3_lbl, p4_lbl), defaults)
# Vehicles: P=Plane, V=VTOL/QuadPlane, C=Copter, R=Rover
MAV_CMD_CATALOG = [
    # --- Navigation (Position) ---
    (16, "WAYPOINT", "NAV_WAYPOINT", {"P", "V", "C", "R"}, True, ("Hold(s)", "AcceptR", "PassR", "Yaw(deg)"), (0.0, 0.0, 0.0, 0.0)),
    (17, "LOIT_UNLIM", "NAV_LOITER_UNLIM", {"P", "V", "C"}, True, ("Empty", "Empty", "Radius", "Yaw"), (0.0, 0.0, 0.0, 0.0)),
    (18, "LOIT_TURNS", "NAV_LOITER_TURNS", {"P", "V", "C"}, True, ("Turns", "HdgReq", "Radius", "Xtrack"), (1.0, 0.0, 50.0, 0.0)),
    (19, "LOIT_TIME", "NAV_LOITER_TIME", {"P", "V", "C"}, True, ("Time(s)", "HdgReq", "Radius", "Xtrack"), (10.0, 0.0, 50.0, 0.0)),
    (31, "LOIT_TO_ALT", "NAV_LOITER_TO_ALT", {"P", "V"}, True, ("HdgReq", "Radius", "Empty", "Xtrack"), (0.0, 50.0, 0.0, 0.0)),
    (82, "SPLINE_WP", "NAV_SPLINE_WAYPOINT", {"C"}, True, ("Hold(s)", "Empty", "Empty", "Empty"), (0.0, 0.0, 0.0, 0.0)),
    (20, "RTL", "NAV_RETURN_TO_LAUNCH", {"P", "V", "C", "R"}, False, ("Empty", "Empty", "Empty", "Empty"), (0.0, 0.0, 0.0, 0.0)),
    (22, "TAKEOFF", "NAV_TAKEOFF", {"P", "V", "C"}, True, ("Pitch", "Empty", "Empty", "Yaw"), (15.0, 0.0, 0.0, 0.0)),
    (21, "LAND", "NAV_LAND", {"P", "V", "C"}, True, ("AbortAlt", "LandMode", "Empty", "Yaw"), (0.0, 0.0, 0.0, 0.0)),
    (84, "VTOL_TOFF", "NAV_VTOL_TAKEOFF", {"V"}, True, ("Empty", "TransHdg", "Empty", "Yaw"), (0.0, 0.0, 0.0, 0.0)),
    (85, "VTOL_LAND", "NAV_VTOL_LAND", {"V"}, True, ("LandOpt", "Empty", "ApprAlt", "Yaw"), (0.0, 0.0, 0.0, 0.0)),
    (30, "CHG_ALT", "NAV_CONTINUE_AND_CHANGE_ALT", {"P", "V"}, True, ("Action", "Empty", "Empty", "Empty"), (0.0, 0.0, 0.0, 0.0)),
    (83, "ALT_WAIT", "NAV_ALTITUDE_WAIT", {"P", "V"}, False, ("Alt(m)", "Descent", "Wiggle", "Empty"), (0.0, 0.0, 0.0, 0.0)),
    (92, "GUIDED_EN", "NAV_GUIDED_ENABLE", {"P", "V", "C", "R"}, False, ("Enable", "Empty", "Empty", "Empty"), (1.0, 0.0, 0.0, 0.0)),
    (93, "NAV_DELAY", "NAV_DELAY", {"P", "V", "C", "R"}, False, ("Delay(s)", "Hour", "Min", "Sec"), (5.0, -1.0, -1.0, -1.0)),
    (94, "PAYLD_PLC", "NAV_PAYLOAD_PLACE", {"C", "V"}, True, ("MaxDesc", "Empty", "Empty", "Empty"), (5.0, 0.0, 0.0, 0.0)),
    # --- Conditions ---
    (112, "COND_DELAY", "CONDITION_DELAY", {"P", "V", "C", "R"}, False, ("Time(s)", "Empty", "Empty", "Empty"), (5.0, 0.0, 0.0, 0.0)),
    (114, "COND_DIST", "CONDITION_DISTANCE", {"P", "V", "C", "R"}, False, ("Dist(m)", "Empty", "Empty", "Empty"), (20.0, 0.0, 0.0, 0.0)),
    (115, "COND_YAW", "CONDITION_YAW", {"C", "V", "R"}, False, ("Angle", "Speed", "Dir(1/-1)", "Rel(0/1)"), (0.0, 30.0, 1.0, 0.0)),
    # --- DO Commands ---
    (3000, "VTOL_TRANS", "DO_VTOL_TRANSITION", {"V"}, False, ("State(3MC/4FW)", "Empty", "Empty", "Empty"), (4.0, 0.0, 0.0, 0.0)),
    (177, "DO_JUMP", "DO_JUMP", {"P", "V", "C", "R"}, False, ("WP #", "Repeat", "Empty", "Empty"), (1.0, 1.0, 0.0, 0.0)),
    (178, "CHG_SPEED", "DO_CHANGE_SPEED", {"P", "V", "C", "R"}, False, ("0Air/1Gnd", "Spd(m/s)", "Thr(%)", "Rel"), (0.0, 15.0, -1.0, 0.0)),
    (176, "SET_MODE", "DO_SET_MODE", {"P", "V", "C", "R"}, False, ("Mode", "CustMode", "SubMode", "Empty"), (1.0, 0.0, 0.0, 0.0)),
    (179, "SET_HOME", "DO_SET_HOME", {"P", "V", "C", "R"}, True, ("UseCur", "Empty", "Empty", "Empty"), (1.0, 0.0, 0.0, 0.0)),
    (183, "SET_SERVO", "DO_SET_SERVO", {"P", "V", "C", "R"}, False, ("Channel", "PWM(us)", "Empty", "Empty"), (5.0, 1500.0, 0.0, 0.0)),
    (184, "REP_SERVO", "DO_REPEAT_SERVO", {"P", "V", "C", "R"}, False, ("Channel", "PWM(us)", "Count", "Cycle(s)"), (5.0, 1500.0, 2.0, 2.0)),
    (181, "SET_RELAY", "DO_SET_RELAY", {"P", "V", "C", "R"}, False, ("Relay #", "On(1)/Off", "Empty", "Empty"), (0.0, 1.0, 0.0, 0.0)),
    (182, "REP_RELAY", "DO_REPEAT_RELAY", {"P", "V", "C", "R"}, False, ("Relay #", "Count", "Cycle(s)", "Empty"), (0.0, 2.0, 2.0, 0.0)),
    (189, "LAND_START", "DO_LAND_START", {"P", "V"}, True, ("Empty", "Empty", "Empty", "Empty"), (0.0, 0.0, 0.0, 0.0)),
    (191, "GO_AROUND", "DO_GO_AROUND", {"P", "V"}, False, ("Empty", "Empty", "Empty", "Empty"), (0.0, 0.0, 0.0, 0.0)),
    (203, "DIGICAM", "DO_DIGICAM_CONTROL", {"P", "V", "C", "R"}, False, ("Session", "Zoom", "Step", "Shoot"), (0.0, 0.0, 0.0, 1.0)),
    (205, "MOUNT_CTRL", "DO_MOUNT_CONTROL", {"P", "V", "C", "R"}, False, ("Pitch", "Roll", "Yaw", "Mode"), (0.0, 0.0, 0.0, 2.0)),
    (206, "CAM_TRIGG", "DO_SET_CAM_TRIGG_DIST", {"P", "V", "C", "R"}, False, ("Dist(m)", "Shutter", "Trigger", "Empty"), (20.0, 0.0, 1.0, 0.0)),
    (1000, "GIMBAL_PY", "DO_GIMBAL_MANAGER_PITCHYAW", {"P", "V", "C"}, False, ("Pitch", "Yaw", "P_Rate", "Y_Rate"), (0.0, 0.0, 0.0, 0.0)),
    (207, "FENCE_EN", "DO_FENCE_ENABLE", {"P", "V", "C", "R"}, False, ("En(0/1/2)", "Empty", "Empty", "Empty"), (1.0, 0.0, 0.0, 0.0)),
    (208, "PARACHUTE", "DO_PARACHUTE", {"P", "V", "C"}, False, ("Action", "Empty", "Empty", "Empty"), (2.0, 0.0, 0.0, 0.0)),
    (210, "INVERT_FLT", "DO_INVERTED_FLIGHT", {"P", "V"}, False, ("Invert(0/1)", "Empty", "Empty", "Empty"), (0.0, 0.0, 0.0, 0.0)),
    (211, "GRIPPER", "DO_GRIPPER", {"P", "V", "C", "R"}, False, ("Grip #", "Act(0/1)", "Empty", "Empty"), (1.0, 0.0, 0.0, 0.0)),
    (218, "AUX_FUNC", "DO_AUX_FUNCTION", {"P", "V", "C", "R"}, False, ("AuxFn", "SwPos(0/1/2)", "Empty", "Empty"), (0.0, 2.0, 0.0, 0.0)),
    (223, "ENGINE_CTL", "DO_ENGINE_CONTROL", {"P", "V"}, False, ("Start(0/1)", "Cold", "Delay", "Empty"), (1.0, 0.0, 0.0, 0.0)),
    (42600, "DO_WINCH", "DO_WINCH", {"C", "V"}, False, ("Winch #", "Action", "Len(m)", "Rate"), (1.0, 1.0, 5.0, 1.0)),
]

CMD_BY_ID = {row[0]: row for row in MAV_CMD_CATALOG}


def cmd_meta(cmd_id: int):
    """Return catalog metadata tuple for cmd_id or generic fallback."""
    if cmd_id in CMD_BY_ID:
        return CMD_BY_ID[cmd_id]
    return (cmd_id, f"CMD_{cmd_id}", f"MAV_CMD_{cmd_id}", {"P", "V", "C", "R"}, True, ("Param1", "Param2", "Param3", "Param4"), (0.0, 0.0, 0.0, 0.0))


def make_waypoint(lat: float, lon: float, alt: float = 50.0, cmd: int = 16, frame: int = 6, params=None) -> dict:
    meta = cmd_meta(cmd)
    defs = params if params is not None else meta[6]
    has_pos = meta[4]
    return {
        "cmd": int(cmd),
        "frame": int(frame),
        "p1": float(defs[0]),
        "p2": float(defs[1]),
        "p3": float(defs[2]),
        "p4": float(defs[3]),
        "lat": float(lat) if has_pos else 0.0,
        "lon": float(lon) if has_pos else 0.0,
        "alt": float(alt) if has_pos else 0.0,
    }


def detect_vehicle_class(mav_type: int) -> str:
    """Map HEARTBEAT.type to vehicle class P/V/C/R."""
    if mav_type in (19, 20, 21, 22, 23, 24, 25):
        return "V"
    if mav_type == 1:
        return "P"
    if mav_type in (10, 11):
        return "R"
    if mav_type in (2, 3, 4, 13, 14, 15):
        return "C"
    return "P"


def ensure_cache_owner(path: str) -> None:
    """Keep config/cache owned by user pi even when run via sudo."""
    try:
        os.chown(path, 1000, 1000)
    except OSError:
        pass


def load_config() -> dict:
    cfg = dict(DEFAULT_CONFIG)
    try:
        with open(CONFIG_PATH, "r", encoding="utf-8") as fh:
            data = json.load(fh)
            if isinstance(data, dict):
                cfg.update(data)
    except (OSError, ValueError):
        pass
    if len(cfg.get("quick_slots", [])) != 6:
        cfg["quick_slots"] = list(DEFAULT_CONFIG["quick_slots"])
    return cfg


def save_config(cfg: dict) -> None:
    os.makedirs(CACHE_DIR, exist_ok=True)
    ensure_cache_owner(CACHE_DIR)
    with open(CONFIG_PATH, "w", encoding="utf-8") as fh:
        json.dump(cfg, fh, indent=2)
    ensure_cache_owner(CONFIG_PATH)


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def normalize_frame(frame_id: int) -> int:
    """Map standard MAV_FRAME_GLOBAL* and *_INT variants onto canonical PocketGCS frame IDs."""
    mapping = {0: 5, 3: 6, 10: 11}
    return mapping.get(int(frame_id), int(frame_id))


def compute_leg_stats(wps: list, home_lat: float, home_lon: float, home_alt: float = 0.0):
    """Compute (dist_m, az_deg, angle_deg) per WP relative to previous positional WP/Home and total_dist_m."""
    prev_lat, prev_lon, prev_alt = home_lat, home_lon, home_alt
    has_prev = abs(home_lat) > 1e-4 or abs(home_lon) > 1e-4
    legs = []
    total = 0.0
    for wp in wps:
        has_pos = cmd_meta(wp["cmd"])[4] and (abs(wp["lat"]) > 1e-4 or abs(wp["lon"]) > 1e-4)
        if has_pos and has_prev:
            d = haversine_m(prev_lat, prev_lon, wp["lat"], wp["lon"])
            az = bearing_deg(prev_lat, prev_lon, wp["lat"], wp["lon"])
            ang = math.degrees(math.atan2(wp["alt"] - prev_alt, d)) if d >= 0.5 else 0.0
            legs.append((d, az, ang))
            total += d
        elif has_pos:
            legs.append((0.0, 0.0, 0.0))
        else:
            legs.append(None)
        if has_pos:
            prev_lat, prev_lon, prev_alt = wp["lat"], wp["lon"], wp["alt"]
            has_prev = True
    return legs, total


def save_waypoints_file(path: str, wps: list, home_lat: float, home_lon: float, home_alt: float = 0.0) -> None:
    """Save waypoints in standard Mission Planner QGC WPL 110 tab-delimited format."""
    os.makedirs(MISSIONS_DIR, exist_ok=True)
    ensure_cache_owner(MISSIONS_DIR)
    frame_export = {5: 0, 6: 3, 11: 10, 2: 2}
    lines = ["QGC WPL 110"]
    lines.append(f"0\t1\t0\t16\t0\t0\t0\t0\t{home_lat:.7f}\t{home_lon:.7f}\t{home_alt:.2f}\t1")
    for idx, wp in enumerate(wps, start=1):
        frm = frame_export.get(int(wp.get("frame", 6)), int(wp.get("frame", 6)))
        lines.append(
            f"{idx}\t0\t{frm}\t{int(wp['cmd'])}\t"
            f"{float(wp.get('p1', 0.0)):.4f}\t{float(wp.get('p2', 0.0)):.4f}\t"
            f"{float(wp.get('p3', 0.0)):.4f}\t{float(wp.get('p4', 0.0)):.4f}\t"
            f"{float(wp.get('lat', 0.0)):.7f}\t{float(wp.get('lon', 0.0)):.7f}\t"
            f"{float(wp.get('alt', 0.0)):.2f}\t1"
        )
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")
    ensure_cache_owner(path)


def load_waypoints_file(path: str):
    """Load standard QGC WPL 110 file; returns (wps, home_lat, home_lon, home_alt)."""
    wps = []
    h_lat, h_lon, h_alt = None, None, 0.0
    with open(path, "r", encoding="utf-8") as fh:
        for raw in fh:
            line = raw.strip()
            if not line or line.startswith("QGC"):
                continue
            parts = line.split("\t")
            if len(parts) < 11:
                parts = line.split()
            if len(parts) < 11:
                continue
            seq = int(float(parts[0]))
            frm = normalize_frame(int(float(parts[2])))
            cmd = int(float(parts[3]))
            p1, p2, p3, p4 = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
            lat, lon, alt = float(parts[8]), float(parts[9]), float(parts[10])
            if seq == 0:
                h_lat, h_lon, h_alt = lat, lon, alt
            else:
                wps.append({
                    "cmd": cmd,
                    "frame": frm,
                    "p1": p1,
                    "p2": p2,
                    "p3": p3,
                    "p4": p4,
                    "lat": lat,
                    "lon": lon,
                    "alt": alt,
                })
    return wps, h_lat, h_lon, h_alt


def deg2num(lat: float, lon: float, zoom: int):
    lat = max(-85.0511, min(85.0511, lat))
    n = 2.0 ** zoom
    x = (lon + 180.0) / 360.0 * n
    lat_rad = math.radians(lat)
    y = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n
    return x, y


def num2deg(xtile: float, ytile: float, zoom: int):
    n = 2.0 ** zoom
    lon = xtile / n * 360.0 - 180.0
    lat_rad = math.atan(math.sinh(math.pi * (1 - 2 * ytile / n)))
    return math.degrees(lat_rad), lon


class EvdevReader:
    """Non-blocking reader for gpio-keys + optional USB keyboard devices."""

    def __init__(self) -> None:
        self.fds = []
        self.held = set()
        self.just_pressed = set()
        self._open_devices()

    def _open_devices(self) -> None:
        for cap_path in sorted(glob.glob("/sys/class/input/event*/device/capabilities/key")):
            ev_name = cap_path.split("/")[4]
            dev_path = f"/dev/input/{ev_name}"
            try:
                words = open(cap_path).read().strip().split()
                bits = 0
                for idx, w in enumerate(reversed(words)):
                    bits |= int(w, 16) << (32 * idx)
                # Open devices carrying any handheld button or keyboard arrow/action key
                if any((bits >> k) & 1 for k in ALL_BTNS):
                    fd = os.open(dev_path, os.O_RDONLY | os.O_NONBLOCK)
                    self.fds.append(fd)
            except OSError:
                pass

    def poll(self) -> None:
        self.just_pressed.clear()
        if not self.fds:
            return
        ready, _, _ = select.select(self.fds, [], [], 0)
        ev_size = struct.calcsize("iiHHi")
        for fd in ready:
            while True:
                try:
                    data = os.read(fd, ev_size * 16)
                except BlockingIOError:
                    break
                except OSError:
                    break
                if not data:
                    break
                for offset in range(0, len(data) - ev_size + 1, ev_size):
                    _, _, ev_type, code, val = struct.unpack("iiHHi", data[offset:offset + ev_size])
                    if ev_type == 1:
                        if val == 1:
                            if code not in self.held:
                                self.just_pressed.add(code)
                            self.held.add(code)
                        elif val == 0:
                            self.held.discard(code)

    def close(self) -> None:
        for fd in self.fds:
            try:
                os.close(fd)
            except OSError:
                pass


class TileCache:
    """Asynchronous OpenStreetMap / Esri Satellite raster tile loader & disk cache."""

    URLS = {
        "sat": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
        "osm": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
    }

    def __init__(self) -> None:
        self.mem = {}
        self.pending = set()
        self.q = queue.Queue(maxsize=120)
        self.lock = threading.Lock()
        for _ in range(2):
            t = threading.Thread(target=self._worker, daemon=True)
            t.start()

    def _tile_path(self, src: str, z: int, x: int, y: int) -> str:
        return os.path.join(TILE_DIR, src, str(z), str(x), f"{y}.png")

    def get_tile(self, src: str, z: int, x: int, y: int):
        n = 1 << z
        if y < 0 or y >= n:
            return None
        x = x % n
        key = (src, z, x, y)
        with self.lock:
            if key in self.mem:
                return self.mem[key]

        path = self._tile_path(src, z, x, y)
        if os.path.exists(path):
            try:
                surf = pygame.image.load(path)
                if pygame.display.get_surface() is not None:
                    surf = surf.convert()
                with self.lock:
                    if len(self.mem) > 64:
                        self.mem.pop(next(iter(self.mem)))
                    self.mem[key] = surf
                return surf
            except pygame.error:
                pass

        with self.lock:
            if key not in self.pending and not self.q.full():
                self.pending.add(key)
                self.q.put(key)
        return None

    def precache_area(self, src: str, lat: float, lon: float, zooms=(14, 15, 16, 17)) -> int:
        count = 0
        for z in zooms:
            fx, fy = deg2num(lat, lon, z)
            cx, cy = int(fx), int(fy)
            rad = 1 if z <= 15 else 2
            for dx in range(-rad, rad + 1):
                for dy in range(-rad, rad + 1):
                    tx = (cx + dx) % (1 << z)
                    ty = cy + dy
                    if 0 <= ty < (1 << z):
                        path = self._tile_path(src, z, tx, ty)
                        if not os.path.exists(path):
                            self._download(src, z, tx, ty)
                            count += 1
        return count

    def _download(self, src: str, z: int, x: int, y: int) -> None:
        url = self.URLS.get(src, self.URLS["osm"]).format(z=z, x=x, y=y)
        path = self._tile_path(src, z, x, y)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "PocketGCS/1.0"})
            with urllib.request.urlopen(req, timeout=6) as resp:
                raw = resp.read()
            tmp = path + ".tmp"
            with open(tmp, "wb") as fh:
                fh.write(raw)
            os.replace(tmp, path)
            ensure_cache_owner(path)
        except Exception:
            pass

    def _worker(self) -> None:
        while True:
            key = self.q.get()
            src, z, x, y = key
            try:
                self._download(src, z, x, y)
            finally:
                with self.lock:
                    self.pending.discard(key)
                self.q.task_done()


class TelemetryState:
    """Thread-safe container for MAVLink telemetry and mission waypoints."""

    def __init__(self, lat: float, lon: float) -> None:
        self.lock = threading.Lock()
        self.connected = False
        self.link_label = "NO LINK"
        self.last_hb = 0.0
        self.msg_times = []
        self.mode = "UNKNOWN"
        self.vehicle_class = "V"
        self.armed = False
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.heading = 0.0
        self.airspeed = 0.0
        self.groundspeed = 0.0
        self.alt_rel = 0.0
        self.climb = 0.0
        self.throttle = 0.0
        self.lat = lat
        self.lon = lon
        self.has_gps = False
        self.sats = 0
        self.hdop = 99.9
        self.fix_type = 0
        self.home_lat = lat
        self.home_lon = lon
        self.fc_home_alt = 0.0
        self.has_home = False
        self.batt_v = 0.0
        self.batt_a = 0.0
        self.batt_pct = 0.0
        self.wp_seq = 0
        self.dist_wp = 0.0
        self.dist_home = 0.0
        self.link_hz = 0.0
        self.statustext = "Menunggu koneksi MAVLink..."
        self.status_sev = 6
        self.messages = []
        self.trail = []
        self.fc_wps = []
        self.fc_wps_seq = 0

    def add_message(self, text: str, severity: int = 6) -> None:
        clean = text.strip("\x00 \r\n")
        if not clean:
            return
        ts = time.strftime("%H:%M:%S")
        self.statustext = clean
        self.status_sev = severity
        self.messages.insert(0, (ts, severity, clean))
        if len(self.messages) > 25:
            self.messages.pop()

    def get_metric(self, key: str):
        with self.lock:
            return getattr(self, key, 0.0)


class MavlinkWorker:
    """Background MAVLink receiver, transmitter, and built-in demo simulator."""

    def __init__(self, state: TelemetryState, cfg: dict) -> None:
        self.state = state
        self.cfg = cfg
        self.conn = None
        self.mode = "idle"
        self.stop_evt = threading.Event()
        self.cmd_q = queue.Queue()
        self.thread = None
        self._wp_upload_list = None
        self._wp_upload_home = None
        self._wp_download_buf = []
        self._wp_download_expected = 0
        self._wp_dl_deadline = 0.0
        self._wp_ul_deadline = 0.0

    def start(self, mode: str) -> None:
        self.stop()
        self.stop_evt.clear()
        self.mode = mode
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.stop_evt.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        if self.conn:
            try:
                self.conn.close()
            except Exception:
                pass
            self.conn = None

    def request_read_wps(self) -> bool:
        with self.state.lock:
            if not self.state.connected:
                self.state.add_message("FC belum terhubung! Buat/review misi offline OK; konek FC untuk Read.", 4)
                return False
        self.cmd_q.put(("read_wps", None))
        return True

    def request_write_wps(self, wps: list, home=None) -> bool:
        with self.state.lock:
            if not self.state.connected:
                self.state.add_message("FC belum terhubung! Misi tersimpan offline; konek FC lalu Write.", 4)
                return False
        self.cmd_q.put(("write_wps", (list(wps), home)))
        return True

    def _open_connection(self):
        if self.mode == "udp":
            port = int(self.cfg.get("udp_port", 14550))
            self.state.link_label = f"UDP :{port}"
            return mavutil.mavlink_connection(f"udpin:0.0.0.0:{port}")
        if self.mode == "tcp":
            host = self.cfg.get("tcp_host", "192.168.4.1")
            port = int(self.cfg.get("tcp_port", 5760))
            self.state.link_label = f"TCP {host}:{port}"
            return mavutil.mavlink_connection(f"tcp:{host}:{port}")
        if self.mode == "bt":
            mac = self.cfg.get("bt_mac", "").strip()
            baud = int(self.cfg.get("bt_baud", 57600))
            if mac and not os.path.exists("/dev/rfcomm0"):
                subprocess.run(["rfcomm", "bind", "0", mac, "1"], check=False)
                time.sleep(0.5)
            self.state.link_label = f"BT /dev/rfcomm0"
            return mavutil.mavlink_connection("/dev/rfcomm0", baud=baud)
        if self.mode == "usb":
            dev = "/dev/ttyUSB0" if os.path.exists("/dev/ttyUSB0") else "/dev/ttyACM0"
            self.state.link_label = dev
            return mavutil.mavlink_connection(dev, baud=57600)
        return None

    def _run_demo(self) -> None:
        with self.state.lock:
            self.state.link_label = "DEMO SIM"
            self.state.connected = True
            self.state.mode = "FBWA"
            self.state.armed = True
            self.state.has_gps = True
            self.state.has_home = True
            self.state.home_lat = -7.7956
            self.state.home_lon = 110.3695
            self.state.sats = 15
            self.state.hdop = 0.72
            self.state.fix_type = 3
            self.state.batt_v = 16.18
            self.state.batt_a = 11.4
            self.state.batt_pct = 82.0
            self.state.add_message("ArduPlane V4.5.7 (DeltaWing)", 6)
            self.state.add_message("PreArm: Waiting 3D GPS Fix", 4)
            if not self.state.fc_wps:
                self.state.fc_wps = [
                    make_waypoint(-7.7950, 110.3698, 45, cmd=84),
                    make_waypoint(0.0, 0.0, 0, cmd=3000, params=(4.0, 0.0, 0.0, 0.0)),
                    make_waypoint(-7.7942, 110.3712, 60, cmd=16),
                    make_waypoint(-7.7960, 110.3714, 50, cmd=85),
                ]
        t0 = time.time()
        while not self.stop_evt.is_set():
            dt = time.time() - t0
            ang = dt * 0.28
            lat = -7.7956 + 0.0014 * math.sin(ang)
            lon = 110.3705 + 0.0016 * math.cos(ang)
            hdg = (math.degrees(math.atan2(-0.0016 * math.sin(ang), 0.0014 * math.cos(ang))) + 360) % 360
            with self.state.lock:
                self.state.last_hb = time.time()
                self.state.connected = True
                self.state.lat = lat
                self.state.lon = lon
                self.state.heading = hdg
                self.state.roll_deg = 14.0 * math.sin(dt * 0.7)
                self.state.pitch_deg = 4.5 * math.cos(dt * 0.5)
                self.state.airspeed = 16.2 + 1.4 * math.sin(dt)
                self.state.groundspeed = 15.8 + 1.2 * math.cos(dt * 0.6)
                self.state.alt_rel = 48.0 + 4.0 * math.sin(dt * 0.4)
                self.state.climb = 1.6 * math.cos(dt * 0.4)
                self.state.throttle = 58.0
                self.state.link_hz = 20.0
                self.state.wp_seq = 1 + (int(dt / 8) % max(1, len(self.state.fc_wps)))
                self.state.dist_home = haversine_m(self.state.home_lat, self.state.home_lon, lat, lon)
                if self.state.fc_wps:
                    wp = self.state.fc_wps[min(self.state.wp_seq - 1, len(self.state.fc_wps) - 1)]
                    self.state.dist_wp = haversine_m(lat, lon, wp["lat"], wp["lon"])
                if not self.state.trail or haversine_m(self.state.trail[-1][0], self.state.trail[-1][1], lat, lon) > 8:
                    self.state.trail.append((lat, lon))
                    if len(self.state.trail) > 200:
                        self.state.trail.pop(0)
            while not self.cmd_q.empty():
                kind, payload = self.cmd_q.get_nowait()
                if kind == "write_wps" and payload is not None:
                    wps_in, home_in = payload
                    with self.state.lock:
                        self.state.fc_wps = list(wps_in)
                        if home_in:
                            self.state.home_lat, self.state.home_lon, self.state.fc_home_alt = home_in
                        self.state.fc_wps_seq += 1
                        self.state.add_message(f"DEMO: {len(wps_in)} WP tersimpan", 6)
                elif kind == "read_wps":
                    with self.state.lock:
                        self.state.fc_wps_seq += 1
                        self.state.add_message(f"DEMO: Dibaca {len(self.state.fc_wps)} WP", 6)
            time.sleep(0.05)

    def _run(self) -> None:
        if self.mode == "demo":
            self._run_demo()
            return

        while not self.stop_evt.is_set():
            try:
                self.conn = self._open_connection()
                if self.conn is None:
                    time.sleep(1.0)
                    continue
            except Exception as exc:
                with self.state.lock:
                    self.state.statustext = f"Link error: {str(exc)[:38]}"
                    self.state.connected = False
                time.sleep(2.0)
                continue

            requested_streams = False
            while not self.stop_evt.is_set():
                try:
                    msg = self.conn.recv_match(blocking=True, timeout=0.1)
                except Exception:
                    break

                now = time.time()
                if msg:
                    mtype = msg.get_type()
                    with self.state.lock:
                        self.state.msg_times.append(now)
                        self.state.msg_times = [t for t in self.state.msg_times if now - t <= 1.0]
                        self.state.link_hz = float(len(self.state.msg_times))

                    if mtype == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                        with self.state.lock:
                            self.state.last_hb = now
                            self.state.connected = True
                            self.state.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                            self.state.mode = mavutil.mode_string_v10(msg)
                            self.state.vehicle_class = detect_vehicle_class(int(msg.type))
                        if not requested_streams:
                            try:
                                self.conn.mav.request_data_stream_send(
                                    self.conn.target_system,
                                    self.conn.target_component,
                                    mavutil.mavlink.MAV_DATA_STREAM_ALL,
                                    6,
                                    1,
                                )
                                requested_streams = True
                            except Exception:
                                pass
                    elif mtype == "ATTITUDE":
                        with self.state.lock:
                            self.state.roll_deg = math.degrees(msg.roll)
                            self.state.pitch_deg = math.degrees(msg.pitch)
                    elif mtype == "VFR_HUD":
                        with self.state.lock:
                            self.state.airspeed = msg.airspeed
                            self.state.groundspeed = msg.groundspeed
                            self.state.heading = float(msg.heading)
                            self.state.throttle = float(msg.throttle)
                            self.state.climb = msg.climb
                    elif mtype == "GLOBAL_POSITION_INT":
                        lat = msg.lat / 1e7
                        lon = msg.lon / 1e7
                        if abs(lat) > 0.001 or abs(lon) > 0.001:
                            with self.state.lock:
                                self.state.lat = lat
                                self.state.lon = lon
                                self.state.alt_rel = msg.relative_alt / 1000.0
                                self.state.has_gps = True
                                if not self.state.has_home:
                                    self.state.home_lat = lat
                                    self.state.home_lon = lon
                                    self.state.has_home = True
                                self.state.dist_home = haversine_m(self.state.home_lat, self.state.home_lon, lat, lon)
                                if not self.state.trail or haversine_m(self.state.trail[-1][0], self.state.trail[-1][1], lat, lon) > 6:
                                    self.state.trail.append((lat, lon))
                                    if len(self.state.trail) > 250:
                                        self.state.trail.pop(0)
                    elif mtype == "GPS_RAW_INT":
                        with self.state.lock:
                            self.state.sats = int(msg.satellites_visible)
                            self.state.hdop = msg.eph / 100.0 if msg.eph != 65535 else 99.9
                            self.state.fix_type = int(msg.fix_type)
                    elif mtype == "SYS_STATUS":
                        with self.state.lock:
                            if msg.voltage_battery != 65535:
                                self.state.batt_v = msg.voltage_battery / 1000.0
                            if msg.current_battery != -1:
                                self.state.batt_a = msg.current_battery / 100.0
                            if msg.battery_remaining != -1:
                                self.state.batt_pct = float(msg.battery_remaining)
                    elif mtype == "MISSION_CURRENT":
                        with self.state.lock:
                            self.state.wp_seq = int(msg.seq)
                    elif mtype == "NAV_CONTROLLER_OUTPUT":
                        with self.state.lock:
                            self.state.dist_wp = float(msg.wp_dist)
                    elif mtype == "STATUSTEXT":
                        with self.state.lock:
                            txt = msg.text.decode("utf-8", errors="ignore") if isinstance(msg.text, bytes) else str(msg.text)
                            sev = int(getattr(msg, "severity", 6))
                            self.state.add_message(txt, sev)
                    elif mtype == "MISSION_COUNT":
                        self._wp_download_expected = int(msg.count)
                        self._wp_download_buf = []
                        if self._wp_download_expected == 0:
                            self._wp_dl_deadline = 0.0
                            with self.state.lock:
                                self.state.fc_wps = []
                                self.state.fc_wps_seq += 1
                                self.state.add_message("FC: Tidak ada waypoint (0 item)", 6)
                        else:
                            self._wp_dl_deadline = time.time() + 6.0
                            self.conn.mav.mission_request_int_send(self.conn.target_system, self.conn.target_component, 0)
                    elif mtype in ("MISSION_ITEM_INT", "MISSION_ITEM"):
                        scale = 1e7 if mtype == "MISSION_ITEM_INT" else 1.0
                        lat_v = msg.x / scale
                        lon_v = msg.y / scale
                        frm_v = normalize_frame(int(getattr(msg, "frame", 6)))
                        if int(msg.seq) == 0:
                            if abs(lat_v) > 1e-4 or abs(lon_v) > 1e-4:
                                with self.state.lock:
                                    self.state.home_lat = lat_v
                                    self.state.home_lon = lon_v
                                    self.state.fc_home_alt = float(msg.z)
                                    self.state.has_home = True
                        else:
                            self._wp_download_buf.append({
                                "cmd": int(msg.command),
                                "frame": frm_v,
                                "p1": float(getattr(msg, "param1", 0.0)),
                                "p2": float(getattr(msg, "param2", 0.0)),
                                "p3": float(getattr(msg, "param3", 0.0)),
                                "p4": float(getattr(msg, "param4", 0.0)),
                                "lat": lat_v,
                                "lon": lon_v,
                                "alt": float(msg.z),
                            })
                        nxt = int(msg.seq) + 1
                        if nxt < self._wp_download_expected:
                            self._wp_dl_deadline = time.time() + 5.0
                            self.conn.mav.mission_request_int_send(self.conn.target_system, self.conn.target_component, nxt)
                        else:
                            self._wp_dl_deadline = 0.0
                            self.conn.mav.mission_ack_send(self.conn.target_system, self.conn.target_component, 0)
                            with self.state.lock:
                                self.state.fc_wps = list(self._wp_download_buf)
                                self.state.fc_wps_seq += 1
                                self.state.add_message(f"Dibaca {len(self._wp_download_buf)} WP dari FC", 6)
                    elif mtype in ("MISSION_REQUEST", "MISSION_REQUEST_INT") and self._wp_upload_list is not None:
                        seq = int(msg.seq)
                        self._wp_ul_deadline = time.time() + 5.0
                        if seq == 0:
                            if self._wp_upload_home:
                                hlat, hlon, halt = self._wp_upload_home
                            else:
                                hlat, hlon, halt = self.state.home_lat, self.state.home_lon, self.state.fc_home_alt
                            wp = make_waypoint(hlat, hlon, halt, cmd=16, frame=5)
                            wp["p1"] = wp["p2"] = wp["p3"] = wp["p4"] = 0.0
                        else:
                            wp = self._wp_upload_list[seq - 1]
                        self.conn.mav.mission_item_int_send(
                            self.conn.target_system,
                            self.conn.target_component,
                            seq,
                            int(wp.get("frame", 6)),
                            int(wp["cmd"]),
                            0,
                            1,
                            float(wp.get("p1", 0.0)),
                            float(wp.get("p2", 0.0)),
                            float(wp.get("p3", 0.0)),
                            float(wp.get("p4", 0.0)),
                            int(round(wp.get("lat", 0.0) * 1e7)),
                            int(round(wp.get("lon", 0.0) * 1e7)),
                            float(wp.get("alt", 0.0)),
                        )
                    elif mtype == "MISSION_ACK" and self._wp_upload_list is not None:
                        ack_t = int(getattr(msg, "type", 0))
                        cnt_u = len(self._wp_upload_list)
                        self._wp_upload_list = None
                        self._wp_upload_home = None
                        self._wp_ul_deadline = 0.0
                        with self.state.lock:
                            if ack_t == 0:
                                self.state.add_message(f"Upload Misi OK ({cnt_u} WP diterima FC)", 6)
                            else:
                                self.state.add_message(f"Upload Misi ditolak FC (ACK={ack_t})", 3)

                if self._wp_dl_deadline and now > self._wp_dl_deadline:
                    self._wp_dl_deadline = 0.0
                    self._wp_download_expected = 0
                    with self.state.lock:
                        self.state.add_message("Timeout saat membaca WP dari FC", 4)
                if self._wp_ul_deadline and now > self._wp_ul_deadline:
                    self._wp_ul_deadline = 0.0
                    self._wp_upload_list = None
                    self._wp_upload_home = None
                    with self.state.lock:
                        self.state.add_message("Timeout saat upload WP ke FC", 4)

                with self.state.lock:
                    if self.state.connected and now - self.state.last_hb > 4.0:
                        self.state.connected = False

                while not self.cmd_q.empty() and self.conn:
                    kind, payload = self.cmd_q.get_nowait()
                    if kind == "read_wps":
                        self._wp_dl_deadline = time.time() + 6.0
                        self.conn.mav.mission_request_list_send(self.conn.target_system, self.conn.target_component)
                        with self.state.lock:
                            self.state.add_message("Meminta daftar WP dari FC...", 6)
                    elif kind == "write_wps" and payload is not None:
                        wps_in, home_in = payload
                        self._wp_upload_list = list(wps_in)
                        self._wp_upload_home = home_in
                        self._wp_ul_deadline = time.time() + 6.0
                        self.conn.mav.mission_count_send(self.conn.target_system, self.conn.target_component, len(wps_in) + 1)
                        with self.state.lock:
                            self.state.add_message(f"Mengunggah {len(wps_in)} WP ke FC...", 6)


def draw_hud(surface: pygame.Surface, rect: pygame.Rect, st: TelemetryState, fonts: dict) -> None:
    """Draw ArduPilot-style Artificial Horizon HUD inside rect."""
    sub = surface.subsurface(rect)
    w, h = rect.w, rect.h
    cx, cy = w // 2, h // 2
    roll = math.radians(-st.roll_deg)
    pitch_px = st.pitch_deg * 3.0
    nx, ny = math.cos(roll), math.sin(roll)
    px, py = -math.sin(roll), math.cos(roll)
    cy_p = cy + pitch_px
    far = 600

    sky_poly = [
        (cx - nx * far, cy_p - ny * far),
        (cx + nx * far, cy_p + ny * far),
        (cx + nx * far - px * far, cy_p + ny * far - py * far),
        (cx - nx * far - px * far, cy_p - ny * far - py * far),
    ]
    gnd_poly = [
        (cx - nx * far, cy_p - ny * far),
        (cx + nx * far, cy_p + ny * far),
        (cx + nx * far + px * far, cy_p + ny * far + py * far),
        (cx - nx * far + px * far, cy_p - ny * far + py * far),
    ]
    pygame.draw.polygon(sub, (29, 98, 168), sky_poly)
    pygame.draw.polygon(sub, (108, 69, 34), gnd_poly)
    pygame.draw.line(sub, (255, 255, 255), (cx - nx * far, cy_p - ny * far), (cx + nx * far, cy_p + ny * far), 2)

    for deg in (-20, -10, 10, 20):
        off = -deg * 3.0
        lx, ly = cx + px * off, cy_p + py * off
        half = 24 if abs(deg) == 10 else 34
        pygame.draw.line(sub, (235, 245, 255), (lx - nx * half, ly - ny * half), (lx + nx * half, ly + ny * half), 1)

    # Aircraft crosshair
    pygame.draw.line(sub, (250, 204, 21), (cx - 26, cy), (cx - 8, cy), 2)
    pygame.draw.line(sub, (250, 204, 21), (cx + 8, cy), (cx + 26, cy), 2)
    pygame.draw.lines(sub, (250, 204, 21), False, [(cx - 8, cy), (cx, cy + 7), (cx + 8, cy)], 2)

    # Heading pill
    pygame.draw.rect(sub, (15, 23, 42), (cx - 42, 6, 84, 18))
    pygame.draw.rect(sub, (203, 213, 225), (cx - 42, 6, 84, 18), 1)
    htxt = fonts["sm"].render(f"HDG {st.heading:03.0f}", True, (250, 204, 21))
    sub.blit(htxt, (cx - htxt.get_width() // 2, 8))

    # Speed & Alt boxes
    pygame.draw.rect(sub, (15, 23, 42), (4, cy - 28, 56, 56))
    pygame.draw.rect(sub, (148, 163, 184), (4, cy - 28, 56, 56), 1)
    sub.blit(fonts["xs"].render("ASPD", True, (148, 163, 184)), (8, cy - 24))
    sub.blit(fonts["md"].render(f"{st.airspeed:.1f}", True, (255, 255, 255)), (8, cy - 9))
    sub.blit(fonts["xs"].render(f"G {st.groundspeed:.0f}", True, (56, 189, 248)), (8, cy + 11))

    pygame.draw.rect(sub, (15, 23, 42), (w - 60, cy - 28, 56, 56))
    pygame.draw.rect(sub, (148, 163, 184), (w - 60, cy - 28, 56, 56), 1)
    sub.blit(fonts["xs"].render("ALT m", True, (148, 163, 184)), (w - 56, cy - 24))
    sub.blit(fonts["md"].render(f"{st.alt_rel:.1f}", True, (74, 222, 128)), (w - 56, cy - 9))
    sub.blit(fonts["xs"].render(f"{st.climb:+.1f}/s", True, (203, 213, 225)), (w - 56, cy + 11))

    # STATUSTEXT strip at bottom of HUD (colored by MAVLink severity)
    if st.status_sev <= 3:
        bg_c, fg_c = (127, 29, 29), (254, 226, 226)
    elif st.status_sev == 4:
        bg_c, fg_c = (113, 63, 18), (254, 240, 138)
    else:
        bg_c, fg_c = (18, 22, 32), (203, 213, 225)
    pygame.draw.rect(sub, bg_c, (0, h - 20, w, 20))
    sub.blit(fonts["xs"].render(st.statustext[:34], True, fg_c), (5, h - 17))
    pygame.draw.rect(sub, (71, 85, 105), (0, 0, w, h), 1)


def draw_messages_panel(surface: pygame.Surface, rect: pygame.Rect, st: TelemetryState, fonts: dict) -> None:
    """Render scrolling MAVLink STATUSTEXT history like Mission Planner's Messages tab."""
    sub = surface.subsurface(rect)
    sub.fill((14, 18, 26))
    pygame.draw.rect(sub, (24, 32, 46), (0, 0, rect.w, 22))
    sub.blit(fonts["sm"].render("MESSAGES (WARNING / ERROR)", True, (250, 204, 21)), (6, 4))

    with st.lock:
        msgs = list(st.messages)

    y = 26
    if not msgs:
        sub.blit(fonts["xs"].render("(Belum ada pesan STATUSTEXT)", True, (148, 163, 184)), (8, y))
    else:
        for ts, sev, text in msgs:
            if y > rect.h - 16:
                break
            col = (248, 113, 113) if sev <= 3 else (250, 204, 21) if sev == 4 else (203, 213, 225)
            # Wrap long messages cleanly inside 256px width (~35 chars)
            line1 = f"{ts} {text}"
            while line1 and y <= rect.h - 14:
                sub.blit(fonts["xs"].render(line1[:36], True, col), (6, y))
                line1 = line1[36:]
                y += 14
            y += 2
    pygame.draw.rect(sub, (71, 85, 105), (0, 0, rect.w, rect.h), 1)


def latlon_to_screen(lat: float, lon: float, center_lat: float, center_lon: float, zoom: int, rect: pygame.Rect):
    cx, cy = deg2num(center_lat, center_lon, zoom)
    px, py = deg2num(lat, lon, zoom)
    sx = rect.w / 2.0 + (px - cx) * 256.0
    sy = rect.h / 2.0 + (py - cy) * 256.0
    return int(sx), int(sy)


def draw_map(
    surface: pygame.Surface,
    rect: pygame.Rect,
    tiles: TileCache,
    map_src: str,
    center_lat: float,
    center_lon: float,
    zoom: int,
    st: TelemetryState,
    wps: list,
    sel_wp: int,
    crosshair: bool,
    fonts: dict,
    planned_home=None,
    poly_pts=None,
    poly_sel: int = -1,
) -> None:
    """Draw tiled map with trail, Home, numbered waypoints, and aircraft icon."""
    sub = surface.subsurface(rect)
    sub.fill((20, 34, 28))

    fx, fy = deg2num(center_lat, center_lon, zoom)
    tx0, ty0 = int(math.floor(fx)), int(math.floor(fy))
    off_x = int(rect.w / 2.0 - (fx - tx0) * 256.0)
    off_y = int(rect.h / 2.0 - (fy - ty0) * 256.0)

    tiles_x = range(-1, int(math.ceil(rect.w / 256.0)) + 2)
    tiles_y = range(-1, int(math.ceil(rect.h / 256.0)) + 2)
    for dx in tiles_x:
        for dy in tiles_y:
            px, py = off_x + dx * 256, off_y + dy * 256
            if px + 256 < 0 or px > rect.w or py + 256 < 0 or py > rect.h:
                continue
            tile_surf = tiles.get_tile(map_src, zoom, tx0 + dx, ty0 + dy)
            if tile_surf:
                sub.blit(tile_surf, (px, py))
            else:
                pygame.draw.rect(sub, (32, 54, 44), (px, py, 256, 256), 1)

    # Breadcrumb flight trail
    if len(st.trail) >= 2:
        pts = [latlon_to_screen(la, lo, center_lat, center_lon, zoom, rect) for la, lo in st.trail]
        pygame.draw.lines(sub, (74, 222, 128), False, pts, 2)

    # Home marker (FC Home or Planned Home offline)
    h_coords = None
    if planned_home is not None and (abs(planned_home[0]) > 1e-4 or abs(planned_home[1]) > 1e-4):
        h_coords = planned_home
    elif st.has_home:
        h_coords = (st.home_lat, st.home_lon)

    hx_hy = None
    if h_coords is not None:
        hx, hy = latlon_to_screen(h_coords[0], h_coords[1], center_lat, center_lon, zoom, rect)
        hx_hy = (hx, hy)

    # Survey polygon overlay (drawn under waypoints for clear layering)
    if poly_pts:
        p_screen = [
            latlon_to_screen(plat, plon, center_lat, center_lon, zoom, rect)
            for plat, plon in poly_pts
        ]
        if len(p_screen) >= 2:
            pygame.draw.lines(sub, (34, 211, 238), len(p_screen) >= 3, p_screen, 2)
        for idx, (px, py) in enumerate(p_screen):
            is_psel = idx == poly_sel
            p_fill = (24, 52, 118) if is_psel else (14, 116, 144)
            p_bdr = (250, 204, 21) if is_psel else (34, 211, 238)
            pygame.draw.circle(sub, p_fill, (px, py), 6)
            pygame.draw.circle(sub, p_bdr, (px, py), 6, 1)
            lbl = fonts["xs"].render(str(idx + 1), True, (254, 240, 138) if is_psel else (255, 255, 255))
            sub.blit(lbl, (px - lbl.get_width() // 2, py - lbl.get_height() // 2))

    # Waypoints polyline + markers (skip non-positional DO/COND commands or (0, 0) coords)
    if wps:
        pos_pts = []
        for idx, wp in enumerate(wps):
            has_pos = cmd_meta(wp["cmd"])[4]
            if has_pos and (abs(wp["lat"]) > 1e-4 or abs(wp["lon"]) > 1e-4):
                wx, wy = latlon_to_screen(wp["lat"], wp["lon"], center_lat, center_lon, zoom, rect)
                pos_pts.append((idx, wx, wy))
        if hx_hy is not None and pos_pts:
            pygame.draw.line(sub, (56, 189, 248), hx_hy, (pos_pts[0][1], pos_pts[0][2]), 1)
        if len(pos_pts) >= 2:
            pygame.draw.lines(sub, (250, 204, 21), False, [(wx, wy) for _, wx, wy in pos_pts], 2)
        for idx, wx, wy in pos_pts:
            is_sel = idx == sel_wp
            col = (239, 68, 68) if is_sel else (249, 115, 22)
            pygame.draw.circle(sub, col, (wx, wy), 8 if is_sel else 7)
            pygame.draw.circle(sub, (255, 255, 255), (wx, wy), 8 if is_sel else 7, 1)
            lbl = fonts["xs"].render(str(idx + 1), True, (255, 255, 255))
            sub.blit(lbl, (wx - lbl.get_width() // 2, wy - 6))

    if hx_hy is not None:
        hx, hy = hx_hy
        pygame.draw.circle(sub, (37, 99, 235), (hx, hy), 7)
        pygame.draw.circle(sub, (255, 255, 255), (hx, hy), 7, 1)
        sub.blit(fonts["xs"].render("H", True, (255, 255, 255)), (hx - 3, hy - 6))

    # Aircraft heading triangle (only when live link or GPS fix is active)
    if st.connected or st.has_gps:
        ax, ay = latlon_to_screen(st.lat, st.lon, center_lat, center_lon, zoom, rect)
        rad = math.radians(st.heading)
        poly = [
            (ax + math.sin(rad) * 10, ay - math.cos(rad) * 10),
            (ax + math.sin(rad + 2.4) * 8, ay - math.cos(rad + 2.4) * 8),
            (ax + math.sin(rad) * -3, ay - math.cos(rad) * -3),
            (ax + math.sin(rad - 2.4) * 8, ay - math.cos(rad - 2.4) * 8),
        ]
        pygame.draw.polygon(sub, (239, 68, 68), poly)
        pygame.draw.polygon(sub, (255, 255, 255), poly, 1)

    if crosshair:
        cx, cy = rect.w // 2, rect.h // 2
        pygame.draw.line(sub, (255, 255, 255), (cx - 10, cy), (cx + 10, cy), 1)
        pygame.draw.line(sub, (255, 255, 255), (cx, cy - 10), (cx, cy + 10), 1)
        pygame.draw.circle(sub, (250, 204, 21), (cx, cy), 4, 1)

    # Zoom badge
    ztxt = fonts["xs"].render(f"Z{zoom} {map_src.upper()}", True, (226, 232, 240))
    pygame.draw.rect(sub, (15, 23, 42), (4, 4, ztxt.get_width() + 8, 16))
    sub.blit(ztxt, (8, 5))
    pygame.draw.rect(sub, (71, 85, 105), (0, 0, rect.w, rect.h), 1)


def draw_quick_grid(
    surface: pygame.Surface,
    rect: pygame.Rect,
    st: TelemetryState,
    slots: list,
    edit_mode: bool,
    edit_idx: int,
    fonts: dict,
) -> None:
    """Render 6 customizable Mission Planner-style Quick telemetry cards."""
    sub = surface.subsurface(rect)
    sub.fill((14, 18, 26))
    field_map = {k: (lbl, fmt, col) for k, lbl, fmt, col in QUICK_FIELDS}

    cw = rect.w // 2
    ch = rect.h // 3
    for i in range(6):
        key = slots[i]
        lbl, fmt, col = field_map.get(key, (key, "{:.1f}", (226, 232, 240)))
        val = st.get_metric(key)
        try:
            vstr = fmt.format(val)
        except Exception:
            vstr = str(val)

        x = (i % 2) * cw + 3
        y = (i // 2) * ch + 3
        box_w, box_h = cw - 6, ch - 6
        is_edit = edit_mode and i == edit_idx
        bg = (30, 41, 59) if not is_edit else (49, 46, 129)
        border = (250, 204, 21) if is_edit else (51, 65, 85)
        pygame.draw.rect(sub, bg, (x, y, box_w, box_h))
        pygame.draw.rect(sub, border, (x, y, box_w, box_h), 2 if is_edit else 1)

        l_surf = fonts["xs"].render(lbl + (" <EDIT>" if is_edit else ""), True, (148, 163, 184))
        v_surf = fonts["xl"].render(vstr, True, col)
        sub.blit(l_surf, (x + 6, y + 5))
        sub.blit(v_surf, (x + 6, y + 26))


def scan_bt_devices() -> list:
    """Return paired Bluetooth devices [(mac, name), ...]."""
    out = subprocess.run(["bluetoothctl", "paired-devices"], capture_output=True, text=True, check=False)
    devs = []
    for line in out.stdout.splitlines():
        m = re.match(r"Device\s+([0-9A-Fa-f:]{17})\s+(.*)", line.strip())
        if m:
            devs.append((m.group(1), m.group(2).strip()))
    return devs


def build_fonts() -> dict:
    return {
        "xs": pygame.font.SysFont("dejavusansmono", 11, bold=False),
        "sm": pygame.font.SysFont("dejavusansmono", 12, bold=True),
        "md": pygame.font.SysFont("dejavusansmono", 14, bold=True),
        "xl": pygame.font.SysFont("dejavusansmono", 22, bold=True),
    }


def draw_topbar(screen: pygame.Surface, st: TelemetryState, tab: str, fd_view: str, fonts: dict) -> None:
    pygame.draw.rect(screen, (24, 32, 46), (0, 0, SCREEN_W, 24))
    pygame.draw.line(screen, (56, 189, 248), (0, 23), (SCREEN_W, 23), 1)

    mcol = (21, 128, 61) if st.armed else (24, 52, 118)
    pygame.draw.rect(screen, mcol, (4, 3, 76, 18))
    pygame.draw.rect(screen, (148, 163, 184), (4, 3, 76, 18), 1)
    screen.blit(fonts["sm"].render(st.mode[:9], True, (255, 255, 255)), (8, 5))

    acol = (239, 68, 68) if st.armed else (250, 204, 21)
    screen.blit(fonts["sm"].render("ARM" if st.armed else "DIS", True, acol), (86, 5))
    screen.blit(fonts["sm"].render(f"{st.batt_v:.1f}V", True, (226, 232, 240)), (122, 5))
    screen.blit(fonts["sm"].render(f"GPS:{st.sats}", True, (74, 222, 128) if st.sats >= 6 else (248, 113, 113)), (176, 5))

    tab_str = f"[{tab}]" + (f" {fd_view}" if tab == "DATA" else "")
    screen.blit(fonts["xs"].render(tab_str, True, (250, 204, 21)), (242, 6))

    lcol = (74, 222, 128) if st.connected else (248, 113, 113)
    ltxt = fonts["xs"].render(st.link_label[:16], True, lcol)
    screen.blit(ltxt, (SCREEN_W - ltxt.get_width() - 6, 6))


def draw_footer(screen: pygame.Surface, hint: str, fonts: dict) -> None:
    pygame.draw.rect(screen, (15, 23, 42), (0, SCREEN_H - 18, SCREEN_W, 18))
    pygame.draw.line(screen, (51, 65, 85), (0, SCREEN_H - 18), (SCREEN_W, SCREEN_H - 18), 1)
    screen.blit(fonts["xs"].render(hint[:68], True, (148, 163, 184)), (6, SCREEN_H - 15))


def draw_menu_overlay(screen: pygame.Surface, title: str, items: list, sel: int, fonts: dict) -> None:
    vis_rows = min(8, max(1, len(items)))
    bw, bh = 388, 44 + vis_rows * 22
    bx, by = (SCREEN_W - bw) // 2, (SCREEN_H - bh) // 2
    pygame.draw.rect(screen, (15, 23, 42), (bx, by, bw, bh))
    pygame.draw.rect(screen, (56, 189, 248), (bx, by, bw, bh), 2)
    pygame.draw.rect(screen, (30, 58, 138), (bx + 2, by + 2, bw - 4, 24))
    idx_txt = f" [{sel + 1}/{len(items)}]" if len(items) > vis_rows else ""
    screen.blit(fonts["md"].render((title[:28] + idx_txt)[:38], True, (255, 255, 255)), (bx + 10, by + 6))

    start = max(0, min(sel - vis_rows // 2, max(0, len(items) - vis_rows)))
    for k, label in enumerate(items[start:start + vis_rows]):
        idx = start + k
        y = by + 32 + k * 22
        is_sel = idx == sel
        if is_sel:
            pygame.draw.rect(screen, (24, 52, 118), (bx + 8, y - 2, bw - 16, 20))
            pygame.draw.rect(screen, (250, 204, 21), (bx + 8, y - 2, bw - 16, 20), 1)
        screen.blit(fonts["sm"].render(("> " if is_sel else "  ") + label[:40], True, (254, 240, 138) if is_sel else (255, 255, 255)), (bx + 12, y))


VEHICLE_LABELS = {"P": "PLANE", "V": "VTOL", "C": "COPTER", "R": "ROVER"}
PICKER_FILTERS = ["AUTO", "ALL", "VTOL", "PLANE", "COPTER", "ROVER", "CUSTOM"]
ED_STEPS = [("0.1", 0.1, 1e-5), ("1", 1.0, 1e-4), ("10", 10.0, 5e-4), ("50", 50.0, 2e-3)]


def get_filtered_commands(filter_mode: str, vehicle_class: str) -> list:
    """Return MAV_CMD_CATALOG entries filtered by Mission Planner vehicle mode."""
    if filter_mode == "CUSTOM":
        return []
    if filter_mode == "ALL":
        return list(MAV_CMD_CATALOG)
    key = vehicle_class if filter_mode == "AUTO" else filter_mode[0]
    return [row for row in MAV_CMD_CATALOG if key in row[3]]


def draw_wp_editor(
    screen: pygame.Surface,
    wp: dict,
    wp_idx: int,
    row_idx: int,
    step_idx: int,
    vehicle_class: str,
    fonts: dict,
) -> None:
    """Render full Mission Planner-style WP parameter editor (Command, Frame, P1-P4, Alt, Lat, Lon)."""
    bw, bh = 476, 238
    bx, by = (SCREEN_W - bw) // 2, 25
    pygame.draw.rect(screen, (15, 23, 42), (bx, by, bw, bh))
    pygame.draw.rect(screen, (56, 189, 248), (bx, by, bw, bh), 2)
    pygame.draw.rect(screen, (30, 58, 138), (bx + 2, by + 2, bw - 4, 22))

    meta = cmd_meta(wp["cmd"])
    has_pos = meta[4]
    p_labels = meta[5]
    frame_id = wp.get("frame", 6)
    frame_lbl = next((lbl for fid, lbl in FRAME_OPTIONS if fid == frame_id), f"FRAME_{frame_id}")
    step_lbl = ED_STEPS[step_idx][0]
    v_lbl = VEHICLE_LABELS.get(vehicle_class, "PLANE")
    title = f"WP #{wp_idx + 1} EDITOR | Step:{step_lbl} | {v_lbl}"
    screen.blit(fonts["md"].render(title[:48], True, (255, 255, 255)), (bx + 10, by + 4))

    rows = [
        ("Command", f"{meta[2]} ({wp['cmd']}) [A:Cmd]", True),
        ("Frame", f"< {frame_lbl} >", True),
        (f"P1 {p_labels[0]}", f"{wp['p1']:.2f}", p_labels[0] != "Empty"),
        (f"P2 {p_labels[1]}", f"{wp['p2']:.2f}", p_labels[1] != "Empty"),
        (f"P3 {p_labels[2]}", f"{wp['p3']:.2f}", p_labels[2] != "Empty"),
        (f"P4 {p_labels[3]}", f"{wp['p4']:.2f}", p_labels[3] != "Empty"),
        ("Alt (m)", f"{wp['alt']:.1f}" + ("" if has_pos else " (DO)"), has_pos),
        ("Lat (deg)", f"{wp['lat']:.6f}" if has_pos else "-- (Non-Pos)", has_pos),
        ("Lon (deg)", f"{wp['lon']:.6f}" if has_pos else "-- (Non-Pos)", has_pos),
    ]

    for i, (lbl, val, active) in enumerate(rows):
        y = by + 29 + i * 19
        is_sel = i == row_idx
        if is_sel:
            pygame.draw.rect(screen, (24, 52, 118), (bx + 8, y - 1, bw - 16, 18))
            pygame.draw.rect(screen, (250, 204, 21), (bx + 8, y - 1, bw - 16, 18), 1)
        lbl_col = (255, 255, 255) if (is_sel or active) else (100, 116, 139)
        val_col = (254, 240, 138) if is_sel else ((186, 230, 253) if active else (100, 116, 139))
        screen.blit(fonts["sm"].render(f"{lbl[:18]:<18}", True, lbl_col), (bx + 12, y))
        screen.blit(fonts["sm"].render(val[:34], True, val_col), (bx + 164, y))

    pygame.draw.line(screen, (51, 65, 85), (bx + 8, by + 210), (bx + bw - 8, by + 210), 1)
    hint = "U/D:Baris  L/R:Ubah  A:Cmd/Ketik  L1/R1:Step  X:Nol  B:Tutup"
    screen.blit(fonts["xs"].render(hint, True, (148, 163, 184)), (bx + 12, by + 216))


def draw_cmd_picker(
    screen: pygame.Surface,
    cmds: list,
    sel_idx: int,
    filter_mode: str,
    vehicle_class: str,
    custom_id: int,
    fonts: dict,
) -> None:
    """Render adaptive Mission Planner command catalog picker with vehicle filters & custom ID."""
    bw, bh = 476, 238
    bx, by = (SCREEN_W - bw) // 2, 25
    pygame.draw.rect(screen, (15, 23, 42), (bx, by, bw, bh))
    pygame.draw.rect(screen, (250, 204, 21), (bx, by, bw, bh), 2)
    pygame.draw.rect(screen, (30, 58, 138), (bx + 2, by + 2, bw - 4, 22))

    v_lbl = VEHICLE_LABELS.get(vehicle_class, "PLANE")
    title = f"PILIH COMMAND [{filter_mode}] (Wahana:{v_lbl})"
    screen.blit(fonts["md"].render(title[:48], True, (255, 255, 255)), (bx + 10, by + 4))

    # Vehicle filter tabs
    fx = bx + 10
    for fmode in PICKER_FILTERS:
        pw = len(fmode) * 7 + 10
        is_f = fmode == filter_mode
        bg = (24, 52, 118) if is_f else (30, 41, 59)
        pygame.draw.rect(screen, bg, (fx, by + 27, pw, 16))
        if is_f:
            pygame.draw.rect(screen, (250, 204, 21), (fx, by + 27, pw, 16), 1)
        screen.blit(fonts["xs"].render(fmode, True, (254, 240, 138) if is_f else (148, 163, 184)), (fx + 5, by + 29))
        fx += pw + 5

    if filter_mode == "CUSTOM":
        meta = cmd_meta(custom_id)
        pygame.draw.rect(screen, (24, 52, 118), (bx + 12, by + 62, bw - 24, 30))
        pygame.draw.rect(screen, (250, 204, 21), (bx + 12, by + 62, bw - 24, 30), 1)
        screen.blit(fonts["md"].render(f"Custom MAV_CMD ID:  <  {custom_id}  >", True, (255, 255, 255)), (bx + 22, by + 69))
        screen.blit(fonts["sm"].render(f"Nama: {meta[2]}", True, (254, 240, 138)), (bx + 16, by + 106))
        plbl = " | ".join(f"P{i+1}:{lbl}" for i, lbl in enumerate(meta[5]))
        screen.blit(fonts["xs"].render(plbl[:64], True, (186, 230, 253)), (bx + 16, by + 130))
        screen.blit(fonts["xs"].render("L/R:+/-1   L2/R2:+/-100   Y/SEL:Ketik ID   A:Pakai   B:Batal", True, (148, 163, 184)), (bx + 16, by + 214))
        return

    vis_rows = 8
    start = max(0, min(sel_idx - vis_rows // 2, max(0, len(cmds) - vis_rows)))
    for k, row in enumerate(cmds[start:start + vis_rows]):
        idx = start + k
        y = by + 48 + k * 20
        is_sel = idx == sel_idx
        if is_sel:
            pygame.draw.rect(screen, (24, 52, 118), (bx + 8, y - 1, bw - 16, 18))
            pygame.draw.rect(screen, (250, 204, 21), (bx + 8, y - 1, bw - 16, 18), 1)
        vtag = "/".join(v for v in ("P", "V", "C", "R") if v in row[3])
        line = f"{row[0]:5d} {row[2][:32]:<32} [{vtag}]"
        screen.blit(fonts["xs"].render(line[:62], True, (254, 240, 138) if is_sel else (203, 213, 225)), (bx + 12, y + 2))

    pygame.draw.line(screen, (51, 65, 85), (bx + 8, by + 210), (bx + bw - 8, by + 210), 1)
    if cmds and 0 <= sel_idx < len(cmds):
        p_info = " | ".join(f"P{i+1}:{lbl}" for i, lbl in enumerate(cmds[sel_idx][5]) if lbl != "Empty")
        p_txt = (p_info if p_info else "Tanpa parameter tambahan") + " | L1/R1:Filter A:OK"
    else:
        p_txt = "Kosong | L1/R1:Filter  B:Tutup"
    screen.blit(fonts["xs"].render(p_txt[:66], True, (254, 240, 138)), (bx + 12, by + 216))


def _fmt_num(val: float, w: int = 5) -> str:
    if abs(val - round(val)) < 1e-3 and abs(val) < 100000:
        s = str(int(round(val)))
    else:
        s = f"{val:.1f}"
    return s[:w]


def draw_mission_grid(
    screen: pygame.Surface,
    plan_wps: list,
    sel_wp: int,
    home_lat: float,
    home_lon: float,
    home_alt: float,
    st: TelemetryState,
    cfg: dict,
    fonts: dict,
) -> None:
    """Render full-screen Mission Planner Flight Plan review table (#, Cmd, P1..P4, Alt, Frame, Dist, AZ)."""
    legs, total_m = compute_leg_stats(plan_wps, home_lat, home_lon, home_alt)
    v_lbl = VEHICLE_LABELS.get(st.vehicle_class, "PLANE")
    link_tag = "FC SIAP" if st.connected else "DRAFT OFFLINE"

    pygame.draw.rect(screen, (20, 28, 42), (4, 25, SCREEN_W - 8, 18))
    top_info = f"REVIEW MISI | WP:{len(plan_wps)} | Jarak:{total_m:.0f}m | {v_lbl} | DefAlt:{int(cfg.get('default_alt', 50))}m | {link_tag}"
    screen.blit(fonts["xs"].render(top_info[:72], True, (250, 204, 21)), (8, 28))

    pygame.draw.rect(screen, (30, 41, 59), (4, 45, SCREEN_W - 8, 16))
    hdr = f"{'#':>2} {'CMD':<9} {'P1':<5} {'P2':<5} {'P3':<4} {'P4':<4} {'ALT':<4} {'FRM':<4} {'DIST':<5} {'AZ':<3} {'ANG':<5}"
    screen.blit(fonts["xs"].render(hdr, True, (148, 163, 184)), (8, 47))

    if not plan_wps:
        screen.blit(fonts["sm"].render("(Belum ada waypoint. Tekan B/SELECT kembali ke Peta lalu A untuk tambah)", True, (148, 163, 184)), (14, 96))
    else:
        vis = 7
        start = max(0, min(sel_wp - 3, max(0, len(plan_wps) - vis)))
        for k, wp in enumerate(plan_wps[start:start + vis]):
            idx = start + k
            y = 63 + k * 19
            is_s = idx == sel_wp
            if is_s:
                pygame.draw.rect(screen, (24, 52, 118), (4, y - 1, SCREEN_W - 8, 18))
                pygame.draw.rect(screen, (250, 204, 21), (4, y - 1, SCREEN_W - 8, 18), 1)
            meta = cmd_meta(wp["cmd"])
            flbl = next((lbl.split()[0] for fid, lbl in FRAME_OPTIONS if fid == wp.get("frame", 6)), f"F{wp.get('frame', 6)}")
            leg = legs[idx]
            dists = f"{int(round(leg[0]))}m" if leg is not None else "--"
            azs = f"{int(round(leg[1])):03d}" if leg is not None else "--"
            angs = f"{leg[2]:+.1f}" if leg is not None else "--"
            alts = f"{int(round(wp['alt']))}m" if meta[4] else "--"
            row_txt = (
                f"{idx+1:2d} {meta[1][:9]:<9} "
                f"{_fmt_num(wp['p1'], 5):<5} {_fmt_num(wp['p2'], 5):<5} "
                f"{_fmt_num(wp['p3'], 4):<4} {_fmt_num(wp['p4'], 4):<4} "
                f"{alts:<4} {flbl:<4} {dists[:5]:<5} {azs:<3} {angs[:5]:<5}"
            )
            screen.blit(fonts["xs"].render(row_txt, True, (255, 255, 255) if is_s else (226, 232, 240)), (8, y + 1))

    # Bottom inspector box for highlighted waypoint + Planned Home + link status
    pygame.draw.rect(screen, (15, 23, 42), (4, 199, SCREEN_W - 8, 69))
    pygame.draw.rect(screen, (71, 85, 105), (4, 199, SCREEN_W - 8, 69), 1)
    if plan_wps and 0 <= sel_wp < len(plan_wps):
        swp = plan_wps[sel_wp]
        meta = cmd_meta(swp["cmd"])
        plbls = meta[5]
        leg = legs[sel_wp]
        dist_s = f"{int(round(leg[0]))}m" if leg is not None else "--"
        az_s = f"{int(round(leg[1])):03d}" if leg is not None else "--"
        ang_s = f"{leg[2]:+.1f} deg" if leg is not None else "--"
        l1 = f"WP#{sel_wp+1} {meta[2]}  Lat:{swp['lat']:.6f}  Lon:{swp['lon']:.6f}"
        l2 = f"P1({plbls[0][:7]}):{swp['p1']:.1f} P2({plbls[1][:7]}):{swp['p2']:.1f} P3({plbls[2][:6]}):{swp['p3']:.1f} P4({plbls[3][:6]}):{swp['p4']:.1f}"
        l3 = f"Dist:{dist_s}  AZ:{az_s}  Angle:{ang_s} | Home:{home_lat:.4f},{home_lon:.4f}"
        l4 = "STATUS: FC TERHUBUNG - Siap Write WPs (START -> Write)" if st.connected else "STATUS: OFFLINE DRAFT - Review/Simpan OK, sambungkan FC lalu Write"
        screen.blit(fonts["xs"].render(l1[:72], True, (254, 240, 138)), (8, 203))
        screen.blit(fonts["xs"].render(l2[:72], True, (186, 230, 253)), (8, 219))
        screen.blit(fonts["xs"].render(l3[:72], True, (203, 213, 225)), (8, 235))
        screen.blit(fonts["xs"].render(l4[:72], True, (74, 222, 128) if st.connected else (250, 204, 21)), (8, 251))


NUMPAD_ROWS = [
    ["7", "8", "9", "DEL"],
    ["4", "5", "6", "CLR"],
    ["1", "2", "3", "+/-"],
    [".", "0", "BTL", "OK"],
]


def _format_edit_num(val: float, decimals: int = 2) -> str:
    s = f"{float(val):.{decimals}f}"
    if "." in s:
        s = s.rstrip("0").rstrip(".")
    return s if s not in ("", "-0") else "0"


def generate_polygon_survey(
    poly_pts: list,
    survey_cfg: dict,
    default_frame: int = 6,
) -> list:
    """Generate Mission Planner-style boustrophedon survey WPs inside a lat/lon polygon."""
    if not poly_pts or len(poly_pts) < 3:
        return []
    alt = max(1.0, float(survey_cfg.get("alt", 50.0)))
    spacing = max(2.0, float(survey_cfg.get("spacing", 35.0)))
    angle = float(survey_cfg.get("angle", 0.0)) % 360.0
    overshoot = max(0.0, float(survey_cfg.get("overshoot", 20.0)))
    cam_trigg = max(0.0, float(survey_cfg.get("cam_trigg", 0.0)))

    lat0 = sum(p[0] for p in poly_pts) / len(poly_pts)
    lon0 = sum(p[1] for p in poly_pts) / len(poly_pts)
    m_lat = 111319.9
    m_lon = 111319.9 * max(0.01, math.cos(math.radians(lat0)))

    theta = math.radians(angle)
    ux, uy = math.sin(theta), math.cos(theta)
    vx, vy = math.cos(theta), -math.sin(theta)

    poly_sp = []
    for plat, plon in poly_pts:
        x = (plon - lon0) * m_lon
        y = (plat - lat0) * m_lat
        s = x * vx + y * vy
        p = x * ux + y * uy
        poly_sp.append((s, p))

    s_vals = [sp[0] for sp in poly_sp]
    s_min, s_max = min(s_vals), max(s_vals)
    if s_max - s_min < 1.0:
        return []

    if (s_max - s_min) <= spacing:
        scans = [(s_min + s_max) * 0.5]
    else:
        scans = []
        s_cur = s_min + spacing * 0.5
        while s_cur < s_max - 0.5:
            scans.append(s_cur)
            s_cur += spacing
        if not scans:
            scans = [(s_min + s_max) * 0.5]
        elif (s_max - scans[-1]) > spacing * 0.65:
            scans.append(s_max - spacing * 0.3)

    wps = []
    lane_idx = 0
    n_verts = len(poly_sp)
    for s_line in scans:
        hits = []
        for i in range(n_verts):
            s0, p0 = poly_sp[i]
            s1, p1 = poly_sp[(i + 1) % n_verts]
            if (s0 <= s_line < s1) or (s1 <= s_line < s0):
                t = (s_line - s0) / (s1 - s0)
                hits.append(p0 + t * (p1 - p0))
        if len(hits) < 2:
            continue
        hits.sort()
        segments = []
        for k in range(0, len(hits) - 1, 2):
            p_a, p_b = hits[k], hits[k + 1]
            if p_b - p_a >= 1.0:
                segments.append((p_a - overshoot, p_b + overshoot))
        if not segments:
            continue
        pts_along = segments if (lane_idx % 2 == 0) else [(seg[1], seg[0]) for seg in reversed(segments)]
        for p_start, p_end in pts_along:
            for p_pos in (p_start, p_end):
                x = s_line * vx + p_pos * ux
                y = s_line * vy + p_pos * uy
                wlat = lat0 + (y / m_lat)
                wlon = lon0 + (x / m_lon)
                wps.append(make_waypoint(wlat, wlon, alt, 16, default_frame))
        lane_idx += 1

    if wps and cam_trigg > 0.0:
        wps.insert(0, make_waypoint(0.0, 0.0, 0.0, 206, 2, [cam_trigg, 0.0, 0.0, 0.0]))
        wps.append(make_waypoint(0.0, 0.0, 0.0, 206, 2, [0.0, 0.0, 0.0, 0.0]))
    return wps


def draw_numpad(
    screen: pygame.Surface,
    title: str,
    buf_str: str,
    sel_r: int,
    sel_c: int,
    fresh: bool,
    fonts: dict,
) -> None:
    """Render D-Pad virtual numeric keypad overlay for exact numeric/decimal/signed input."""
    bx, by, bw, bh = 106, 32, 300, 226
    pygame.draw.rect(screen, (15, 23, 42), (bx, by, bw, bh))
    pygame.draw.rect(screen, (250, 204, 21), (bx, by, bw, bh), 2)
    screen.blit(fonts["sm"].render(title[:34], True, (250, 204, 21)), (bx + 12, by + 7))

    disp_rect = pygame.Rect(bx + 12, by + 27, bw - 24, 30)
    pygame.draw.rect(screen, (10, 15, 28), disp_rect)
    pygame.draw.rect(screen, (100, 116, 139), disp_rect, 1)
    disp_val = (buf_str if buf_str else "0") + "_"
    screen.blit(fonts["md"].render(disp_val[-18:], True, (255, 255, 255)), (disp_rect.x + 8, disp_rect.y + 6))
    if fresh:
        tag = fonts["xs"].render("[GANTI]", True, (148, 163, 184))
        screen.blit(tag, (disp_rect.right - tag.get_width() - 6, disp_rect.y + 8))

    gx0, gy0, cw, ch, gap = bx + 12, by + 65, 65, 31, 5
    for r_i, row_keys in enumerate(NUMPAD_ROWS):
        for c_i, key_lbl in enumerate(row_keys):
            kx = gx0 + c_i * (cw + gap)
            ky = gy0 + r_i * (ch + gap)
            is_sel = (r_i == sel_r and c_i == sel_c)
            if is_sel:
                kbg = (24, 52, 118)
                kbdr = (250, 204, 21)
                kfg = (254, 240, 138)
            elif key_lbl == "OK":
                kbg = (20, 83, 45)
                kbdr = (74, 222, 128)
                kfg = (220, 252, 231)
            elif key_lbl == "BTL":
                kbg = (127, 29, 29)
                kbdr = (248, 113, 113)
                kfg = (254, 226, 226)
            else:
                kbg = (30, 41, 59)
                kbdr = (71, 85, 105)
                kfg = (226, 232, 240)
            pygame.draw.rect(screen, kbg, (kx, ky, cw, ch))
            pygame.draw.rect(screen, kbdr, (kx, ky, cw, ch), 2 if is_sel else 1)
            ts = fonts["sm"].render(key_lbl, True, kfg)
            screen.blit(ts, (kx + (cw - ts.get_width()) // 2, ky + (ch - ts.get_height()) // 2))

    hint = "D-Pad:Pilih  A:Tekan  X:Hapus  Y:OK  B:Batal"
    screen.blit(fonts["xs"].render(hint, True, (148, 163, 184)), (bx + 12, by + 209))


def draw_survey_dialog(
    screen: pygame.Surface,
    survey_cfg: dict,
    poly_count: int,
    row_idx: int,
    est_wps: int,
    fonts: dict,
) -> None:
    """Render Mission Planner-style Auto-WP Polygon Survey configuration overlay."""
    bx, by, bw, bh = 56, 32, 400, 228
    pygame.draw.rect(screen, (15, 23, 42), (bx, by, bw, bh))
    pygame.draw.rect(screen, (250, 204, 21), (bx, by, bw, bh), 2)
    title = f"AUTO-WP SURVEY GRID (POLYGON: {poly_count} TITIK)"
    screen.blit(fonts["sm"].render(title, True, (250, 204, 21)), (bx + 12, by + 8))

    cam_t = float(survey_cfg.get("cam_trigg", 0.0))
    mode_lbl = "Ganti Semua WP Misi" if survey_cfg.get("replace", True) else "Tambah ke Akhir Misi"
    rows = [
        ("Altitude (m)", f"{survey_cfg.get('alt', 50.0):g} m"),
        ("Jarak Jalur (m)", f"{survey_cfg.get('spacing', 35.0):g} m"),
        ("Sudut Grid (deg)", f"{survey_cfg.get('angle', 0.0):g} deg"),
        ("Overshoot (m)", f"{survey_cfg.get('overshoot', 20.0):g} m"),
        ("Cam Trigger (m)", f"{cam_t:g} m (DO_206)" if cam_t > 0 else "OFF (0 m)"),
        ("Mode Hasil WP", mode_lbl),
        ("[>> GENERATE AUTO-WP <<]", f"Buat {est_wps} WP sekarang"),
    ]
    for i, (lbl, val) in enumerate(rows):
        y = by + 31 + i * 21
        is_sel = i == row_idx
        if is_sel:
            pygame.draw.rect(screen, (24, 52, 118), (bx + 8, y - 1, bw - 16, 19))
            pygame.draw.rect(screen, (250, 204, 21), (bx + 8, y - 1, bw - 16, 19), 1)
        elif i == 6:
            pygame.draw.rect(screen, (20, 83, 45), (bx + 8, y - 1, bw - 16, 19))
        lcol = (254, 240, 138) if (is_sel and i == 6) else ((255, 255, 255) if is_sel else (203, 213, 225))
        vcol = (74, 222, 128) if i == 6 else ((254, 240, 138) if is_sel else (186, 230, 253))
        screen.blit(fonts["sm"].render(lbl[:24], True, lcol), (bx + 14, y + 1))
        screen.blit(fonts["sm"].render(val[:22], True, vcol), (bx + 210, y + 1))

    est_col = (74, 222, 128) if est_wps > 0 else (248, 113, 113)
    est_txt = f"Estimasi hasil: {est_wps} WP (Nav + CamTrigg)" if cam_t > 0 and est_wps > 0 else f"Estimasi hasil: {est_wps} WP Survey"
    screen.blit(fonts["xs"].render(est_txt, True, est_col), (bx + 12, by + 184))
    pygame.draw.line(screen, (51, 65, 85), (bx + 8, by + 203), (bx + bw - 8, by + 203), 1)
    hint = "U/D:Baris  L/R:Ubah  A:Numpad/Eksekusi  B:Tutup"
    screen.blit(fonts["xs"].render(hint, True, (148, 163, 184)), (bx + 12, by + 209))


def run_self_test() -> int:
    """Render all primary screens + WP Detail Editor, Command Picker & Mission Grid Review."""
    pygame.init()
    screen = pygame.Surface((SCREEN_W, SCREEN_H))
    fonts = build_fonts()
    cfg = dict(DEFAULT_CONFIG)
    st = TelemetryState(cfg["last_lat"], cfg["last_lon"])
    st.vehicle_class = "V"
    worker = MavlinkWorker(st, cfg)
    worker.start("demo")
    time.sleep(0.3)
    tiles = TileCache()
    tiles.precache_area(cfg["map_source"], st.lat, st.lon, zooms=(16,))

    out_dir = "/tmp/pocketgcs_selftest"
    os.makedirs(out_dir, exist_ok=True)
    left = pygame.Rect(0, 24, 256, SCREEN_H - 42)
    right = pygame.Rect(256, 24, 256, SCREEN_H - 42)

    # 1. Flight Data: HUD + Map
    screen.fill((14, 18, 26))
    draw_topbar(screen, st, "DATA", "HUD+MAP", fonts)
    draw_hud(screen, left, st, fonts)
    draw_map(screen, right, tiles, cfg["map_source"], st.lat, st.lon, cfg["map_zoom"], st, st.fc_wps, -1, False, fonts)
    draw_footer(screen, "L1/R1:View  Y:FlightPlan  SEL:EditQuick  START:Menu  MENU:Keluar", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_hud_map.png"))

    # 2. Flight Data: HUD + Custom Quick
    screen.fill((14, 18, 26))
    draw_topbar(screen, st, "DATA", "HUD+QUICK", fonts)
    draw_hud(screen, left, st, fonts)
    draw_quick_grid(screen, right, st, cfg["quick_slots"], True, 2, fonts)
    draw_footer(screen, "EDIT QUICK: Left/Right=Slot  Up/Down=Metric  A/SEL=Simpan", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_hud_quick.png"))

    # 2b. Flight Data: HUD + Messages
    screen.fill((14, 18, 26))
    draw_topbar(screen, st, "DATA", "HUD+MSG", fonts)
    draw_hud(screen, left, st, fonts)
    draw_messages_panel(screen, right, st, fonts)
    draw_footer(screen, "L1/R1:View  Y:FlightPlan  SEL:EditQuick  START:Menu", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_hud_msg.png"))

    # Demo VTOL mission containing VTOL takeoff, transition (non-positional DO), waypoint, VTOL land
    vtol_wps = [
        make_waypoint(st.lat, st.lon, 30.0, 84, 6, (0.0, 15.0, 0.0, 0.0)),
        make_waypoint(0.0, 0.0, 0.0, 3000, 6, (4.0, 0.0, 0.0, 0.0)),
        make_waypoint(st.lat + 0.0020, st.lon + 0.0018, 80.0, 16, 6, (2.0, 15.0, 0.0, 90.0)),
        make_waypoint(st.lat + 0.0004, st.lon + 0.0024, 25.0, 85, 11, (0.0, 0.0, 20.0, 0.0)),
    ]

    # 3. Flight Plan: Map + WP list
    screen.fill((14, 18, 26))
    draw_topbar(screen, st, "PLAN", "", fonts)
    mrect = pygame.Rect(0, 24, 344, SCREEN_H - 42)
    lrect = pygame.Rect(344, 24, SCREEN_W - 344, SCREEN_H - 42)
    draw_map(screen, mrect, tiles, cfg["map_source"], vtol_wps[0]["lat"], vtol_wps[0]["lon"], 16, st, vtol_wps, 1, True, fonts, planned_home=(st.home_lat, st.home_lon))
    pygame.draw.rect(screen, (20, 26, 36), lrect)
    pygame.draw.rect(screen, (71, 85, 105), lrect, 1)
    screen.blit(fonts["sm"].render("WP(4) VTOL", True, (250, 204, 21)), (352, 30))
    for i, wp in enumerate(vtol_wps):
        meta = cmd_meta(wp["cmd"])
        val_txt = f"{int(wp['alt'])}m" if meta[4] else f"P1:{wp['p1']:.0f}"
        if i == 1:
            pygame.draw.rect(screen, (30, 58, 138), (348, 50 + i * 20, 160, 17))
        screen.blit(fonts["xs"].render(f"#{i+1} {meta[1][:8]} {val_txt}", True, (226, 232, 240)), (352, 52 + i * 20))
    draw_footer(screen, "D-Pad:Peta  A:+WP  B:Detail  SEL:Tabel  X:Del  START:Menu", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_flight_plan.png"))

    # 3b. WP Detail Editor overlay
    draw_wp_editor(screen, vtol_wps[1], 1, 2, 1, "V", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_wp_editor.png"))

    # 3c. Adaptive Command Picker overlay (VTOL filter)
    screen.fill((14, 18, 26))
    draw_topbar(screen, st, "PLAN", "", fonts)
    draw_map(screen, mrect, tiles, cfg["map_source"], vtol_wps[0]["lat"], vtol_wps[0]["lon"], 16, st, vtol_wps, 0, True, fonts, planned_home=(st.home_lat, st.home_lon))
    vtol_cmds = get_filtered_commands("AUTO", "V")
    vtol_idx = next((idx for idx, r in enumerate(vtol_cmds) if r[0] == 84), 0)
    draw_cmd_picker(screen, vtol_cmds, vtol_idx, "AUTO", "V", 3000, fonts)
    draw_footer(screen, "U/D:Pilih  L1/R1:FilterWahana  A:Pakai  B:Kembali", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_cmd_picker.png"))

    # 3d. Full Mission Grid Review (offline draft simulation)
    st_off = TelemetryState(st.home_lat, st.home_lon)
    st_off.vehicle_class = "V"
    st_off.link_label = "OFFLINE"
    screen.fill((14, 18, 26))
    draw_topbar(screen, st_off, "PLAN", "", fonts)
    draw_mission_grid(screen, vtol_wps, 2, st.home_lat, st.home_lon, 0.0, st_off, cfg, fonts)
    draw_footer(screen, "U/D:Pilih  A:EditDetail  L1/R1:GeserUrutan  SEL:Peta  START:Menu", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_mission_grid.png"))

    # 3e. Virtual Numeric Keypad overlay
    screen.fill((14, 18, 26))
    draw_topbar(screen, st_off, "PLAN", "", fonts)
    draw_map(screen, mrect, tiles, cfg["map_source"], vtol_wps[0]["lat"], vtol_wps[0]["lon"], 16, st_off, vtol_wps, 1, True, fonts, planned_home=(st.home_lat, st.home_lon))
    draw_wp_editor(screen, vtol_wps[1], 1, 6, 1, "V", fonts)
    draw_numpad(screen, "Edit Alt (m)", "125.5", 1, 1, True, fonts)
    draw_footer(screen, "D-Pad:Pilih  A:Tekan  X:Hapus  Y:OK  B:Batal", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_numpad.png"))

    # 3f. Polygon Drawing + Survey Auto-WP output
    poly_demo = [
        (st.home_lat + 0.0005, st.home_lon + 0.0012),
        (st.home_lat + 0.0006, st.home_lon + 0.0026),
        (st.home_lat - 0.0005, st.home_lon + 0.0028),
        (st.home_lat - 0.0006, st.home_lon + 0.0013),
    ]
    survey_demo_cfg = {"alt": 60.0, "spacing": 35.0, "angle": 45.0, "overshoot": 15.0, "cam_trigg": 25.0, "replace": True}
    auto_wps = generate_polygon_survey(poly_demo, survey_demo_cfg, 6)
    screen.fill((14, 18, 26))
    draw_topbar(screen, st_off, "PLAN", "", fonts)
    draw_map(screen, mrect, tiles, cfg["map_source"], st.home_lat, st.home_lon + 0.0020, 16, st_off, auto_wps, 1, True, fonts, planned_home=(st.home_lat, st.home_lon), poly_pts=poly_demo, poly_sel=1)
    pygame.draw.rect(screen, (20, 26, 36), lrect)
    pygame.draw.rect(screen, (71, 85, 105), lrect, 1)
    screen.blit(fonts["sm"].render(f"POLY SURVEY ({len(poly_demo)})", True, (34, 211, 238)), (352, 29))
    screen.blit(fonts["xs"].render(f"Auto-WP: {len(auto_wps)} WP", True, (74, 222, 128)), (352, 45))
    for i, (plat, plon) in enumerate(poly_demo):
        y = 75 + i * 19
        if i == 1:
            pygame.draw.rect(screen, (24, 52, 118), (348, y - 2, 160, 17))
            pygame.draw.rect(screen, (250, 204, 21), (348, y - 2, 160, 17), 1)
        screen.blit(fonts["xs"].render(f"P{i+1} {plat:.4f},{plon:.4f}", True, (254, 240, 138) if i == 1 else (226, 232, 240)), (352, y))
    draw_footer(screen, "POLY: D-Pad:Peta A:+Titik X:Hapus L1/R1:Pilih B:Survey START:Menu", fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_polygon.png"))

    # 3g. Auto-WP Survey Config overlay
    draw_survey_dialog(screen, survey_demo_cfg, len(poly_demo), 2, len(auto_wps), fonts)
    pygame.image.save(screen, os.path.join(out_dir, "st_survey_cfg.png"))

    worker.stop()
    pygame.quit()
    print("SELFTEST_OK:", sorted(os.listdir(out_dir)))
    return 0


def run_interactive() -> int:
    pygame.init()
    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.mouse.set_visible(False)
    fonts = build_fonts()
    cfg = load_config()
    st = TelemetryState(cfg["last_lat"], cfg["last_lon"])
    st.vehicle_class = cfg.get("offline_vehicle", "V")
    tiles = TileCache()
    worker = MavlinkWorker(st, cfg)
    worker.start(cfg.get("conn_mode", "udp"))
    ev = EvdevReader()

    tab = "DATA"
    fd_views = ["HUD+MAP", "HUD+QUICK", "HUD+MSG", "FULL MAP"]
    fd_idx = 0
    edit_quick = False
    quick_slot = 0

    plan_wps = []
    sel_wp = 0
    plan_view = "map"  # "map" | "grid"
    plan_home_lat = float(cfg["last_lat"])
    plan_home_lon = float(cfg["last_lon"])
    plan_home_alt = 0.0
    cursor_lat = float(cfg["last_lat"])
    cursor_lon = float(cfg["last_lon"])
    zoom = int(cfg.get("map_zoom", 16))
    map_src = cfg.get("map_source", "sat")

    if os.path.exists(DRAFT_PATH):
        try:
            d_wps, d_hlat, d_hlon, d_halt = load_waypoints_file(DRAFT_PATH)
            if d_wps:
                plan_wps = d_wps
                if d_hlat is not None and (abs(d_hlat) > 1e-4 or abs(d_hlon) > 1e-4):
                    plan_home_lat, plan_home_lon, plan_home_alt = d_hlat, d_hlon, d_halt
                first_pos = next((w for w in plan_wps if cmd_meta(w["cmd"])[4] and (abs(w["lat"]) > 1e-4 or abs(w["lon"]) > 1e-4)), None)
                if first_pos:
                    cursor_lat, cursor_lon = first_pos["lat"], first_pos["lon"]
                else:
                    cursor_lat, cursor_lon = plan_home_lat, plan_home_lon
        except Exception:
            pass

    last_fc_wps_seq = 0
    pending_read_apply = False
    last_seen_status = ""
    toast_text = ""
    toast_sev = 6
    toast_until = 0.0

    menu_mode = None  # None | "main" | "conn" | "plan_opts" | "files"
    menu_items = []
    menu_sel = 0
    bt_devs = []
    file_entries = []

    editor_mode = None  # None | "wp_edit" | "cmd_pick" | "numpad" | "survey"
    ed_row = 0
    ed_step_idx = 1
    pick_filter_idx = 0
    pick_sel = 0
    pick_custom_id = 16
    poly_pts = []
    poly_sel = 0
    poly_mode = False
    survey_cfg = {
        "alt": float(cfg.get("default_alt", 50.0)),
        "spacing": 35.0,
        "angle": 0.0,
        "overshoot": 20.0,
        "cam_trigg": 0.0,
        "replace": True,
    }
    survey_row = 0
    numpad = {
        "active": False,
        "title": "",
        "buf": "0",
        "fresh": True,
        "r": 0,
        "c": 0,
        "allow_neg": True,
        "allow_dot": True,
        "on_ok": None,
        "ret_mode": None,
        "ret_menu": None,
    }

    clock = pygame.time.Clock()
    running = True

    def notify(msg: str, sev: int = 6) -> None:
        nonlocal toast_text, toast_sev, toast_until
        toast_text = msg
        toast_sev = sev
        toast_until = time.time() + 4.5

    def save_draft() -> None:
        try:
            save_waypoints_file(DRAFT_PATH, plan_wps, plan_home_lat, plan_home_lon, plan_home_alt)
        except Exception:
            pass

    def open_wp_editor():
        nonlocal editor_mode, ed_row
        if plan_wps:
            editor_mode = "wp_edit"
            ed_row = 0

    def open_numpad(
        title: str,
        init_val: float,
        on_ok,
        decimals: int = 2,
        allow_neg: bool = True,
        allow_dot: bool = True,
    ) -> None:
        nonlocal editor_mode, menu_mode
        numpad["title"] = title
        if allow_dot:
            numpad["buf"] = f"{float(init_val):.{decimals}f}" if decimals >= 6 else _format_edit_num(init_val, decimals)
        else:
            numpad["buf"] = str(int(round(init_val)))
        numpad["fresh"] = True
        numpad["r"] = 0
        numpad["c"] = 0
        numpad["allow_neg"] = allow_neg
        numpad["allow_dot"] = allow_dot
        numpad["on_ok"] = on_ok
        numpad["ret_mode"] = editor_mode
        numpad["ret_menu"] = menu_mode
        numpad["active"] = True
        menu_mode = None
        editor_mode = "numpad"

    def close_numpad() -> None:
        nonlocal editor_mode
        numpad["active"] = False
        editor_mode = numpad["ret_mode"]
        ret_menu = numpad.get("ret_menu")
        numpad["ret_menu"] = None
        if ret_menu == "plan_opts":
            open_plan_opts_menu()

    def open_cmd_picker():
        nonlocal editor_mode, pick_filter_idx, pick_sel, pick_custom_id
        if not plan_wps:
            return
        cur_cmd = plan_wps[sel_wp]["cmd"]
        pick_custom_id = cur_cmd
        auto_cmds = get_filtered_commands("AUTO", st.vehicle_class)
        idx = next((i for i, r in enumerate(auto_cmds) if r[0] == cur_cmd), -1)
        if idx >= 0:
            pick_filter_idx = 0
            pick_sel = idx
        else:
            all_cmds = get_filtered_commands("ALL", st.vehicle_class)
            idx_all = next((i for i, r in enumerate(all_cmds) if r[0] == cur_cmd), -1)
            if idx_all >= 0:
                pick_filter_idx = 1
                pick_sel = idx_all
            else:
                pick_filter_idx = PICKER_FILTERS.index("CUSTOM")
                pick_sel = 0
        editor_mode = "cmd_pick"

    def open_main_menu():
        nonlocal menu_mode, menu_items, menu_sel
        menu_mode = "main"
        menu_sel = 0
        if tab == "DATA":
            menu_items = [
                "Pindah ke Tab FLIGHT PLAN",
                "Kustomisasi Kotak QUICK",
                f"Sumber Peta: {map_src.upper()}",
                "Pre-Cache Peta Offline (Area Ini)",
                "Pilih Koneksi (WiFi/BT/Demo)",
                "Reset Posisi Peta ke Drone",
                "Keluar ke RetroPie",
            ]
        else:
            poly_header = (
                [
                    "Generate Auto-WP Survey...",
                    "Kembali ke Mode WP Biasa",
                    "Hapus Semua Titik Polygon",
                ]
                if poly_mode
                else ["Mode Polygon & Auto-WP (Survey)"]
            )
            menu_items = poly_header + [
                "Edit WP Detail (Cmd/Frame/P1-4)",
                f"Tampilan Tabel Review ({'AKTIF' if plan_view == 'grid' else 'BUKA'})",
                "Sisipkan WP di Kursor (Insert)",
                "Duplikat WP Terpilih",
                "Geser WP Naik (Move Up)",
                "Geser WP Turun (Move Down)",
                "Read WPs from FC (Tarik Misi)",
                "Write WPs to FC (Upload Misi)",
                f"Opsi Plan (DefAlt {int(cfg.get('default_alt', 50))}m / Home / Wahana)",
                "File Misi Offline (.waypoints)",
                "Hapus Semua WP (Clear Mission)",
                "Pre-Cache Peta Offline (Area Ini)",
                "Pilih Koneksi (WiFi/BT/Demo)",
                "Pindah ke Tab FLIGHT DATA",
                "Keluar ke RetroPie",
            ]

    def open_plan_opts_menu():
        nonlocal menu_mode, menu_items, menu_sel
        menu_mode = "plan_opts"
        menu_sel = 0
        dalt = _format_edit_num(cfg.get("default_alt", 50.0), 1)
        dfrm = next((lbl.split()[0] for fid, lbl in FRAME_OPTIONS if fid == cfg.get("default_frame", 6)), "REL")
        ov = VEHICLE_LABELS.get(cfg.get("offline_vehicle", "V"), "VTOL")
        menu_items = [
            f"Ketik Default Alt ({dalt}m) [Numpad]",
            f"Default Alt +10m (Saat ini: {dalt}m)",
            f"Default Alt -10m (Saat ini: {dalt}m)",
            f"Default Frame: {dfrm}",
            "Terapkan Default Alt & Frame ke Semua WP",
            f"Wahana Offline: {ov}",
            "Set Planned Home di Kursor",
            "Center Peta ke Planned Home / Drone",
        ]

    def open_files_menu():
        nonlocal menu_mode, menu_items, menu_sel, file_entries
        menu_mode = "files"
        menu_sel = 0
        os.makedirs(MISSIONS_DIR, exist_ok=True)
        file_entries = sorted(
            f for f in os.listdir(MISSIONS_DIR)
            if f.lower().endswith((".waypoints", ".txt"))
        )
        menu_items = [
            "Simpan Misi Baru (mission_...waypoints)",
            "Simpan ke Draft Utama",
        ] + [f"Muat: {fn}" for fn in file_entries]

    def open_conn_menu():
        nonlocal menu_mode, menu_items, menu_sel, bt_devs
        menu_mode = "conn"
        menu_sel = 0
        bt_devs = scan_bt_devices()
        menu_items = [
            f"Wi-Fi UDP Listen (:{cfg['udp_port']})",
            f"Wi-Fi TCP ({cfg['tcp_host']}:{cfg['tcp_port']})",
            "Mode DEMO Simulator (Uji Coba)",
            "USB Serial (/dev/ttyUSB0)",
        ]
        for mac, name in bt_devs[:4]:
            menu_items.append(f"BT SPP: {name[:18]} ({mac[-5:]})")

    try:
        while running:
            ev.poll()
            for pg_ev in pygame.event.get():
                if pg_ev.type == pygame.QUIT:
                    running = False

            # Sync completed FC Read WPs & surface latest STATUSTEXT notifications
            with st.lock:
                cur_seq = st.fc_wps_seq
                cur_status = st.statustext
                cur_sev = st.status_sev
                if cur_status and cur_status != last_seen_status:
                    last_seen_status = cur_status
                    toast_text = cur_status
                    toast_sev = cur_sev
                    toast_until = time.time() + 4.5
                if pending_read_apply and cur_seq != last_fc_wps_seq:
                    last_fc_wps_seq = cur_seq
                    pending_read_apply = False
                    plan_wps = [dict(x) for x in st.fc_wps]
                    sel_wp = 0
                    if st.has_home:
                        plan_home_lat, plan_home_lon, plan_home_alt = st.home_lat, st.home_lon, st.fc_home_alt
                    first_pos = next((w for w in plan_wps if cmd_meta(w["cmd"])[4] and (abs(w["lat"]) > 1e-4 or abs(w["lon"]) > 1e-4)), None)
                    if first_pos:
                        cursor_lat, cursor_lon = first_pos["lat"], first_pos["lon"]
                    save_draft()
                elif not st.connected:
                    st.vehicle_class = cfg.get("offline_vehicle", "V")

            jp = ev.just_pressed
            held = ev.held

            if BTN_MENU in jp or (BTN_HOTKEY in held and BTN_START in jp):
                if editor_mode == "numpad":
                    close_numpad()
                elif editor_mode:
                    editor_mode = None
                elif menu_mode:
                    menu_mode = None
                elif edit_quick:
                    edit_quick = False
                    save_config(cfg)
                else:
                    running = False
                    continue

            if editor_mode == "numpad":
                if BTN_UP in jp:
                    numpad["r"] = (numpad["r"] - 1) % 4
                elif BTN_DOWN in jp:
                    numpad["r"] = (numpad["r"] + 1) % 4
                elif BTN_LEFT in jp:
                    numpad["c"] = (numpad["c"] - 1) % 4
                elif BTN_RIGHT in jp:
                    numpad["c"] = (numpad["c"] + 1) % 4
                elif BTN_B in jp:
                    close_numpad()
                elif BTN_X in jp:
                    numpad["fresh"] = False
                    numpad["buf"] = numpad["buf"][:-1]
                elif BTN_Y in jp:
                    try:
                        val = float(numpad["buf"])
                        if numpad["on_ok"]:
                            numpad["on_ok"](val)
                        close_numpad()
                    except ValueError:
                        notify("Angka tidak valid!", 4)
                elif BTN_A in jp or BTN_START in jp:
                    klbl = NUMPAD_ROWS[numpad["r"]][numpad["c"]]
                    if klbl == "BTL":
                        close_numpad()
                    elif klbl == "DEL":
                        numpad["fresh"] = False
                        numpad["buf"] = numpad["buf"][:-1]
                    elif klbl == "CLR":
                        numpad["fresh"] = False
                        numpad["buf"] = ""
                    elif klbl == "+/-":
                        numpad["fresh"] = False
                        if numpad["allow_neg"]:
                            b = numpad["buf"]
                            numpad["buf"] = b[1:] if b.startswith("-") else ("-" + b)
                    elif klbl == ".":
                        if numpad["allow_dot"]:
                            if numpad["fresh"]:
                                numpad["buf"] = "0."
                                numpad["fresh"] = False
                            elif "." not in numpad["buf"]:
                                b = numpad["buf"]
                                numpad["buf"] = ("-0." if b == "-" else ("0." if b == "" else b + "."))
                    elif klbl == "OK":
                        try:
                            val = float(numpad["buf"])
                            if numpad["on_ok"]:
                                numpad["on_ok"](val)
                            close_numpad()
                        except ValueError:
                            notify("Angka tidak valid!", 4)
                    else:
                        if numpad["fresh"]:
                            numpad["buf"] = klbl
                            numpad["fresh"] = False
                        elif len(numpad["buf"]) < 15:
                            if numpad["buf"] == "0":
                                numpad["buf"] = klbl
                            elif numpad["buf"] == "-0":
                                numpad["buf"] = "-" + klbl
                            else:
                                numpad["buf"] += klbl

            elif editor_mode == "cmd_pick" and plan_wps:
                fmode = PICKER_FILTERS[pick_filter_idx]
                cmds = get_filtered_commands(fmode, st.vehicle_class)
                if BTN_L1 in jp:
                    pick_filter_idx = (pick_filter_idx - 1) % len(PICKER_FILTERS)
                    pick_sel = 0
                elif BTN_R1 in jp:
                    pick_filter_idx = (pick_filter_idx + 1) % len(PICKER_FILTERS)
                    pick_sel = 0
                elif BTN_B in jp:
                    editor_mode = "wp_edit"
                elif fmode == "CUSTOM":
                    if BTN_LEFT in jp:
                        pick_custom_id = max(1, pick_custom_id - 1)
                    elif BTN_RIGHT in jp:
                        pick_custom_id += 1
                    elif BTN_L2 in jp:
                        pick_custom_id = max(1, pick_custom_id - 100)
                    elif BTN_R2 in jp:
                        pick_custom_id += 100
                    elif BTN_Y in jp or BTN_SELECT in jp:
                        def _apply_custom_id(v: float) -> None:
                            nonlocal pick_custom_id
                            pick_custom_id = max(1, int(round(v)))
                        open_numpad("Ketik MAV_CMD ID", pick_custom_id, _apply_custom_id, decimals=0, allow_neg=False, allow_dot=False)
                    elif BTN_A in jp or BTN_START in jp:
                        meta = cmd_meta(pick_custom_id)
                        wp = plan_wps[sel_wp]
                        wp["cmd"] = pick_custom_id
                        wp["p1"], wp["p2"], wp["p3"], wp["p4"] = meta[6]
                        save_draft()
                        editor_mode = "wp_edit"
                else:
                    if BTN_UP in jp and cmds:
                        pick_sel = (pick_sel - 1) % len(cmds)
                    elif BTN_DOWN in jp and cmds:
                        pick_sel = (pick_sel + 1) % len(cmds)
                    elif BTN_L2 in jp and cmds:
                        pick_sel = max(0, pick_sel - 5)
                    elif BTN_R2 in jp and cmds:
                        pick_sel = min(len(cmds) - 1, pick_sel + 5)
                    elif (BTN_A in jp or BTN_START in jp) and cmds:
                        row = cmds[pick_sel]
                        wp = plan_wps[sel_wp]
                        wp["cmd"] = row[0]
                        wp["p1"], wp["p2"], wp["p3"], wp["p4"] = row[6]
                        if row[4] and abs(wp["lat"]) < 1e-4 and abs(wp["lon"]) < 1e-4:
                            wp["lat"], wp["lon"] = cursor_lat, cursor_lon
                            if wp["alt"] == 0.0:
                                wp["alt"] = float(cfg.get("default_alt", 50.0))
                        save_draft()
                        editor_mode = "wp_edit"

            elif editor_mode == "wp_edit" and plan_wps:
                wp = plan_wps[sel_wp]
                if BTN_UP in jp:
                    ed_row = (ed_row - 1) % 9
                elif BTN_DOWN in jp:
                    ed_row = (ed_row + 1) % 9
                elif BTN_L1 in jp:
                    ed_step_idx = (ed_step_idx - 1) % len(ED_STEPS)
                elif BTN_R1 in jp:
                    ed_step_idx = (ed_step_idx + 1) % len(ED_STEPS)
                elif BTN_B in jp:
                    save_draft()
                    editor_mode = None
                elif BTN_A in jp or BTN_START in jp:
                    if ed_row == 0:
                        open_cmd_picker()
                    elif ed_row == 1:
                        fids = [f[0] for f in FRAME_OPTIONS]
                        cur_f = wp.get("frame", 6)
                        wp["frame"] = fids[(fids.index(cur_f) + 1) % len(fids)] if cur_f in fids else 6
                        save_draft()
                    elif ed_row in (2, 3, 4, 5):
                        pidx = ed_row - 1
                        pkey = f"p{pidx}"
                        plbl = cmd_meta(wp["cmd"])[5][pidx - 1]
                        def _set_p(v: float, k: str = pkey) -> None:
                            plan_wps[sel_wp][k] = round(v, 4)
                            save_draft()
                        open_numpad(f"Ketik P{pidx}: {plbl}", wp[pkey], _set_p, decimals=3, allow_neg=True, allow_dot=True)
                    elif ed_row == 6:
                        def _set_alt(v: float) -> None:
                            plan_wps[sel_wp]["alt"] = round(v, 2)
                            save_draft()
                        open_numpad("Ketik Altitude (m)", wp["alt"], _set_alt, decimals=2, allow_neg=True, allow_dot=True)
                    elif ed_row == 7:
                        def _set_lat(v: float) -> None:
                            plan_wps[sel_wp]["lat"] = max(-85.0, min(85.0, v))
                            save_draft()
                        open_numpad("Ketik Latitude (deg)", wp["lat"], _set_lat, decimals=6, allow_neg=True, allow_dot=True)
                    elif ed_row == 8:
                        def _set_lon(v: float) -> None:
                            plan_wps[sel_wp]["lon"] = max(-180.0, min(180.0, v))
                            save_draft()
                        open_numpad("Ketik Longitude (deg)", wp["lon"], _set_lon, decimals=6, allow_neg=True, allow_dot=True)
                elif BTN_X in jp:
                    if ed_row == 1:
                        wp["frame"] = 6
                    elif ed_row in (2, 3, 4, 5):
                        wp[f"p{ed_row - 1}"] = 0.0
                    elif ed_row == 6:
                        wp["alt"] = 0.0
                    save_draft()
                elif BTN_LEFT in jp or BTN_RIGHT in jp:
                    sign = -1 if BTN_LEFT in jp else 1
                    _, step_val, step_deg = ED_STEPS[ed_step_idx]
                    if ed_row == 0:
                        acmds = get_filtered_commands("AUTO", st.vehicle_class) or MAV_CMD_CATALOG
                        cids = [r[0] for r in acmds]
                        nxt_i = ((cids.index(wp["cmd"]) + sign) % len(cids)) if wp["cmd"] in cids else 0
                        meta = acmds[nxt_i]
                        wp["cmd"] = meta[0]
                        wp["p1"], wp["p2"], wp["p3"], wp["p4"] = meta[6]
                        if meta[4] and abs(wp["lat"]) < 1e-4 and abs(wp["lon"]) < 1e-4:
                            wp["lat"], wp["lon"] = cursor_lat, cursor_lon
                            if wp["alt"] == 0.0:
                                wp["alt"] = float(cfg.get("default_alt", 50.0))
                    elif ed_row == 1:
                        fids = [f[0] for f in FRAME_OPTIONS]
                        cur_f = wp.get("frame", 6)
                        wp["frame"] = fids[(fids.index(cur_f) + sign) % len(fids)] if cur_f in fids else 6
                    elif ed_row in (2, 3, 4, 5):
                        pkey = f"p{ed_row - 1}"
                        wp[pkey] = round(wp[pkey] + sign * step_val, 3)
                    elif ed_row == 6:
                        wp["alt"] = round(wp["alt"] + sign * step_val, 2)
                    elif ed_row == 7:
                        wp["lat"] = max(-85.0, min(85.0, wp["lat"] + sign * step_deg))
                    elif ed_row == 8:
                        wp["lon"] = max(-180.0, min(180.0, wp["lon"] + sign * step_deg))
                    save_draft()

            elif editor_mode == "survey":
                if BTN_UP in jp:
                    survey_row = (survey_row - 1) % 7
                elif BTN_DOWN in jp:
                    survey_row = (survey_row + 1) % 7
                elif BTN_B in jp:
                    editor_mode = None
                elif BTN_LEFT in jp or BTN_RIGHT in jp:
                    sgn = -1 if BTN_LEFT in jp else 1
                    if survey_row == 0:
                        survey_cfg["alt"] = max(5.0, round(survey_cfg["alt"] + sgn * 5.0, 1))
                    elif survey_row == 1:
                        survey_cfg["spacing"] = max(5.0, round(survey_cfg["spacing"] + sgn * 5.0, 1))
                    elif survey_row == 2:
                        survey_cfg["angle"] = round((survey_cfg["angle"] + sgn * 15.0) % 360.0, 1)
                    elif survey_row == 3:
                        survey_cfg["overshoot"] = max(0.0, round(survey_cfg["overshoot"] + sgn * 5.0, 1))
                    elif survey_row == 4:
                        survey_cfg["cam_trigg"] = max(0.0, round(survey_cfg["cam_trigg"] + sgn * 5.0, 1))
                    elif survey_row == 5:
                        survey_cfg["replace"] = not survey_cfg.get("replace", True)
                elif BTN_A in jp or BTN_START in jp:
                    if survey_row == 0:
                        def _set_salt(v: float) -> None:
                            survey_cfg["alt"] = max(1.0, min(2000.0, round(v, 2)))
                        open_numpad("Survey Alt (m)", survey_cfg["alt"], _set_salt, decimals=2, allow_neg=False, allow_dot=True)
                    elif survey_row == 1:
                        def _set_sspc(v: float) -> None:
                            survey_cfg["spacing"] = max(2.0, min(1000.0, round(v, 2)))
                        open_numpad("Jarak Jalur (m)", survey_cfg["spacing"], _set_sspc, decimals=2, allow_neg=False, allow_dot=True)
                    elif survey_row == 2:
                        def _set_sang(v: float) -> None:
                            survey_cfg["angle"] = round(v % 360.0, 2)
                        open_numpad("Sudut Grid (deg)", survey_cfg["angle"], _set_sang, decimals=2, allow_neg=True, allow_dot=True)
                    elif survey_row == 3:
                        def _set_sovr(v: float) -> None:
                            survey_cfg["overshoot"] = max(0.0, min(500.0, round(v, 2)))
                        open_numpad("Overshoot (m)", survey_cfg["overshoot"], _set_sovr, decimals=2, allow_neg=False, allow_dot=True)
                    elif survey_row == 4:
                        def _set_scam(v: float) -> None:
                            survey_cfg["cam_trigg"] = max(0.0, min(1000.0, round(v, 2)))
                        open_numpad("Cam Trigger Dist (m)", survey_cfg["cam_trigg"], _set_scam, decimals=2, allow_neg=False, allow_dot=True)
                    elif survey_row == 5:
                        survey_cfg["replace"] = not survey_cfg.get("replace", True)
                    elif survey_row == 6:
                        new_wps = generate_polygon_survey(poly_pts, survey_cfg, int(cfg.get("default_frame", 6)))
                        if not new_wps:
                            notify("Polygon terlalu kecil / tidak valid!", 4)
                        else:
                            if survey_cfg.get("replace", True):
                                plan_wps = new_wps
                                sel_wp = 0
                            else:
                                sel_wp = len(plan_wps)
                                plan_wps.extend(new_wps)
                            save_draft()
                            editor_mode = None
                            poly_mode = False
                            notify(f"Auto-WP Survey dibuat: +{len(new_wps)} WP", 6)

            elif menu_mode:
                if BTN_UP in jp:
                    menu_sel = (menu_sel - 1) % len(menu_items)
                elif BTN_DOWN in jp:
                    menu_sel = (menu_sel + 1) % len(menu_items)
                elif BTN_B in jp:
                    if menu_mode in ("plan_opts", "files", "conn"):
                        open_main_menu()
                    else:
                        menu_mode = None
                elif BTN_A in jp or BTN_START in jp:
                    choice = menu_items[menu_sel]
                    if menu_mode == "main":
                        if "FLIGHT PLAN" in choice:
                            tab = "PLAN"
                            with st.lock:
                                if not plan_wps and st.fc_wps:
                                    plan_wps = [dict(x) for x in st.fc_wps]
                                if st.has_gps:
                                    cursor_lat, cursor_lon = st.lat, st.lon
                            menu_mode = None
                        elif "FLIGHT DATA" in choice:
                            tab = "DATA"
                            menu_mode = None
                        elif "Kustomisasi" in choice:
                            fd_idx = 1
                            edit_quick = True
                            menu_mode = None
                        elif "Sumber Peta" in choice:
                            map_src = "osm" if map_src == "sat" else "sat"
                            cfg["map_source"] = map_src
                            save_config(cfg)
                            menu_mode = None
                        elif "Pre-Cache" in choice:
                            lat_c = cursor_lat if tab == "PLAN" else st.lat
                            lon_c = cursor_lon if tab == "PLAN" else st.lon
                            cnt = tiles.precache_area(map_src, lat_c, lon_c)
                            notify(f"Cache peta selesai (+{cnt} tiles)", 6)
                            menu_mode = None
                        elif "Pilih Koneksi" in choice:
                            open_conn_menu()
                        elif "Reset Posisi" in choice:
                            cursor_lat, cursor_lon = st.lat, st.lon
                            menu_mode = None
                        elif "Mode Polygon" in choice:
                            poly_mode = True
                            plan_view = "map"
                            menu_mode = None
                            notify("Mode Polygon aktif: Tekan A tambah titik, B buat Survey", 6)
                        elif "Generate Auto-WP Survey" in choice:
                            menu_mode = None
                            if len(poly_pts) >= 3:
                                survey_row = 0
                                editor_mode = "survey"
                            else:
                                notify("Butuh min 3 titik polygon (tekan A)", 4)
                        elif "Kembali ke Mode WP Biasa" in choice:
                            poly_mode = False
                            menu_mode = None
                        elif "Hapus Semua Titik Polygon" in choice:
                            poly_pts = []
                            poly_sel = 0
                            notify("Titik polygon dihapus", 6)
                            menu_mode = None
                        elif "Edit WP Detail" in choice:
                            menu_mode = None
                            open_wp_editor()
                        elif "Tabel Review" in choice:
                            plan_view = "map" if plan_view == "grid" else "grid"
                            menu_mode = None
                        elif "Sisipkan WP" in choice:
                            ins_wp = make_waypoint(cursor_lat, cursor_lon, float(cfg.get("default_alt", 50.0)), 16, int(cfg.get("default_frame", 6)))
                            pos_i = sel_wp if plan_wps else 0
                            plan_wps.insert(pos_i, ins_wp)
                            sel_wp = pos_i
                            save_draft()
                            menu_mode = None
                        elif "Duplikat WP" in choice and plan_wps:
                            dup = dict(plan_wps[sel_wp])
                            plan_wps.insert(sel_wp + 1, dup)
                            sel_wp += 1
                            save_draft()
                            menu_mode = None
                        elif "Geser WP Naik" in choice and plan_wps and sel_wp > 0:
                            plan_wps[sel_wp - 1], plan_wps[sel_wp] = plan_wps[sel_wp], plan_wps[sel_wp - 1]
                            sel_wp -= 1
                            save_draft()
                            menu_mode = None
                        elif "Geser WP Turun" in choice and plan_wps and sel_wp < len(plan_wps) - 1:
                            plan_wps[sel_wp + 1], plan_wps[sel_wp] = plan_wps[sel_wp], plan_wps[sel_wp + 1]
                            sel_wp += 1
                            save_draft()
                            menu_mode = None
                        elif "Read WPs" in choice:
                            with st.lock:
                                last_fc_wps_seq = st.fc_wps_seq
                            if worker.request_read_wps():
                                pending_read_apply = True
                            menu_mode = None
                        elif "Write WPs" in choice:
                            worker.request_write_wps(plan_wps, home=(plan_home_lat, plan_home_lon, plan_home_alt))
                            menu_mode = None
                        elif "Opsi Plan" in choice:
                            open_plan_opts_menu()
                        elif "File Misi" in choice:
                            open_files_menu()
                        elif "Hapus Semua WP" in choice:
                            plan_wps = []
                            sel_wp = 0
                            save_draft()
                            notify("Semua WP dihapus (Clear Mission)", 6)
                            menu_mode = None
                        elif "Keluar" in choice:
                            running = False
                    elif menu_mode == "plan_opts":
                        if "Ketik Default Alt" in choice:
                            def _set_def_alt(v: float) -> None:
                                cfg["default_alt"] = max(1.0, min(2000.0, round(v, 2)))
                                save_config(cfg)
                                notify(f"Default Alt: {_format_edit_num(cfg['default_alt'])}m", 6)
                            open_numpad("Ketik Default Alt (m)", float(cfg.get("default_alt", 50.0)), _set_def_alt, decimals=2, allow_neg=False, allow_dot=True)
                        elif "Default Alt +10m" in choice:
                            cfg["default_alt"] = min(2000.0, float(cfg.get("default_alt", 50.0)) + 10.0)
                            save_config(cfg)
                            open_plan_opts_menu()
                            menu_sel = 1
                        elif "Default Alt -10m" in choice:
                            cfg["default_alt"] = max(5.0, float(cfg.get("default_alt", 50.0)) - 10.0)
                            save_config(cfg)
                            open_plan_opts_menu()
                            menu_sel = 2
                        elif "Default Frame" in choice:
                            fids = [f[0] for f in FRAME_OPTIONS[:3]]
                            cur_f = int(cfg.get("default_frame", 6))
                            cfg["default_frame"] = fids[(fids.index(cur_f) + 1) % len(fids)] if cur_f in fids else 6
                            save_config(cfg)
                            open_plan_opts_menu()
                            menu_sel = 3
                        elif "Terapkan Default" in choice:
                            dalt = float(cfg.get("default_alt", 50.0))
                            dfrm = int(cfg.get("default_frame", 6))
                            for w in plan_wps:
                                if cmd_meta(w["cmd"])[4]:
                                    w["alt"] = dalt
                                    w["frame"] = dfrm
                            save_draft()
                            notify(f"Semua WP Nav diset {int(dalt)}m", 6)
                            menu_mode = None
                        elif "Wahana Offline" in choice:
                            vorder = ["V", "P", "C", "R"]
                            cur_v = cfg.get("offline_vehicle", "V")
                            nxt_v = vorder[(vorder.index(cur_v) + 1) % len(vorder)] if cur_v in vorder else "V"
                            cfg["offline_vehicle"] = nxt_v
                            with st.lock:
                                if not st.connected:
                                    st.vehicle_class = nxt_v
                            save_config(cfg)
                            open_plan_opts_menu()
                            menu_sel = 5
                        elif "Set Planned Home" in choice:
                            plan_home_lat, plan_home_lon = cursor_lat, cursor_lon
                            save_draft()
                            notify(f"Planned Home: {plan_home_lat:.5f}, {plan_home_lon:.5f}", 6)
                            menu_mode = None
                        elif "Center Peta" in choice:
                            cursor_lat = st.lat if (st.connected or st.has_gps) else plan_home_lat
                            cursor_lon = st.lon if (st.connected or st.has_gps) else plan_home_lon
                            menu_mode = None
                    elif menu_mode == "files":
                        if menu_sel == 0:
                            fname = time.strftime("mission_%Y%m%d_%H%M%S.waypoints")
                            save_waypoints_file(os.path.join(MISSIONS_DIR, fname), plan_wps, plan_home_lat, plan_home_lon, plan_home_alt)
                            notify(f"Disimpan: {fname}", 6)
                            menu_mode = None
                        elif menu_sel == 1:
                            save_draft()
                            notify(f"Draft utama disimpan ({len(plan_wps)} WP)", 6)
                            menu_mode = None
                        else:
                            fidx = menu_sel - 2
                            if 0 <= fidx < len(file_entries):
                                p = os.path.join(MISSIONS_DIR, file_entries[fidx])
                                wps_l, hl, hlo, ha = load_waypoints_file(p)
                                plan_wps = wps_l
                                sel_wp = 0
                                if hl is not None and (abs(hl) > 1e-4 or abs(hlo) > 1e-4):
                                    plan_home_lat, plan_home_lon, plan_home_alt = hl, hlo, ha
                                fp = next((w for w in plan_wps if cmd_meta(w["cmd"])[4] and (abs(w["lat"]) > 1e-4 or abs(w["lon"]) > 1e-4)), None)
                                if fp:
                                    cursor_lat, cursor_lon = fp["lat"], fp["lon"]
                                save_draft()
                                notify(f"Dimuat {len(plan_wps)} WP dari {file_entries[fidx]}", 6)
                                menu_mode = None
                    elif menu_mode == "conn":
                        if menu_sel == 0:
                            cfg["conn_mode"] = "udp"
                        elif menu_sel == 1:
                            cfg["conn_mode"] = "tcp"
                        elif menu_sel == 2:
                            cfg["conn_mode"] = "demo"
                        elif menu_sel == 3:
                            cfg["conn_mode"] = "usb"
                        else:
                            bt_idx = menu_sel - 4
                            if 0 <= bt_idx < len(bt_devs):
                                cfg["conn_mode"] = "bt"
                                cfg["bt_mac"] = bt_devs[bt_idx][0]
                        save_config(cfg)
                        worker.start(cfg["conn_mode"])
                        menu_mode = None
            else:
                if BTN_START in jp:
                    open_main_menu()
                elif BTN_Y in jp and not edit_quick:
                    tab = "PLAN" if tab == "DATA" else "DATA"
                    if tab == "PLAN":
                        if st.has_gps:
                            cursor_lat, cursor_lon = st.lat, st.lon
                            plan_home_lat, plan_home_lon = st.home_lat, st.home_lon
                        if not plan_wps and st.fc_wps:
                            plan_wps = [dict(x) for x in st.fc_wps]
                elif tab == "DATA":
                    if BTN_SELECT in jp:
                        if fd_idx != 1:
                            fd_idx = 1
                            edit_quick = True
                        else:
                            edit_quick = not edit_quick
                            if not edit_quick:
                                save_config(cfg)
                    elif edit_quick:
                        if BTN_LEFT in jp:
                            quick_slot = (quick_slot - 1) % 6
                        elif BTN_RIGHT in jp:
                            quick_slot = (quick_slot + 1) % 6
                        elif BTN_UP in jp or BTN_DOWN in jp:
                            keys = [k for k, _, _, _ in QUICK_FIELDS]
                            cur = cfg["quick_slots"][quick_slot]
                            step = -1 if BTN_UP in jp else 1
                            cfg["quick_slots"][quick_slot] = keys[(keys.index(cur) + step) % len(keys)]
                        elif BTN_A in jp or BTN_B in jp:
                            edit_quick = False
                            save_config(cfg)
                    else:
                        if BTN_L1 in jp:
                            fd_idx = (fd_idx - 1) % len(fd_views)
                        elif BTN_R1 in jp:
                            fd_idx = (fd_idx + 1) % len(fd_views)
                        elif BTN_L2 in jp:
                            zoom = max(12, zoom - 1)
                            cfg["map_zoom"] = zoom
                        elif BTN_R2 in jp:
                            zoom = min(18, zoom + 1)
                            cfg["map_zoom"] = zoom
                else:  # tab == "PLAN"
                    if BTN_SELECT in jp:
                        plan_view = "grid" if plan_view == "map" else "map"
                    elif plan_view == "grid":
                        if BTN_UP in jp and plan_wps:
                            sel_wp = (sel_wp - 1) % len(plan_wps)
                        elif BTN_DOWN in jp and plan_wps:
                            sel_wp = (sel_wp + 1) % len(plan_wps)
                        elif BTN_A in jp and plan_wps:
                            open_wp_editor()
                        elif BTN_B in jp:
                            plan_view = "map"
                        elif BTN_L1 in jp and plan_wps and sel_wp > 0:
                            plan_wps[sel_wp - 1], plan_wps[sel_wp] = plan_wps[sel_wp], plan_wps[sel_wp - 1]
                            sel_wp -= 1
                            save_draft()
                        elif BTN_R1 in jp and plan_wps and sel_wp < len(plan_wps) - 1:
                            plan_wps[sel_wp + 1], plan_wps[sel_wp] = plan_wps[sel_wp], plan_wps[sel_wp + 1]
                            sel_wp += 1
                            save_draft()
                        elif BTN_L2 in jp and plan_wps:
                            plan_wps[sel_wp]["alt"] = max(0.0, plan_wps[sel_wp]["alt"] - 10.0)
                            save_draft()
                        elif BTN_R2 in jp and plan_wps:
                            plan_wps[sel_wp]["alt"] += 10.0
                            save_draft()
                        elif BTN_X in jp and plan_wps:
                            plan_wps.pop(sel_wp)
                            sel_wp = max(0, min(sel_wp, len(plan_wps) - 1))
                            save_draft()
                    else:  # plan_view == "map"
                        fx, fy = deg2num(cursor_lat, cursor_lon, zoom)
                        moved = False
                        if BTN_LEFT in held:
                            fx -= 0.035
                            moved = True
                        if BTN_RIGHT in held:
                            fx += 0.035
                            moved = True
                        if BTN_UP in held:
                            fy -= 0.035
                            moved = True
                        if BTN_DOWN in held:
                            fy += 0.035
                            moved = True
                        if moved:
                            cursor_lat, cursor_lon = num2deg(fx, fy, zoom)

                        if BTN_L2 in jp:
                            zoom = max(12, zoom - 1)
                        elif BTN_R2 in jp:
                            zoom = min(18, zoom + 1)
                        elif poly_mode:
                            if BTN_A in jp:
                                poly_pts.append((cursor_lat, cursor_lon))
                                poly_sel = len(poly_pts) - 1
                            elif BTN_B in jp:
                                if len(poly_pts) >= 3:
                                    survey_row = 0
                                    editor_mode = "survey"
                                else:
                                    notify("Butuh min 3 titik polygon (tekan A)", 4)
                            elif BTN_X in jp and poly_pts:
                                poly_pts.pop(poly_sel)
                                poly_sel = max(0, min(poly_sel, len(poly_pts) - 1))
                            elif BTN_L1 in jp and poly_pts:
                                poly_sel = (poly_sel - 1) % len(poly_pts)
                            elif BTN_R1 in jp and poly_pts:
                                poly_sel = (poly_sel + 1) % len(poly_pts)
                        elif BTN_A in jp:
                            plan_wps.append(
                                make_waypoint(
                                    cursor_lat,
                                    cursor_lon,
                                    float(cfg.get("default_alt", 50.0)),
                                    16,
                                    int(cfg.get("default_frame", 6)),
                                )
                            )
                            sel_wp = len(plan_wps) - 1
                            save_draft()
                        elif BTN_B in jp and plan_wps:
                            open_wp_editor()
                        elif BTN_X in jp and plan_wps:
                            plan_wps.pop(sel_wp)
                            sel_wp = max(0, min(sel_wp, len(plan_wps) - 1))
                            save_draft()
                        elif BTN_L1 in jp and plan_wps:
                            sel_wp = (sel_wp - 1) % len(plan_wps)
                        elif BTN_R1 in jp and plan_wps:
                            sel_wp = (sel_wp + 1) % len(plan_wps)

            # Render frame
            screen.fill((14, 18, 26))
            fd_view = fd_views[fd_idx]
            draw_topbar(screen, st, tab, fd_view, fonts)

            if tab == "DATA":
                left = pygame.Rect(0, 24, 256, SCREEN_H - 42)
                right = pygame.Rect(256, 24, 256, SCREEN_H - 42)
                full = pygame.Rect(0, 24, SCREEN_W, SCREEN_H - 42)
                if fd_view == "HUD+MAP":
                    draw_hud(screen, left, st, fonts)
                    draw_map(screen, right, tiles, map_src, st.lat, st.lon, zoom, st, st.fc_wps, -1, False, fonts)
                elif fd_view == "HUD+QUICK":
                    draw_hud(screen, left, st, fonts)
                    draw_quick_grid(screen, right, st, cfg["quick_slots"], edit_quick, quick_slot, fonts)
                elif fd_view == "HUD+MSG":
                    draw_hud(screen, left, st, fonts)
                    draw_messages_panel(screen, right, st, fonts)
                else:
                    draw_map(screen, full, tiles, map_src, st.lat, st.lon, zoom, st, st.fc_wps, -1, False, fonts)

                hint = (
                    "EDIT QUICK: L/R=Slot  U/D=GantiData  A/SEL=Simpan"
                    if edit_quick
                    else "L1/R1:View  L2/R2:Zoom  Y:Plan  SEL:EditQuick  START:Menu"
                )
            elif plan_view == "grid":
                draw_mission_grid(screen, plan_wps, sel_wp, plan_home_lat, plan_home_lon, plan_home_alt, st, cfg, fonts)
                hint = "U/D:Pilih  A:EditDetail  L1/R1:Urutan  L2/R2:Alt  SEL:Peta  START:Menu"
            else:
                mrect = pygame.Rect(0, 24, 344, SCREEN_H - 42)
                lrect = pygame.Rect(344, 24, SCREEN_W - 344, SCREEN_H - 42)
                draw_map(
                    screen, mrect, tiles, map_src, cursor_lat, cursor_lon, zoom,
                    st, plan_wps, sel_wp, True, fonts, planned_home=(plan_home_lat, plan_home_lon),
                    poly_pts=poly_pts, poly_sel=(poly_sel if poly_mode else -1),
                )
                pygame.draw.rect(screen, (20, 26, 36), lrect)
                pygame.draw.rect(screen, (71, 85, 105), lrect, 1)
                if poly_mode:
                    screen.blit(fonts["sm"].render(f"POLY SURVEY ({len(poly_pts)})", True, (34, 211, 238)), (352, 29))
                    est_cnt = len(generate_polygon_survey(poly_pts, survey_cfg, int(cfg.get("default_frame", 6)))) if len(poly_pts) >= 3 else 0
                    screen.blit(fonts["xs"].render(f"Est Auto-WP: {est_cnt} WP", True, (74, 222, 128) if est_cnt else (148, 163, 184)), (352, 45))
                    screen.blit(fonts["xs"].render(f"{cursor_lat:.5f},{cursor_lon:.4f}", True, (148, 163, 184)), (352, 58))
                    p_start = max(0, min(poly_sel - 3, max(0, len(poly_pts) - 8)))
                    for k, (plat, plon) in enumerate(poly_pts[p_start:p_start + 8]):
                        idx = p_start + k
                        y = 75 + k * 19
                        is_ps = idx == poly_sel
                        if is_ps:
                            pygame.draw.rect(screen, (24, 52, 118), (348, y - 2, 160, 17))
                            pygame.draw.rect(screen, (250, 204, 21), (348, y - 2, 160, 17), 1)
                        screen.blit(fonts["xs"].render(f"P{idx+1} {plat:.4f},{plon:.4f}", True, (254, 240, 138) if is_ps else (255, 255, 255)), (352, y))
                    screen.blit(fonts["xs"].render("A:+Titik  X:Hapus  B:Survey", True, (250, 204, 21)), (352, 234))
                    screen.blit(fonts["xs"].render("START:Menu  SEL:Tabel", True, (148, 163, 184)), (352, 249))
                    hint = "POLY: D-Pad:Peta  A:+Titik  X:Hapus  L1/R1:Pilih  B:Survey  START:Menu"
                else:
                    v_lbl = VEHICLE_LABELS.get(st.vehicle_class, "PLANE")
                    legs, total_m = compute_leg_stats(plan_wps, plan_home_lat, plan_home_lon, plan_home_alt)
                    screen.blit(fonts["sm"].render(f"WP({len(plan_wps)}) {v_lbl}", True, (250, 204, 21)), (352, 29))
                    screen.blit(fonts["xs"].render(f"Tot:{total_m:.0f}m Def:{int(cfg.get('default_alt', 50))}m", True, (186, 230, 253)), (352, 45))
                    screen.blit(fonts["xs"].render(f"{cursor_lat:.5f},{cursor_lon:.4f}", True, (148, 163, 184)), (352, 58))
                    wp_start = max(0, min(sel_wp - 3, max(0, len(plan_wps) - 8)))
                    for k, wp in enumerate(plan_wps[wp_start:wp_start + 8]):
                        idx = wp_start + k
                        y = 75 + k * 19
                        meta = cmd_meta(wp["cmd"])
                        val_txt = f"{int(wp['alt'])}m" if meta[4] else f"P1:{wp['p1']:.0f}"
                        is_s = idx == sel_wp
                        if is_s:
                            pygame.draw.rect(screen, (30, 58, 138), (348, y - 2, 160, 17))
                        screen.blit(fonts["xs"].render(f"#{idx+1} {meta[1][:8]} {val_txt}", True, (255, 255, 255)), (352, y))
                    if plan_wps and 0 <= sel_wp < len(plan_wps):
                        swp = plan_wps[sel_wp]
                        flbl = next((lbl.split()[0] for fid, lbl in FRAME_OPTIONS if fid == swp.get("frame", 6)), f"F{swp.get('frame', 6)}")
                        if legs[sel_wp] is not None:
                            d_s = f"{int(round(legs[sel_wp][0]))}m"
                            a_s = f"{legs[sel_wp][2]:+.1f}d"
                            info_line = f"{flbl} D:{d_s} A:{a_s}"
                        else:
                            info_line = f"{flbl} DO P1:{swp['p1']:.0f}"
                        screen.blit(fonts["xs"].render(info_line[:24], True, (186, 230, 253)), (352, 234))
                        screen.blit(fonts["xs"].render("B:Detail  SEL:Tabel", True, (250, 204, 21)), (352, 249))
                    else:
                        screen.blit(fonts["xs"].render("A:+WP  SEL:Tabel", True, (250, 204, 21)), (352, 249))
                    hint = "D-Pad:Peta  A:+WP  B:Detail  SEL:Tabel  X:Del  START:Menu"

            if editor_mode == "wp_edit" and plan_wps:
                draw_wp_editor(screen, plan_wps[sel_wp], sel_wp, ed_row, ed_step_idx, st.vehicle_class, fonts)
                hint = "U/D:Baris  L/R:Ubah  A:Cmd/Ketik  L1/R1:Step  X:Nol  B:Tutup"
            elif editor_mode == "cmd_pick" and plan_wps:
                fmode = PICKER_FILTERS[pick_filter_idx]
                cmds = get_filtered_commands(fmode, st.vehicle_class)
                draw_cmd_picker(screen, cmds, pick_sel, fmode, st.vehicle_class, pick_custom_id, fonts)
                hint = "U/D:Cmd  L1/R1:FilterWahana  Y:KetikID  A:Pakai  B:Batal"
            elif editor_mode == "survey":
                est_wps = len(generate_polygon_survey(poly_pts, survey_cfg, int(cfg.get("default_frame", 6))))
                draw_survey_dialog(screen, survey_cfg, len(poly_pts), survey_row, est_wps, fonts)
                hint = "U/D:Baris  L/R:Ubah  A:Numpad/Generate  B:Tutup"
            elif editor_mode == "numpad":
                if numpad.get("ret_mode") == "wp_edit" and plan_wps:
                    draw_wp_editor(screen, plan_wps[sel_wp], sel_wp, ed_row, ed_step_idx, st.vehicle_class, fonts)
                elif numpad.get("ret_mode") == "cmd_pick" and plan_wps:
                    fmode = PICKER_FILTERS[pick_filter_idx]
                    cmds = get_filtered_commands(fmode, st.vehicle_class)
                    draw_cmd_picker(screen, cmds, pick_sel, fmode, st.vehicle_class, pick_custom_id, fonts)
                elif numpad.get("ret_mode") == "survey":
                    est_wps = len(generate_polygon_survey(poly_pts, survey_cfg, int(cfg.get("default_frame", 6))))
                    draw_survey_dialog(screen, survey_cfg, len(poly_pts), survey_row, est_wps, fonts)
                draw_numpad(screen, numpad["title"], numpad["buf"], numpad["r"], numpad["c"], numpad["fresh"], fonts)
                hint = "D-Pad:Pilih  A:Tekan  X:Hapus  Y:OK  B:Batal"

            if time.time() < toast_until and toast_text and not editor_mode and not menu_mode:
                tbg = (127, 29, 29) if toast_sev <= 3 else (113, 63, 18) if toast_sev == 4 else (20, 83, 45)
                pygame.draw.rect(screen, tbg, (8, SCREEN_H - 36, SCREEN_W - 16, 16))
                screen.blit(fonts["xs"].render(toast_text[:68], True, (255, 255, 255)), (12, SCREEN_H - 34))

            draw_footer(screen, hint, fonts)
            if menu_mode:
                m_titles = {
                    "main": "MENU POCKETGCS",
                    "conn": "PILIH KONEKSI TELEMETRI",
                    "plan_opts": "OPSI FLIGHT PLAN",
                    "files": "FILE MISI (.WAYPOINTS)",
                }
                draw_menu_overlay(screen, m_titles.get(menu_mode, "MENU"), menu_items, menu_sel, fonts)

            pygame.display.flip()
            clock.tick(15)
    finally:
        cfg["last_lat"] = st.lat if (st.connected or st.has_gps) else cursor_lat
        cfg["last_lon"] = st.lon if (st.connected or st.has_gps) else cursor_lon
        save_config(cfg)
        save_draft()
        worker.stop()
        ev.close()
        pygame.quit()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="PocketGCS MAVLink Ground Station")
    parser.add_argument("--self-test", action="store_true", help="Render offscreen verification frames and exit")
    args = parser.parse_args()
    if args.self_test:
        return run_self_test()
    return run_interactive()


if __name__ == "__main__":
    raise SystemExit(main())
