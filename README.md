ehh# PocketGCS & Pi Zero 2 W Handheld — Portable ArduPilot MAVLink Ground Control Station

> **DIY Raspberry Pi Zero 2 W RetroPie pocket console + lightweight Rust MAVLink Ground Control Station (GCS).** Fly, tune ArduPilot parameters, plan polygon survey missions, and monitor telemetry in the field without carrying a laptop.

## Overview & Purpose
This repository provides the complete hardware blueprint, system scripts, and Rust software stack for a dual-purpose **Raspberry Pi Zero 2 W handheld console**—combining RetroPie retro gaming hardware integration with **PocketGCS**, a custom **portable ArduPilot MAVLink Ground Control Station** inspired by Mission Planner. Designed for small `512x288` handheld screens and D-Pad/GPIO controls, it connects over USB/UART telemetry radios (SiK, RFD900) or Wi-Fi UDP/ELRS bridges directly from Linux DispmanX / `/dev/fb0` with zero X11 desktop overhead.

## Screenshots (PocketGCS)

| VTOL / QuadPlane HUD & Map | Multicopter Adaptive HUD | Polygon Survey Generator |
| :---: | :---: | :---: |
| ![PocketGCS VTOL QuadPlane MAVLink HUD and offline map](docs/screenshots/rs_hud_map.png) | ![PocketGCS adaptive ArduCopter HUD on Raspberry Pi](docs/screenshots/rs_copter_hud.png) | ![PocketGCS Mission Planner polygon survey auto waypoint generator](docs/screenshots/rs_polygon_survey.png) |

| Mission Waypoint Grid | XML Parameter Editor | Vehicle Actions Overlay |
| :---: | :---: | :---: |
| ![PocketGCS mission planner waypoint table with distance and climb angle](docs/screenshots/rs_mission_grid.png) | ![PocketGCS full ArduPilot parameter editor with metadata search](docs/screenshots/rs_params_full.png) | ![PocketGCS arm disarm guided flight mode control overlay](docs/screenshots/rs_actions.png) |

## Supported Hardware & Telemetry Links
- **Flight Controllers:** ArduPilot firmware (`ArduCopter`, `ArduPlane`, `QuadPlane VTOL`, `Rover`) via MAVLink v1/v2.
- **Telemetry Links:** USB/UART SiK telemetry radios (`/dev/ttyUSB0`, `/dev/ttyAMA0`) and UDP/TCP telemetry streams (ELRS backpack / Wi-Fi bridge / SITL).
- **Handheld Platform:** Raspberry Pi Zero 2 W (512 MB RAM), RetroPie Ports launcher, composite TV-out (`512x288`) or HDMI, GPIO button controls, and Bluetooth TWS / PWM speaker audio.

## Key Advantages
- **Dual-Purpose Pocket Hardware:** Turns a single Raspberry Pi Zero 2 W handheld into both a retro gaming console and a field-ready UAV telemetry/mission controller (`Ports` integration).
- **Adaptive Multi-Vehicle UAV Support:** Automatically identifies connected **Multicopter**, **Fixed Wing**, **VTOL (QuadPlane)**, or **Rover** flight controllers and adapts HUD telemetry overlays, flight modes, and takeoff presets accordingly.
- **Full Field Mission & Parameter Control:** Includes an interactive offline-cached satellite/OSM map, polygon survey Auto-Waypoint grid generator, GeoFence & Rally editor, virtual D-Pad numeric keypad for exact altitude/angle/spacing values, and a full XML-backed Mission Planner parameter editor + Mission Planner voice alerts.
- **Ultra-Lightweight Rust Runtime:** Runs smoothly directly over DispmanX / `/dev/fb0` with zero heavy desktop environment (X11/Wayland) required, preserving battery life and keeping CPU temperature low on 512 MB hardware.
- **Built-in Handheld Audio & GPIO Polish:** Ships with clean `gpio-key` mappings, PWM audio idle auto-mute daemon (`pwm_idle_mute.c`) to eliminate speaker hiss, and quick Bluetooth TWS / internal speaker switching scripts.

## Repository Structure
- `docs/` — [Bill of Materials](docs/bill_of_materials.md) and [GPIO Pinout Mapping](docs/pinout_mapping.md).
- `hardware/` — [Wiring Diagram](hardware/wiring_diagram.md) and KiCad/electronic design docs.
- `enclosure/` — Parametric 3D-printable enclosure directory.
- `software/pocketgcs-rs/` — Embedded Rust MAVLink Ground Control Station (adaptive Copter / Plane / VTOL UI, polygon mission auto-WP planner, virtual numeric keypad, full parameter editor, audio alerts, DispmanX/fbdev output).
- `software/scripts/`, `software/config/`, `software/systemd/`, `software/ports/`, `software/retropiemenu/` — Handheld GPIO keys, PWM idle-mute daemon, Bluetooth/speaker audio switcher, and RetroPie port launchers.

---

## Ready-to-Use Install on Raspberry Pi (No Compiling Required)

You do **not** need Rust, compilers, or a PC to use PocketGCS on your Raspberry Pi:

- **Method 1 — 1-Command Prebuilt Installer (Recommended):**
  ```bash
  git clone https://github.com/Hexa404/pi-zero-2w-handheld.git && cd pi-zero-2w-handheld && bash install.sh
  ```
  `install.sh` checks [`requirements-os.txt`](requirements-os.txt), **skips packages you already have**, copies the prebuilt ARMv7 binary (`bin/pocket_gcs`) + `assets/` to `/opt/pocketgcs/`, and installs `PocketGCS.sh` plus the D-Pad Bluetooth/Wi-Fi utilities (`Toggle_Bluetooth.sh`, `Toggle_WiFi.sh`, `bt-osk.py`, `bt-audio-switch.sh`).
  - **Full handheld hardware setup (PWM idle-mute daemon + `/boot/config.txt` backup):** `bash install.sh --with-hardware-config`

- **Method 2 — Direct Binary Download (Standalone `pocket_gcs` Without `git`):**
  **[Download `pocket_gcs` (ARMv7 Raspberry Pi)](https://github.com/Hexa404/pi-zero-2w-handheld/raw/main/bin/pocket_gcs)** (`2.50 MB`), or fetch straight to your Pi (remember to also copy `software/pocketgcs-rs/assets/` into `/opt/pocketgcs/assets/` for icons & voice alerts):
  ```bash
  sudo mkdir -p /opt/pocketgcs && sudo curl -fSL https://github.com/Hexa404/pi-zero-2w-handheld/raw/main/bin/pocket_gcs -o /opt/pocketgcs/pocket_gcs && sudo chmod +x /opt/pocketgcs/pocket_gcs
  ```

---

## Learn & Build from Source (For Developers)

> **Raspberry Pi Zero 2 W Build Note:** Compiling Rust directly on a 512 MB Pi Zero 2 W is slow and can hit Out-Of-Memory during `LTO` linking unless swap is enabled with `CARGO_BUILD_JOBS=1`. For active development, **cross-compiling from a PC** (`armv7-unknown-linux-gnueabihf` via `cross` / `zig`) and transferring `pocket_gcs` to `/opt/pocketgcs/` is much faster.

- **One-Command Build + Deploy:** `bash install.sh --build`
- **Dependencies Only (Rust + OS packages):** `bash install.sh --deps-only`
- Optional dependencies for legacy Python scripts live in [`requirements-legacy-python.txt`](requirements-legacy-python.txt).

### Manual Build & Setup

### 1. Build PocketGCS (Rust)
**On Raspberry Pi (or cross-compile for `armv7-unknown-linux-gnueabihf`):**
```bash
cd software/pocketgcs-rs
cargo build --release
```

### 2. Deploy PocketGCS to Raspberry Pi
```bash
sudo mkdir -p /opt/pocketgcs
sudo cp target/release/pocket_gcs /opt/pocketgcs/pocket_gcs
sudo cp -r assets /opt/pocketgcs/
sudo chmod +x /opt/pocketgcs/pocket_gcs
```

Install the RetroPie **Ports** launcher so PocketGCS appears under `Ports`:
```bash
cp software/ports/PocketGCS.sh ~/RetroPie/roms/ports/
chmod +x ~/RetroPie/roms/ports/PocketGCS.sh
```

### 3. Handheld System Scripts & Audio/GPIO Config (Optional Full Handheld Setup)
1. **Hardware Config (`/boot/config.txt`):** Review `software/config/config.txt` and merge the `gpio-key`, `enable_tvout`, and `audremap,pins_18_19` lines carefully for your wiring.
2. **PWM Idle Auto-Mute (reduces speaker hiss):**
   ```bash
   gcc -O2 software/scripts/pwm_idle_mute.c -o pwm_idle_mute
   sudo cp pwm_idle_mute /usr/local/bin/
   sudo cp software/systemd/pwm-idle-mute.service /etc/systemd/system/
   sudo systemctl enable --now pwm-idle-mute.service
   ```
3. **Speaker / Bluetooth TWS Switcher:**
   ```bash
   sudo cp software/scripts/bt-audio-switch.sh /usr/local/bin/
   sudo chmod +x /usr/local/bin/bt-audio-switch.sh
   ```

---

## Personal Configuration & Privacy
No personal Wi-Fi passwords (`wpa_supplicant.conf`), SSH keys, Bluetooth MAC bindings, or flight telemetry logs are included in this repository. Each user configures their own hardware/network details locally:
- **Network & Bluetooth:** Connect your own Wi-Fi via RetroPie (`WiFi`) and pair your own Bluetooth audio/telemetry devices via `Toggle_Bluetooth.sh` (saved locally in `/home/pi/.cache/bt_telemetry_mac`).
- **PocketGCS Settings & Maps:** Stored locally in `/home/pi/.cache/pocketgcs/config.json` (set your own telemetry link/baudrate/UDP host; the default `-7.7956, 110.3695` is only a public city-center map fallback before GPS lock).
- **Hardware Pins (`software/config/config.txt`):** Review and adjust `gpio-key`, `enable_tvout`, and `audremap` overlays to match your own wiring.

## License & Attributions
- Code & Hardware Docs: [MIT License](LICENSE)
- Voice Alerts (`software/pocketgcs-rs/assets/sounds/`): Upstream audio prompts from [ArduPilot Mission Planner](https://github.com/ArduPilot/MissionPlanner) (GPLv3).
- Bundled UI Font (`DejaVuSansMono`): Under the Bitstream Vera / DejaVu Fonts License.
