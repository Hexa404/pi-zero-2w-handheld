# Pi Zero 2 W Retro Handheld & PocketGCS

## Overview & Purpose
This repository provides the complete blueprint and software stack for a multi-purpose **Raspberry Pi Zero 2 W pocket handheld console**—combining RetroPie retro gaming hardware integration with **PocketGCS**, a custom Rust MAVLink Ground Control Station (GCS) engineered to fly, monitor, and plan missions for ArduPilot drones directly from a pocket-sized gamepad without needing a bulky laptop in the field.

## Screenshots (PocketGCS)

| VTOL / QuadPlane HUD & Map | Multicopter Adaptive HUD | Polygon Survey Generator |
| :---: | :---: | :---: |
| ![VTOL HUD & Map](docs/screenshots/rs_hud_map.png) | ![Copter HUD](docs/screenshots/rs_copter_hud.png) | ![Polygon Survey](docs/screenshots/rs_polygon_survey.png) |

| Mission Waypoint Grid | XML Parameter Editor | Vehicle Actions Overlay |
| :---: | :---: | :---: |
| ![Mission Grid](docs/screenshots/rs_mission_grid.png) | ![Parameter Editor](docs/screenshots/rs_params_full.png) | ![Actions Overlay](docs/screenshots/rs_actions.png) |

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

## Installation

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

## License & Attributions
- Code & Hardware Docs: [MIT License](LICENSE)
- Voice Alerts (`software/pocketgcs-rs/assets/sounds/`): Upstream audio prompts from [ArduPilot Mission Planner](https://github.com/ArduPilot/MissionPlanner) (GPLv3).
- Bundled UI Font (`DejaVuSansMono`): Under the Bitstream Vera / DejaVu Fonts License.
