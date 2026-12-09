# Pi Zero 2 W Retro Handheld & PocketGCS

Hardware, 3D-printable enclosure, RetroPie integration scripts, and **PocketGCS** (Rust MAVLink Ground Control Station) built for a Raspberry Pi Zero 2 W pocket handheld console.

## Repository Structure
- `docs/` — [Bill of Materials](docs/bill_of_materials.md) and [GPIO Pinout Mapping](docs/pinout_mapping.md).
- `hardware/` — KiCad schematic, PCB layout, and electronic hardware files.
- `enclosure/` — Parametric 3D CAD enclosure files.
- `software/pocketgcs-rs/` — Embedded Rust MAVLink Ground Control Station (`Copters`, `Plane`, `VTOL` adaptive UI, mission polygon auto-waypoint generator, virtual numeric keypad, parameter editor, audio alerts, DispmanX/fbdev output).
- `software/scripts/`, `software/config/`, `software/systemd/`, `software/ports/` — Handheld GPIO, PWM idle-mute, Bluetooth/speaker audio switcher, and RetroPie port launchers.

## Building PocketGCS
```bash
cd software/pocketgcs-rs
cargo build --release
```

## License & Attributions
- Code & Hardware Docs: [MIT License](LICENSE)
- Voice Alerts (`software/pocketgcs-rs/assets/sounds/`): Upstream audio prompts from [ArduPilot Mission Planner](https://github.com/ArduPilot/MissionPlanner) (GPLv3).
- Bundled UI Font (`DejaVuSansMono`): Under the Bitstream Vera / DejaVu Fonts License.
