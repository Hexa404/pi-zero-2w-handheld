#!/usr/bin/env bash
# Safe, idempotent one-command installer for PocketGCS & Pi Zero 2 W Handheld Scripts
# Usage:
#   bash install.sh                       # Install missing deps + build PocketGCS + install scripts
#   bash install.sh --deps-only           # Check/install missing OS deps & Rust only
#   bash install.sh --with-hardware-config # Also enable PWM idle-mute systemd & merge missing /boot/config.txt overlays

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REQ_FILE="$SCRIPT_DIR/requirements-os.txt"

DEPS_ONLY=0
WITH_HW=0

for arg in "$@"; do
    case "$arg" in
        --deps-only)            DEPS_ONLY=1 ;;
        --with-hardware-config) WITH_HW=1 ;;
        -h|--help)
            sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *)
            echo "[ERROR] Unknown option: $arg" >&2
            exit 1
            ;;
    esac
done

echo "=== Pi Zero 2 W Handheld & PocketGCS Installer (deps_only: $DEPS_ONLY) ==="

parse_req_sections() {
    local want_sections=("$@")
    local cur=""
    while IFS= read -r line || [[ -n "$line" ]]; do
        line="${line%%#*}"
        line="$(echo "$line" | xargs)"
        [[ -z "$line" ]] && continue
        if [[ "$line" =~ ^\[(.+)\]$ ]]; then
            cur="${BASH_REMATCH[1]}"
            continue
        fi
        for s in "${want_sections[@]}"; do
            if [[ "$cur" == "$s" ]]; then
                echo "$line"
                break
            fi
        done
    done < "$REQ_FILE"
}

install_missing_apt_pkgs() {
    if ! command -v dpkg >/dev/null 2>&1 || ! command -v apt-get >/dev/null 2>&1; then
        echo "[SKIP] Non-Debian OS; install dependencies from requirements-os.txt manually."
        return 0
    fi
    local missing=()
    local pkg
    for pkg in "$@"; do
        if dpkg -s "$pkg" >/dev/null 2>&1; then
            echo "[OK]   OS package already installed: $pkg (skipping)"
        else
            missing+=("$pkg")
        fi
    done
    if [[ ${#missing[@]} -eq 0 ]]; then
        echo "[OK]   All required OS packages are already present."
        return 0
    fi
    echo "[INFO] Installing missing OS packages (no existing packages upgraded): ${missing[*]}"
    sudo apt-get update -qq
    sudo apt-get install -y --no-install-recommends "${missing[@]}"
}

ensure_rust_toolchain() {
    if [[ -f "$HOME/.cargo/env" ]]; then
        # shellcheck disable=SC1090
        source "$HOME/.cargo/env"
    fi
    if command -v cargo >/dev/null 2>&1 && command -v rustc >/dev/null 2>&1; then
        echo "[OK]   Rust toolchain already installed: $(rustc --version) (skipping)"
        return 0
    fi
    echo "[INFO] Installing Rust toolchain via rustup (non-destructive user install)..."
    curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --no-modify-path
    # shellcheck disable=SC1090
    source "$HOME/.cargo/env"
    echo "[OK]   Installed: $(rustc --version)"
}

mapfile -t PKGS < <(parse_req_sections "linux-build" "raspi-runtime")
install_missing_apt_pkgs "${PKGS[@]}"
ensure_rust_toolchain

if [[ "$DEPS_ONLY" -eq 1 ]]; then
    echo "=== Dependencies ready (--deps-only complete; skipped build & setup) ==="
    exit 0
fi

# 1. Build & deploy PocketGCS (Rust)
GCS_DIR="$SCRIPT_DIR/software/pocketgcs-rs"
cd "$GCS_DIR"
echo "[INFO] Building pocket_gcs (release)..."
cargo build --release

BIN_SRC="$GCS_DIR/target/release/pocket_gcs"
if [[ ! -f "$BIN_SRC" ]]; then
    BIN_SRC="$(cargo metadata --format-version 1 --no-deps | python3 -c 'import sys,json; print(json.load(sys.stdin)["target_directory"])')/release/pocket_gcs"
fi

sudo mkdir -p /opt/pocketgcs
if [[ -f /opt/pocketgcs/pocket_gcs ]]; then
    sudo cp -a /opt/pocketgcs/pocket_gcs "/opt/pocketgcs/pocket_gcs.bak.$(date +%Y%m%d_%H%M%S)"
fi
sudo cp "$BIN_SRC" /opt/pocketgcs/pocket_gcs
sudo chmod +x /opt/pocketgcs/pocket_gcs
if [[ -d "$GCS_DIR/assets" ]]; then
    sudo cp -r "$GCS_DIR/assets" /opt/pocketgcs/
fi
sudo chown -R "$(id -un):$(id -gn)" /opt/pocketgcs
echo "[OK]   Installed /opt/pocketgcs/pocket_gcs"

# 2. Install RetroPie Ports launcher (without overwriting customized user launcher if present)
if [[ -d "$HOME/RetroPie/roms/ports" ]]; then
    PORT_SH="$HOME/RetroPie/roms/ports/PocketGCS.sh"
    if [[ ! -f "$PORT_SH" ]]; then
        cat > "$PORT_SH" <<'EOF'
#!/bin/bash
if [[ ! -e /dev/rfcomm0 ]] && [[ -s /home/pi/.cache/bt_telemetry_mac ]]; then
    read -r BT_MAC BT_CH < /home/pi/.cache/bt_telemetry_mac
    [[ -z "$BT_CH" ]] && BT_CH="1"
    if [[ -n "$BT_MAC" ]]; then
        sudo /usr/sbin/rfkill unblock bluetooth >/dev/null 2>&1 || true
        sudo systemctl start bluetooth >/dev/null 2>&1 || true
        sudo /usr/bin/rfcomm bind 0 "$BT_MAC" "$BT_CH" >/dev/null 2>&1 || true
    fi
fi
sudo /opt/pocketgcs/pocket_gcs
sudo chown -R pi:pi /home/pi/.cache/pocketgcs 2>/dev/null || true
EOF
        chmod +x "$PORT_SH"
        echo "[OK]   Created $PORT_SH"
    else
        echo "[OK]   $PORT_SH already exists (skipping)"
    fi
fi

# 3. Install helper scripts cleanly
sudo install -m 755 "$SCRIPT_DIR/software/scripts/bt-audio-switch.sh" /usr/local/bin/bt-audio-switch.sh
sudo install -m 755 "$SCRIPT_DIR/software/scripts/bt-osk.py" /usr/local/bin/bt-osk.py

if [[ -d "$HOME/RetroPie/retropiemenu" ]]; then
    for s in Toggle_Bluetooth.sh Toggle_WiFi.sh Refresh_Audio_TWS.sh; do
        src="$SCRIPT_DIR/software/retropiemenu/$s"
        dst="$HOME/RetroPie/retropiemenu/$s"
        if [[ -f "$src" ]]; then
            if [[ -f "$dst" ]] && cmp -s "$src" "$dst"; then
                echo "[OK]   $dst already up to date (skipping)"
            else
                [[ -f "$dst" ]] && cp -a "$dst" "${dst}.bak.$(date +%Y%m%d_%H%M%S)"
                install -m 755 "$src" "$dst"
                echo "[OK]   Installed $dst"
            fi
        fi
    done
fi

# 4. Optional hardware setup (PWM idle-mute + /boot/config.txt)
if [[ "$WITH_HW" -eq 1 ]]; then
    if [[ -f "$SCRIPT_DIR/software/scripts/pwm_idle_mute.c" ]]; then
        gcc -O2 "$SCRIPT_DIR/software/scripts/pwm_idle_mute.c" -o /tmp/pwm_idle_mute
        sudo install -m 755 /tmp/pwm_idle_mute /usr/local/bin/pwm_idle_mute
        rm -f /tmp/pwm_idle_mute
        sudo cp "$SCRIPT_DIR/software/systemd/pwm-idle-mute.service" /etc/systemd/system/pwm-idle-mute.service
        sudo systemctl daemon-reload
        sudo systemctl enable --now pwm-idle-mute.service
        echo "[OK]   Installed & started pwm-idle-mute.service"
    fi
    if [[ -f /boot/config.txt ]]; then
        sudo cp -a /boot/config.txt "/boot/config.txt.bak.$(date +%Y%m%d_%H%M%S)"
        echo "[INFO] Backup saved before checking /boot/config.txt."
        if ! grep -q "HEXADECK_HANDHELD_HW" /boot/config.txt; then
            echo "[INFO] Review $SCRIPT_DIR/software/config/config.txt to merge hardware GPIO/composite lines safely for your wiring."
        fi
    fi
fi

echo "=== PocketGCS & Handheld Setup complete! ==="
