#!/bin/bash
# Auto-attach matching LibCrypt .sbi subchannel file for PS1 PAL discs.
# Usage:
#   psx-sync-sbi.sh [rom_path]   (or omit argument to scan ~/RetroPie/roms/psx)

set -u

SBI_DB="/opt/retropie/configs/psx/sbi_db"
PSX_DIR="/home/pi/RetroPie/roms/psx"

normalize_serial() {
    # Convert SCES_021.05 / SCES-02105 / SCES02105 -> SCES-02105
    local raw="${1^^}"
    raw="${raw//_/}"
    raw="${raw//./}"
    raw="${raw//-/}"
    if [[ "$raw" =~ ^(SCES|SLES|SCED|SLED)([0-9]{5})$ ]]; then
        echo "${BASH_REMATCH[1]}-${BASH_REMATCH[2]}"
        return 0
    fi
    return 1
}

find_serial_for_rom() {
    local rom="$1"
    local base
    base="$(basename "$rom")"

    # 1) Fast match from filename (e.g. [SCES-02105] or SCES_021.05)
    local hit
    hit=$(echo "$base" | grep -oiE '(SCES|SLES|SCED|SLED)[_-]?[0-9]{3}\.?[0-9]{2}' | head -n 1 || true)
    if [[ -n "$hit" ]]; then
        normalize_serial "$hit" && return 0
    fi

    # 2) Inspect first 2 MB of track binary (from .cue) or .bin/.img/.chd directly
    local target="$rom"
    local dir
    dir="$(dirname "$rom")"
    if [[ "${rom,,}" == *.cue ]] && [[ -f "$rom" ]]; then
        local track_name
        track_name=$(grep -iE '^\s*FILE\s+"' "$rom" | head -n 1 | sed -E 's/^\s*FILE\s+"([^"]+)".*/\1/i')
        if [[ -n "$track_name" ]] && [[ -f "$dir/$track_name" ]]; then
            target="$dir/$track_name"
        fi
    fi

    if [[ -f "$target" ]]; then
        hit=$(dd if="$target" bs=65536 count=32 2>/dev/null | grep -aoE '(SCES|SLES|SCED|SLED)[_-][0-9]{3}\.?[0-9]{2}' | head -n 1 || true)
        if [[ -n "$hit" ]]; then
            normalize_serial "$hit" && return 0
        fi
    fi
    return 1
}

sync_one() {
    local rom="$1"
    [[ -f "$rom" ]] || return 0
    local lower="${rom,,}"
    case "$lower" in
        *.cue|*.chd|*.pbp|*.m3u) ;;
        *) return 0 ;;
    esac

    local sbi_target="${rom%.*}.sbi"
    if [[ -f "$sbi_target" ]]; then
        return 0
    fi

    local serial
    serial=$(find_serial_for_rom "$rom" || true)
    if [[ -n "$serial" ]] && [[ -f "$SBI_DB/${serial}.sbi" ]]; then
        cp "$SBI_DB/${serial}.sbi" "$sbi_target"
        echo "Attached $serial.sbi -> $sbi_target"
    fi
}

if [[ $# -ge 1 ]] && [[ -n "${1:-}" ]]; then
    sync_one "$1"
else
    shopt -s nullglob
    for f in "$PSX_DIR"/*.{cue,chd,pbp,m3u,CUE,CHD,PBP,M3U}; do
        sync_one "$f"
    done
fi
