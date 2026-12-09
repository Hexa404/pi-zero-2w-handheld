#!/usr/bin/env bash
# Toggle Bluetooth radio ON/OFF from RetroPie Menu using D-Pad

RFKILL_BIN="/usr/sbin/rfkill"
if [[ ! -x "$RFKILL_BIN" ]]; then
    RFKILL_BIN="$(command -v rfkill || true)"
fi

if [[ -z "$RFKILL_BIN" ]]; then
    dialog --msgbox "Perintah rfkill tidak ditemukan di sistem." 6 44
    exit 1
fi

if sudo "$RFKILL_BIN" list bluetooth | grep -q "Soft blocked: yes"; then
    sudo "$RFKILL_BIN" unblock bluetooth
    sudo systemctl start bluetooth bluealsa >/dev/null 2>&1 || true
    dialog --msgbox "Bluetooth: AKTIF\n\nGunakan menu Bluetooth / Refresh Audio TWS setelah earphone tersambung." 8 46
else
    sudo "$RFKILL_BIN" block bluetooth
    sudo /usr/local/bin/bt-audio-switch.sh 0 >/dev/null 2>&1 || true
    dialog --msgbox "Bluetooth: NONAKTIF (Hemat Daya)\n\nAudio dikembalikan ke Speaker Internal." 7 44
fi
