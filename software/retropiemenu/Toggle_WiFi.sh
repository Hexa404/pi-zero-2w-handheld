#!/usr/bin/env bash
# Toggle Wi-Fi radio ON/OFF without clearing saved wpa_supplicant passwords

RFKILL_BIN="/usr/sbin/rfkill"
[[ ! -x "$RFKILL_BIN" ]] && RFKILL_BIN="$(command -v rfkill || true)"

if [[ -z "$RFKILL_BIN" ]]; then
    dialog --msgbox "Error: rfkill command not found on this system." 6 48
    exit 1
fi

if sudo "$RFKILL_BIN" list wifi | grep -q "Soft blocked: yes"; then
    sudo "$RFKILL_BIN" unblock wifi
    sudo ip link set wlan0 up >/dev/null 2>&1 || true
    sudo wpa_cli -i wlan0 reconfigure >/dev/null 2>&1 || true
    dialog --msgbox "Wi-Fi Radio: ON\n\nReconnecting to your saved network automatically." 7 50
else
    sudo "$RFKILL_BIN" block wifi
    dialog --msgbox "Wi-Fi Radio: OFF (Power Save)\n\nSaved Wi-Fi passwords were kept intact." 7 48
fi
