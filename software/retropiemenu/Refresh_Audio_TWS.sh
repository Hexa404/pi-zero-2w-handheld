#!/usr/bin/env bash
# Refresh audio routing (Bluetooth TWS <-> Internal Mono Speaker) and show status

sudo /usr/local/bin/bt-audio-switch.sh 0

if grep -q "type bluealsa" /etc/asound.conf 2>/dev/null; then
    MAC=$(grep -oE '([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}' /etc/asound.conf | head -n 1)
    dialog --msgbox "Audio Aktif: TWS BLUETOOTH\nPerangkat: ${MAC}\n\nSpeaker internal otomatis dimatikan." 8 44
else
    dialog --msgbox "Audio Aktif: SPEAKER INTERNAL (MONO)\n\nBelum ada TWS Bluetooth yang terhubung." 8 44
fi
