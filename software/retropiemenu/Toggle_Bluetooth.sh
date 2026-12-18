#!/usr/bin/env bash
# Universal Bluetooth Manager: auto-connects PINless devices, pops D-Pad OSK only when PIN/password requested

RFKILL_BIN="/usr/sbin/rfkill"
[[ ! -x "$RFKILL_BIN" ]] && RFKILL_BIN="$(command -v rfkill || true)"
AGENT_SCRIPT="/home/pi/RetroPie-Setup/scriptmodules/supplementary/bluetooth/bluez-simple-agent"
OSK_BIN="/usr/local/bin/bt-osk.py"
CACHE_FILE="/home/pi/.cache/bt_telemetry_mac"

if [[ -z "$RFKILL_BIN" ]]; then
    dialog --msgbox "Error: rfkill command not found on this system." 6 48
    exit 1
fi

bt_is_on() {
    ! sudo "$RFKILL_BIN" list bluetooth | grep -q "Soft blocked: yes"
}

ensure_bt_on() {
    sudo "$RFKILL_BIN" unblock bluetooth
    sudo systemctl start bluetooth bluealsa >/dev/null 2>&1 || true
    sleep 1
    bluetoothctl power on >/dev/null 2>&1 || true
}

prompt_pin_osk() {
    local pin_tmp
    pin_tmp="$(mktemp)"
    local val=""
    if [[ -x "$OSK_BIN" ]]; then
        if python3 "$OSK_BIN" "$pin_tmp" "BLUETOOTH PASSWORD / PIN REQUIRED"; then
            val="$(cat "$pin_tmp")"
        fi
    else
        val=$(dialog --backtitle "HEXADECK Bluetooth Manager" --inputbox "Enter Bluetooth PIN / Password:" 9 50 2>&1 >/dev/tty)
    fi
    rm -f "$pin_tmp"
    echo "$val"
}

run_agent_pair() {
    local mac="$1"
    local cap="$2"
    local fifo err="" pin_val=""
    fifo="$(mktemp -u)"
    mkfifo "$fifo"
    exec 3<>"$fifo"

    while read -r line; do
        case "$line" in
            "RequestPinCode"*|"RequestPasskey"*)
                pin_val="$(prompt_pin_osk)"
                echo "$pin_val" >&3
                read -r -n 15 _ || true
                ;;
            "RequestConfirmation"*)
                echo "yes" >&3
                read -r -n 26 _ || true
                ;;
            "AuthorizeService"*)
                echo "yes" >&3
                read -r -n 31 _ || true
                ;;
            "RequestAuthorization"*)
                echo "yes" >&3
                read -r -n 21 _ || true
                ;;
            "DisplayPasskey"*|"DisplayPinCode"*)
                if [[ "$line" =~ ,\ (.+)\) ]]; then
                    dialog --infobox "Enter passkey ${BASH_REMATCH[1]} on your Bluetooth device..." 6 52
                fi
                ;;
            "Creating device failed"*)
                err="$line"
                ;;
        esac
    done < <(stdbuf -oL "$AGENT_SCRIPT" -c "$cap" hci0 "$mac" <&3)
    exec 3>&-
    rm -f "$fifo"

    [[ -z "$err" ]] && return 0
    LAST_PAIR_ERR="$err"
    return 1
}

pair_device_auto() {
    local mac="$1"
    LAST_PAIR_ERR=""
    dialog --infobox "Connecting to ${mac}...\n(A keyboard will appear automatically if a PIN/password is required)" 6 58

    if ! run_agent_pair "$mac" "KeyboardDisplay"; then
        # Automatic silent fallback for PINless legacy devices that reject KeyboardDisplay
        if ! run_agent_pair "$mac" "NoInputNoOutput"; then
            dialog --msgbox "Pairing failed:\n${LAST_PAIR_ERR}" 8 58
            return 1
        fi
    fi

    bluetoothctl trust "$mac" >/dev/null 2>&1 || true

    # Auto-bind /dev/rfcomm0 if the device advertises Bluetooth Serial Port Profile (SPP)
    local spp_ch
    spp_ch="$(sdptool search --bdaddr "$mac" SP 2>/dev/null | awk '/Channel:/ {print $2; exit}')"
    if [[ -n "$spp_ch" ]]; then
        sudo modprobe rfcomm >/dev/null 2>&1 || true
        sudo /usr/bin/rfcomm release 0 >/dev/null 2>&1 || true
        if sudo /usr/bin/rfcomm bind 0 "$mac" "$spp_ch" 2>/dev/null; then
            mkdir -p /home/pi/.cache
            echo "${mac} ${spp_ch}" > "$CACHE_FILE"
            dialog --msgbox "Connected & Serial Bound!\n\nDevice: ${mac}\nSPP Port: /dev/rfcomm0 (Channel ${spp_ch})" 9 52
            return 0
        fi
    fi

    bluetoothctl connect "$mac" >/dev/null 2>&1 || true
    dialog --msgbox "Bluetooth device paired and connected:\n${mac}" 7 50
}

bind_spp() {
    local mac="$1"
    local ch
    ch="$(sdptool search --bdaddr "$mac" SP 2>/dev/null | awk '/Channel:/ {print $2; exit}')"
    [[ -z "$ch" ]] && ch="1"
    sudo modprobe rfcomm >/dev/null 2>&1 || true
    sudo /usr/bin/rfcomm release 0 >/dev/null 2>&1 || true
    if sudo /usr/bin/rfcomm bind 0 "$mac" "$ch" 2>/dev/null; then
        mkdir -p /home/pi/.cache
        echo "${mac} ${ch}" > "$CACHE_FILE"
        dialog --msgbox "Serial SPP Port Ready!\n\nDevice: ${mac}\nPort: /dev/rfcomm0 (Channel ${ch})" 9 50
    else
        dialog --msgbox "Failed to bind /dev/rfcomm0 for ${mac}.\nEnsure the Bluetooth device is powered ON nearby." 8 54
    fi
}

while true; do
    CONN_MACS=()
    if bt_is_on; then
        RADIO_STR="ON"
        TOGGLE_LBL="Turn OFF Bluetooth Radio (Power Save)"
        while read -r _ mac _; do
            if [[ -n "$mac" ]] && bluetoothctl info "$mac" 2>/dev/null | grep -q "Connected: yes"; then
                CONN_MACS+=("$mac")
            fi
        done < <(bluetoothctl paired-devices 2>/dev/null)
        CONN_CNT="${#CONN_MACS[@]}"
    else
        RADIO_STR="OFF"
        TOGGLE_LBL="Turn ON Bluetooth Radio"
        CONN_CNT="0"
    fi

    if [[ -e /dev/rfcomm0 ]]; then
        SPP_STR="/dev/rfcomm0 Active"
    else
        SPP_STR="Not bound"
    fi

    CHOICE=$(dialog --backtitle "HEXADECK Bluetooth Manager" \
        --title "Bluetooth Manager" \
        --menu "Radio: ${RADIO_STR} | Connected: ${CONN_CNT} | Serial SPP: ${SPP_STR}" 15 64 6 \
        1 "$TOGGLE_LBL" \
        2 "Disconnect All Devices (Keep Bluetooth ON)" \
        3 "Scan & Connect New Device" \
        4 "Bind Paired Serial Device to /dev/rfcomm0" \
        5 "Exit" \
        2>&1 >/dev/tty) || break

    case "$CHOICE" in
        1)
            if bt_is_on; then
                sudo "$RFKILL_BIN" block bluetooth
                sudo /usr/local/bin/bt-audio-switch.sh 0 >/dev/null 2>&1 || true
                dialog --msgbox "Bluetooth Radio: OFF (Power Save)\n\nAudio switched back to Internal Speaker." 8 48
            else
                ensure_bt_on
                dialog --msgbox "Bluetooth Radio: ON\n\nAdapter hci0 is now active and ready." 7 48
            fi
            ;;
        2)
            if bt_is_on; then
                for mac in "${CONN_MACS[@]}"; do
                    bluetoothctl disconnect "$mac" >/dev/null 2>&1 || true
                done
                sudo /usr/local/bin/bt-audio-switch.sh 0 >/dev/null 2>&1 || true
                dialog --msgbox "All Bluetooth devices disconnected.\nRadio stays ON for new connections." 7 48
            else
                dialog --msgbox "Bluetooth Radio is already OFF." 6 40
            fi
            ;;
        3)
            ensure_bt_on
            dialog --infobox "Scanning for nearby Bluetooth devices (8s)..." 5 52
            {
                echo "scan on"
                sleep 8
                echo "scan off"
                echo "quit"
            } | bluetoothctl >/dev/null 2>&1

            OPTS=()
            while read -r _ mac name; do
                [[ -n "$mac" ]] && OPTS+=("$mac" "${name:-Unknown}")
            done < <(bluetoothctl devices 2>/dev/null)

            if [[ ${#OPTS[@]} -eq 0 ]]; then
                dialog --msgbox "No Bluetooth devices found.\nEnsure the target device is in pairing mode and try again." 7 54
                continue
            fi

            SEL_MAC=$(dialog --menu "Select Bluetooth Device" 16 64 8 "${OPTS[@]}" 2>&1 >/dev/tty) || continue
            pair_device_auto "$SEL_MAC"
            ;;
        4)
            ensure_bt_on
            OPTS=()
            while read -r _ mac name; do
                [[ -n "$mac" ]] && OPTS+=("$mac" "${name:-Unknown}")
            done < <(bluetoothctl paired-devices 2>/dev/null)

            if [[ ${#OPTS[@]} -eq 0 ]]; then
                dialog --msgbox "No paired Bluetooth devices found.\nConnect a device first using option 3." 7 54
                continue
            fi

            SEL_MAC=$(dialog --menu "Select Paired Device for /dev/rfcomm0" 15 64 8 "${OPTS[@]}" 2>&1 >/dev/tty) || continue
            bind_spp "$SEL_MAC"
            ;;
        5)
            break
            ;;
    esac
done
