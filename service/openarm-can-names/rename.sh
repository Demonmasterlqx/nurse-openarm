#!/usr/bin/env bash
# Give each gs_usb CAN adapter a fixed interface name by USB serial number.
# Arguments: SERIAL=NAME ...
set -euo pipefail

exec 9>/run/openarm-can-names.lock
flock 9

serial_of() {
    local dev
    dev=$(readlink -f "/sys/class/net/$1/device")
    cat "$dev/../serial"
}

iface_of() {
    local net
    for net in /sys/class/net/*; do
        [[ -e $net/device/../serial ]] || continue
        if [[ $(serial_of "${net##*/}") == "$1" ]]; then
            printf '%s\n' "${net##*/}"
            return
        fi
    done
}

rename() {
    # The CAN monitor may bring an interface up between the two commands.
    local try
    for try in 1 2 3 4 5; do
        ip link set dev "$1" down
        if ip link set dev "$1" name "$2" 2>/dev/null; then
            return
        fi
        sleep 0.2
    done
    ip link set dev "$1" down
    ip link set dev "$1" name "$2"
}

# Adapters plugged in together enumerate one after another.
sleep 1
for pair in "$@"; do
    serial=${pair%%=*}
    name=${pair#*=}
    current=$(iface_of "$serial")
    if [[ -z $current ]]; then
        printf '%s 未连接，跳过 %s。\n' "$serial" "$name"
        continue
    fi
    [[ $current == "$name" ]] && continue
    if [[ -e /sys/class/net/$name ]]; then
        rename "$name" "tmp$name$$"
    fi
    rename "$current" "$name"
    printf '%s：%s → %s。\n' "$serial" "$current" "$name"
done
