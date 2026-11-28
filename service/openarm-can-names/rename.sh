#!/usr/bin/env bash
# Give each gs_usb CAN adapter a fixed interface name by USB serial number.
# Arguments: SERIAL=NAME ...
set -euo pipefail

export LC_ALL=C
net_dir=/sys/class/net
declare -A serials names

validate() {
    local pair serial name
    for pair in "$@"; do
        if [[ ! $pair =~ ^([[:alnum:]]+)=([[:alnum:]_][[:alnum:]_.-]{0,14})$ ]]; then
            printf '无效的 CAN 映射：%s\n' "$pair" >&2
            return 2
        fi
        serial=${BASH_REMATCH[1]} name=${BASH_REMATCH[2]}
        if [[ -v serials[$serial] || -v names[$name] ]]; then
            printf '重复的序列号或接口名：%s\n' "$pair" >&2
            return 2
        fi
        serials[$serial]=$name names[$name]=$serial
    done
}

serial_of() {
    local dev=$net_dir/$1
    [[ -r $dev/type && $(<"$dev/type") == 280 && -r $dev/device/../serial ]] || return 1
    cat "$dev/device/../serial"
}

iface_of() {
    local net value
    for net in "$net_dir"/*; do
        if value=$(serial_of "${net##*/}") && [[ $value == "$1" ]]; then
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

apply_names() {
    local name serial current occupant tmp index=0
    for name in "${!names[@]}"; do
        if [[ -e $net_dir/$name ]]; then
            if ! occupant=$(serial_of "$name") || [[ ! -v serials[$occupant] ]]; then
                printf '%s 已被映射外设备占用（序列号 %s），需要 %s\n' "$name" "${occupant:-unknown}" "${names[$name]}" >&2
                return 1
            fi
        fi
    done
    for serial in "${!serials[@]}"; do
        name=${serials[$serial]}
        current=$(iface_of "$serial")
        if [[ -z $current ]]; then
            printf '%s 未连接，跳过 %s。\n' "$serial" "$name"
            continue
        fi
        [[ $current == "$name" ]] && continue
        if [[ -e $net_dir/$name ]]; then
            while true; do
                printf -v tmp 'oa%08x' "$index"
                ((index+=1))
                [[ ! -e $net_dir/$tmp && ! -v names[$tmp] ]] && break
            done
            rename "$name" "$tmp"
        fi
        rename "$current" "$name"
        printf '%s：%s → %s。\n' "$serial" "$current" "$name"
    done
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    if [[ ${1:-} == --check ]]; then
        shift
        validate "$@"
        exit
    fi
    validate "$@"
    exec 9>/run/openarm-can-names.lock
    flock 9
    # Adapters plugged in together enumerate one after another.
    sleep 1
    apply_names
fi
