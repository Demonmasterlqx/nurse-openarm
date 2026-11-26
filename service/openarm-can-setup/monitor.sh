#!/usr/bin/env bash
set -eu

interval=$1
shift
while true; do
    for port in "$@"; do
        dev=/sys/class/net/$port
        # A USB interface may disappear between reads.
        if ! {
            read -r type < "$dev/type" &&
            read -r flags < "$dev/flags" &&
            read -r state < "$dev/operstate"
        } 2>/dev/null; then
            continue
        fi
        # ARPHRD_CAN = 280. An interface with IFF_UP (bit 0) may report UNKNOWN.
        [[ $type == 280 ]] || continue
        if (( flags & 1 )) && [[ $state != down ]]; then
            continue
        fi

        if ip link set dev "$port" down &&
            ip link set dev "$port" type can bitrate 1000000 dbitrate 5000000 fd on &&
            ip link set dev "$port" up; then
            printf '%s 已恢复，CAN FD 仲裁速率 1 Mbps，数据速率 5 Mbps。\n' "$port"
        fi
    done
    sleep "$interval"
done
