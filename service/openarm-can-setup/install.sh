#!/usr/bin/env bash
set -euo pipefail

interval=1
if [[ ${1:-} == --interval ]]; then
    interval=${2:-}
    if [[ ! $interval =~ ^[1-9][0-9]*$ ]]; then
        echo '用法：install.sh [--interval 正整数秒] [CAN端口 ...]' >&2
        exit 2
    fi
    shift 2
fi
if (( $# == 0 )); then
    set -- can_left can_right
fi
for port in "$@"; do
    if [[ ! $port =~ ^[[:alnum:]_][[:alnum:]_.-]{0,14}$ ]]; then
        printf '无效的 CAN 端口名：%s\n' "$port" >&2
        exit 2
    fi
done

src=$(dirname -- "$0")
if [[ -e /etc/systemd/system/openarm-can-setup@.service ]]; then
    "$src/uninstall.sh"
fi
unit=openarm-can-setup.service
install -Dm 0755 "$src/monitor.sh" /usr/local/libexec/openarm-can-setup
install -m 0644 "$src/$unit" "/etc/systemd/system/$unit"
printf 'CHECK_INTERVAL=%s\nCAN_PORTS="%s"\n' "$interval" "$*" > /etc/default/openarm-can-setup
systemctl enable "$unit"
systemctl restart "$unit"
