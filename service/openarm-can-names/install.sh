#!/usr/bin/env bash
set -euo pipefail

if (( $# == 0 )); then
    # 右臂 can_right，左臂 can_left
    set -- 14AA044B241402B10DDBDAFE448040BB=can_right FCF3D16BD38FE455EB86E866F078A6D1=can_left
fi
src=$(dirname -- "$0")
"$src/rename.sh" --check "$@"
unit=openarm-can-names.service
install -Dm 0755 "$src/rename.sh" /usr/local/libexec/openarm-can-names
install -m 0644 "$src/$unit" "/etc/systemd/system/$unit"
install -m 0644 "$src/70-openarm-can-names.rules" /etc/udev/rules.d/70-openarm-can-names.rules
printf 'CAN_NAMES="%s"\n' "$*" > /etc/default/openarm-can-names
systemctl daemon-reload
udevadm control --reload-rules
systemctl enable "$unit"
systemctl restart "$unit"
