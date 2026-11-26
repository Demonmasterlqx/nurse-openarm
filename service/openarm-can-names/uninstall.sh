#!/usr/bin/env bash
set -euo pipefail

unit=openarm-can-names.service
if [[ -e /etc/systemd/system/$unit ]]; then
    systemctl disable "$unit"
fi
rm -f -- "/etc/systemd/system/$unit" /usr/local/libexec/openarm-can-names \
    /etc/udev/rules.d/70-openarm-can-names.rules /etc/default/openarm-can-names
systemctl daemon-reload
udevadm control --reload-rules
