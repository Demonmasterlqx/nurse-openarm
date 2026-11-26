#!/usr/bin/env bash
set -euo pipefail

units=/etc/systemd/system
unit=openarm-can-setup.service
if [[ -e $units/openarm-can-setup@.service ]]; then
    systemctl disable openarm-can-setup@.service
    systemctl stop 'openarm-can-setup@*.service'
    rm -- "$units/openarm-can-setup@.service"
fi
if [[ -e $units/$unit ]]; then
    systemctl disable --now "$unit"
fi
rm -f -- "$units/$unit" /usr/local/libexec/openarm-can-setup /etc/default/openarm-can-setup
systemctl daemon-reload
