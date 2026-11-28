#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/rename.sh"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
net_dir=$work/net
mkdir "$net_dir"
fixture() {
    local serial=$1 interface=$2 type=$3
    mkdir -p "$work/$serial/usb" "$net_dir/$interface"
    printf '%s' "$serial" > "$work/$serial/serial"
    printf '%s' "$type" > "$net_dir/$interface/type"
    ln -s "$work/$serial/usb" "$net_dir/$interface/device"
}
rename() {
    [[ ${#2} -le 15 && ! -e $net_dir/$2 ]] || exit 3
    mv "$net_dir/$1" "$net_dir/$2"
}
if (validate A=left A=right) || (validate A=left B=left); then exit 1; fi
validate A=first_arm B=second_arm
fixture A second_arm 280
fixture B first_arm 1
if apply_names; then exit 1; fi
[[ -e $net_dir/first_arm && -e $net_dir/second_arm ]]
printf 280 > "$net_dir/first_arm/type"
printf FOREIGN > "$work/B/serial"
if apply_names; then exit 1; fi
[[ -e $net_dir/first_arm && -e $net_dir/second_arm ]]
printf B > "$work/B/serial"
fixture C oa00000000 280
apply_names
[[ $(serial_of first_arm) == A && $(serial_of second_arm) == B && $(serial_of oa00000000) == C ]]
