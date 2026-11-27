#!/usr/bin/env bash
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0
set -e
if [[ $# -lt 2 || ( $1 != v1 && $1 != v2 ) ]]; then
  echo "Usage: $0 <v1|v2> <flow> [dora run options]" >&2
  exit 2
fi
: "${ROS_DOMAIN_ID:?Set ROS_DOMAIN_ID to the domain used by bringup}"
cd "$(dirname "$0")/../.."
flow="vr_teleop/dataflows/$1/$2.yaml"
shift 2
source /opt/ros/jazzy/setup.bash
source ./setup.bash
source vr_teleop/.venv/bin/activate
export TLS_CERTIFICATE_FILE="$PWD/vr_teleop/config/tls/server.crt"
export TLS_KEY_FILE="$PWD/vr_teleop/config/tls/server.key"
export OPENBLAS_NUM_THREADS=1
exec dora run "$flow" "$@"
