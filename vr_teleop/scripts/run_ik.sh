#!/usr/bin/env bash
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0
set -e
if [[ $# -lt 1 || ( $1 != v1 && $1 != v2 ) ]]; then
  echo "Usage: $0 <v1|v2> [launch args]" >&2
  exit 2
fi
cd "$(dirname "$0")/../.."
arm=$1
shift
source /opt/ros/jazzy/setup.bash
source ./setup.bash
source vr_teleop/.venv/bin/activate
export OPENBLAS_NUM_THREADS=1
exec ros2 launch openarm_vr_ik vr_ik.launch.py "arm:=$arm" "$@"
