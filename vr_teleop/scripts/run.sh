#!/usr/bin/env bash
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0
set -e
if [[ $# -lt 1 ]]; then
  echo "Usage: $0 <webxr|webxr_camera|camera_preview> [dora run options]" >&2
  exit 2
fi
cd "$(dirname "$0")/../.."
flow="vr_teleop/dataflows/$1.yaml"
if [[ $1 != camera_preview ]] && ! ros2 pkg prefix nursing_openarm_model >/dev/null 2>&1; then
  source ./setup.bash
fi
shift
source vr_teleop/.venv/bin/activate
export TLS_CERTIFICATE_FILE="$PWD/vr_teleop/config/tls/server.crt"
export TLS_KEY_FILE="$PWD/vr_teleop/config/tls/server.key"
export OPENBLAS_NUM_THREADS=1
exec dora run "$flow" "$@"
