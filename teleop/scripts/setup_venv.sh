#!/usr/bin/env bash
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0
set -eu
cd "$(dirname "$0")/.."
uv venv --allow-existing --python /usr/bin/python3.12 --system-site-packages .venv
uv sync --locked --python /usr/bin/python3.12
