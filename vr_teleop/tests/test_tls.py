# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import shutil
import subprocess
from pathlib import Path


def test_partial_tls_directory_reports_missing_files_without_replacing_ca(tmp_path):
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    script = shutil.copy(
        Path(__file__).resolve().parents[1] / "scripts/prepare_tls.sh", scripts
    )
    tls = tmp_path / "config/tls"
    tls.mkdir(parents=True)
    (tls / "root.crt").write_text("existing CA")
    broken = subprocess.run([script], capture_output=True, text=True)
    assert broken.returncode != 0
    assert all(name in broken.stderr for name in ("server.crt", "server.key"))
    assert (tls / "root.crt").read_text() == "existing CA"
    for name in ("server.crt", "server.key"):
        (tls / name).write_text("existing identity")
    subprocess.run([script], check=True)
