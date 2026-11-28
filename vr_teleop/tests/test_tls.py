# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import shutil
import subprocess
from pathlib import Path

import pytest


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
    assert subprocess.run([script], capture_output=True).returncode != 0


@pytest.mark.parametrize("fault", ["wrong_root", "wrong_key", "expired"])
def test_reuse_verifies_chain_time_and_key(tmp_path, fault):
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    script = shutil.copy(
        Path(__file__).resolve().parents[1] / "scripts/prepare_tls.sh", scripts
    )
    config = tmp_path / "config"
    config.mkdir()
    subprocess.run([script], check=True, capture_output=True)
    tls = config / "tls"
    original = (tls / "server.crt").read_bytes()
    subprocess.run([script], check=True, capture_output=True)
    assert (tls / "server.crt").read_bytes() == original
    if fault == "wrong_key":
        shutil.copyfile(tls / "root.key", tls / "server.key")
    elif fault == "wrong_root":
        subprocess.run(
            [
                "openssl",
                "req",
                "-x509",
                "-newkey",
                "rsa:2048",
                "-noenc",
                "-subj",
                "/CN=Other",
                "-out",
                "root.crt",
                "-keyout",
                "other.key",
            ],
            cwd=tls,
            check=True,
            capture_output=True,
        )
    else:
        subprocess.run(
            [
                "openssl",
                "req",
                "-new",
                "-subj",
                "/CN=expired",
                "-key",
                "server.key",
                "-out",
                "server.csr",
            ],
            cwd=tls,
            check=True,
            capture_output=True,
        )
        subprocess.run(
            [
                "openssl",
                "x509",
                "-req",
                "-in",
                "server.csr",
                "-days",
                "-1",
                "-CA",
                "root.crt",
                "-CAkey",
                "root.key",
                "-out",
                "expired.crt",
            ],
            cwd=tls,
            check=True,
            capture_output=True,
        )
        (tls / "expired.crt").replace(tls / "server.crt")
    assert subprocess.run([script], capture_output=True).returncode != 0
