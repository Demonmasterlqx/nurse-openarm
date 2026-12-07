import os
from pathlib import Path
import subprocess
import sys
from zipfile import ZipFile

import pytest

from nurse_conversation.config import load_config

APP = Path(__file__).resolve().parents[1]


def test_credentials_and_deployment_options(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    with pytest.raises(ValueError, match="realtime requires --text"):
        load_config(["--backend", "realtime"])
    monkeypatch.setenv("REALTIME_API_KEY", "test-only")
    monkeypatch.setenv("REALTIME_WS_URL", "ws://inference.example/session")
    with pytest.raises(ValueError, match="wss"):
        load_config(["--backend", "realtime", "--text"])
    monkeypatch.setenv("REALTIME_WS_URL", "wss://inference.example/session")
    monkeypatch.setenv("UI_ALLOWED_ORIGINS", "https://a.example, https://b.example")
    config = load_config(["--backend", "realtime", "--text"])
    assert config.ui_origins == ("https://a.example", "https://b.example")
    monkeypatch.delenv("CHAT_BASE_URL", raising=False)
    with pytest.raises(ValueError, match="CHAT_BASE_URL"):
        load_config(["--backend", "pipeline"])
    assert "CAMERA_ENABLED" not in (APP / ".env.example").read_text()
    assert (
        subprocess.run(["git", "check-ignore", "-q", "--no-index", ".env"], cwd=APP).returncode == 0
    )


def test_wheel_loads_both_profiles(tmp_path):
    subprocess.run(
        [sys.executable, "-m", "hatchling", "build", "-t", "wheel", "-d", str(tmp_path)],
        cwd=APP,
        check=True,
    )
    with ZipFile(next(tmp_path.glob("*.whl"))) as wheel:
        wheel.extractall(tmp_path)
    subprocess.run(
        [
            sys.executable,
            "-c",
            """
from pathlib import Path
from nurse_conversation.config import load_config
from nurse_conversation.profile import load_profile
for name in ('nurse', 'demo', 'basic'):
    cfg = load_config(['--profile', name, '--backend', 'scripted'])
    assert cfg.profiles_dir.is_relative_to(Path.cwd())
    assert load_profile(cfg.profiles_dir, name).name == name
""",
        ],
        cwd=tmp_path,
        env={**os.environ, "PYTHONPATH": str(tmp_path)},
        check=True,
    )


def test_opaque_origin_cannot_be_allowlisted(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("UI_ALLOWED_ORIGINS", "null")
    with pytest.raises(ValueError, match="UI_ALLOWED_ORIGINS"):
        load_config(["--backend", "scripted"])
