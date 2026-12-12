import os
import subprocess
import sys
from pathlib import Path
from zipfile import ZipFile

import pytest
from nurse_conversation import main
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
    assert "CAMERA_ENABLED" not in (APP / ".env.example").read_text()
    subprocess.run(["git", "check-ignore", "-q", "--no-index", ".env"], cwd=APP, check=True)


def test_cli_rejects_pipeline_before_startup(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["nurse-conversation", "--backend", "pipeline"])
    monkeypatch.setattr("nurse_conversation.config.dotenv_values", lambda path: pytest.fail("config"))
    monkeypatch.setattr(main, "run", lambda config: pytest.fail("startup"))
    with pytest.raises(SystemExit) as error:
        main.main()
    assert error.value.code == 2
    assert "invalid choice: 'pipeline'" in capsys.readouterr().err


def test_wheel_loads_profiles_tools_and_backends(tmp_path):
    subprocess.run(
        [sys.executable, "-m", "hatchling", "build", "-t", "wheel", "-d", str(tmp_path)],
        cwd=APP,
        check=True,
    )
    with ZipFile(next(tmp_path.glob("*.whl"))) as wheel:
        retired = (
            "/tencent", "/pipeline.py", "/audio/models/", "/audio/stream.py", "/audio/vad.py",
            "/speech.py", "/interruption.py", "/tools/speak.py", "/pcm.py",
        )
        assert not [name for name in wheel.namelist() if any(part in name for part in retired)]
        wheel.extractall(tmp_path)
    subprocess.run(
        [
            sys.executable,
            "-c",
            """
from pathlib import Path
from nurse_conversation.backends import chat, qwen, realtime, scripted
from nurse_conversation.config import load_config
from nurse_conversation.main import make_backend
from nurse_conversation.profile import load_profile
from nurse_conversation.tools.registry import ToolRegistry
for name in ('nurse', 'demo', 'basic'):
    cfg = load_config(['--profile', name, '--backend', 'scripted'])
    assert cfg.profiles_dir.is_relative_to(Path.cwd())
    assert cfg.text_mode and isinstance(make_backend(cfg), scripted.ScriptedBackend)
    profile = load_profile(cfg.profiles_dir, name)
    assert profile.name == name
    assert 'set_face_expression' in ToolRegistry(profile.tools).names()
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
