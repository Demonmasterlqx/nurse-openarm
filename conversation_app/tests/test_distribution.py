import shutil
import subprocess
import sys
import tarfile
from pathlib import Path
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
    assert "CAMERA_ENABLED" not in (APP / ".env.example").read_text()
    subprocess.run(["git", "check-ignore", "-q", "--no-index", ".env"], cwd=APP, check=True)


def test_pipeline_configuration(monkeypatch, tmp_path):
    from nurse_conversation.main import enabled_profile

    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("NURSE_PROFILE", "basic")
    monkeypatch.setenv("CHAT_MODEL", "deepseek-chat")
    monkeypatch.setenv("CHAT_BASE_URL", "https://example.invalid")
    args = ["--backend", "pipeline"]
    with pytest.raises(ValueError, match="TENCENT_APP_ID"):
        load_config(args)
    text = enabled_profile(load_config([*args, "--text"]))
    assert text.name == "pipeline" and "speak" not in text.tools
    for key in ("APP_ID", "SECRET_ID", "SECRET_KEY"):
        monkeypatch.setenv("TENCENT_" + key, "test-only")
    voice = enabled_profile(load_config(args))
    assert voice.tools == [*text.tools, "speak"]
    assert "call_caregiver" not in voice.tools
    basic = enabled_profile(load_config([*args, "--profile", "basic"]))
    assert "speak" in basic.tools and "camera" not in basic.tools


def test_sdist_and_wheel_load_profiles_tools_and_backends(tmp_path):
    project = tmp_path / "project"
    project.mkdir()
    for name in ("pyproject.toml", "uv.lock", "Readme.md", ".env.example"):
        shutil.copyfile(APP / name, project / name)
    for directory in ("src", "profiles", "docs", "tests"):
        shutil.copytree(
            APP / directory, project / directory, symlinks=True,
            ignore=shutil.ignore_patterns(".env*", "__pycache__"),
        )

    private = {".env", ".env.local", ".coverage", "session.log"}
    sentinel = f"private-distribution-sentinel-{tmp_path.name}".encode()

    def build(source, target):
        for name in private:
            (source / name).write_bytes(sentinel)
        (source / "src/nurse_conversation/.env.local").write_bytes(sentinel)
        subprocess.run(
            [sys.executable, "-m", "hatchling", "build", "-t", target, "-d", str(tmp_path)],
            cwd=source,
            check=True,
        )

    build(project, "sdist")
    with tarfile.open(next(tmp_path.glob("*.tar.gz"))) as archive:
        for member in archive:
            assert Path(member.name).name not in private
            if member.isfile():
                assert sentinel not in archive.extractfile(member).read(), member.name
        archive.extractall(tmp_path / "source", filter="data")
    (source,) = (tmp_path / "source").iterdir()
    for name in (
        ".env.example", "pyproject.toml", "uv.lock", "Readme.md", "docs/REAL_ROBOT_CHECKLIST.md",
        "tests/test_distribution.py", "src/nurse_conversation/backends/qwen.py",
    ):
        assert (source / name).is_file(), name

    build(source, "wheel")
    installed = tmp_path / "installed"
    with ZipFile(next(tmp_path.glob("*.whl"))) as wheel:
        for name in wheel.namelist():
            assert Path(name).name not in private
            assert sentinel not in wheel.read(name), name
        assert "nurse_conversation/backends/qwen.py" in wheel.namelist()
        for profile in ("basic", "demo", "nurse", "pipeline"):
            path = f"profiles/{profile}/profile.md"
            assert (source / path).read_bytes() == wheel.read(f"nurse_conversation/{path}")
        for path in ("backends/pipeline.py", "backends/tencent_sdk/LICENSE", "tools/speak.py",
                     "audio/models/silero_vad_16k_op15.onnx", "audio/models/LICENSE"):
            assert f"nurse_conversation/{path}" in wheel.namelist()
        for name in ("gripper", "handover", "overstep"):
            assert f"nurse_conversation/tools/{name}.py" not in wheel.namelist()
        wheel.extractall(installed)
    subprocess.run(
        [
            sys.executable,
            "-c",
            """
from dataclasses import replace
from pathlib import Path
from nurse_conversation.backends import chat, qwen, realtime, scripted
from nurse_conversation.config import load_config
from nurse_conversation.main import enabled_profile, make_backend
from nurse_conversation.profile import load_profile
from nurse_conversation.tools.registry import ToolRegistry
for name in ('nurse', 'demo', 'basic', 'pipeline'):
    cfg = load_config(['--profile', name, '--backend', 'scripted'])
    assert cfg.profiles_dir.is_relative_to(Path.cwd())
    assert cfg.text_mode and isinstance(make_backend(cfg), scripted.ScriptedBackend)
    profile = load_profile(cfg.profiles_dir, name)
    assert profile.name == name
    if 'call_caregiver' in profile.tools:
        try:
            enabled_profile(cfg)
        except ValueError as exc:
            assert 'CAREGIVER_WEBHOOK_URL' in str(exc)
        else:
            raise AssertionError('authorized caregiver requires a webhook')
        cfg = replace(cfg, caregiver_webhook_url='http://127.0.0.1:1')
    assert enabled_profile(cfg).tools == profile.tools
    assert 'set_face_expression' in ToolRegistry(profile.tools).names()
""",
        ],
        cwd=installed,
        env={"PYTHONPATH": str(installed)},
        check=True,
    )


def test_opaque_origin_cannot_be_allowlisted(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("UI_ALLOWED_ORIGINS", "null")
    with pytest.raises(ValueError, match="UI_ALLOWED_ORIGINS"):
        load_config(["--backend", "scripted"])
