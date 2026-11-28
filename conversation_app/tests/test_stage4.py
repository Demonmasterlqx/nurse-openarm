import asyncio
import os
from unittest.mock import AsyncMock

from aiohttp import web
import pytest

from nurse_conversation.assistance import AssistanceDesk
from nurse_conversation.camera.v4l2 import V4l2Camera
from nurse_conversation.caregiver.webhook import WebhookCaregiver
from nurse_conversation.config import load_config
from nurse_conversation.event_bus import EventBus
from nurse_conversation.events import CaregiverCalled, CaregiverAcknowledged
from nurse_conversation.main import run
from nurse_conversation.memory.json_store import JsonMemory, facts_section
from nurse_conversation.ports import CameraUnavailable


@pytest.fixture
def ffmpeg(tmp_path, monkeypatch):
    monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])

    def install(script):
        exe = tmp_path / "ffmpeg"
        exe.write_text("#!/usr/bin/python3\nimport os, sys, time\n" + script)
        exe.chmod(0o755)
        return V4l2Camera("/dev/test-camera", 1280, 720)

    return install


async def test_camera_serializes_and_copies_jpeg(ffmpeg, tmp_path):
    camera = ffmpeg(f"""assert sys.argv[1:] == ['-hide_banner','-loglevel','error','-f','v4l2','-input_format','mjpeg','-video_size','1280x720','-i','/dev/test-camera','-ss','0.3','-frames:v','1','-c:v','copy','-f','mjpeg','-']
with open({str(tmp_path / "busy")!r}, 'x'):
    time.sleep(.05)
    sys.stdout.buffer.write(bytes.fromhex('ffd8ffd9'))
os.unlink({str(tmp_path / "busy")!r})""")
    expected = bytes.fromhex("ffd8ffd9")
    assert await asyncio.gather(camera.capture_jpeg(), camera.capture_jpeg()) == [expected] * 2


@pytest.mark.parametrize(
    "script,reason",
    [
        ('sys.exit("device busy")', "device busy"),
        ("pass", "no frame"),
        ('print("busy", file=sys.stderr, flush=True)\ntime.sleep(30)', "timed out.*busy"),
    ],
)
async def test_camera_errors(ffmpeg, script, reason):
    with pytest.raises(CameraUnavailable, match=reason):
        await ffmpeg(script).capture_jpeg()


def test_memory_atomic_updates(tmp_path, monkeypatch):
    path = tmp_path / "new" / "memory.json"
    memory = JsonMemory(path)
    assert facts_section(memory.facts()) == "" and not path.exists()
    one, two = memory.add("用户叫王阿姨"), memory.add("喜欢蓝色")
    assert JsonMemory(path).facts() == [one, two]
    assert (
        facts_section(memory.facts())
        == f"## 记住的信息\n\n- [{one.fact_id}] 用户叫王阿姨\n- [{two.fact_id}] 喜欢蓝色"
    )
    before = path.read_bytes()

    def fail(source, dest):
        assert os.path.dirname(source) == str(path.parent) and dest == path
        raise OSError("write failed")

    with monkeypatch.context() as m:
        m.setattr(os, "replace", fail)
        with pytest.raises(OSError, match="write failed"):
            memory.remove(one.fact_id)
    assert (
        list(path.parent.iterdir()) == [path]
        and path.read_bytes() == before
        and memory.facts() == [one, two]
    )
    assert memory.remove(one.fact_id) and not memory.remove(one.fact_id)
    assert JsonMemory(path).facts() == [two]
    for i in range(99):
        memory.add(str(i))
    with pytest.raises(ValueError, match="100"):
        memory.add("extra")
    assert len(JsonMemory(path).facts()) == 100


@pytest.mark.parametrize(
    "content", ["{bad", '{"version":2,"facts":[]}', '{"version":1,"facts":[{}]}']
)
def test_invalid_memory_is_preserved(tmp_path, content):
    path = tmp_path / "memory.json"
    path.write_text(content)
    with pytest.raises(ValueError):
        JsonMemory(path)
    assert path.read_text() == content


@pytest.mark.parametrize("status", [204, 500, "timeout"])
async def test_webhook_desk_and_ack(http_service, status):
    received = []

    async def hook(request):
        assert request.headers["Authorization"] == "Bearer local-test"
        received.append(await request.json())
        if status == "timeout":
            await asyncio.sleep(5.2)
            return web.Response()
        return web.Response(status=status)

    url = await http_service([web.post("/call", hook)])
    port = WebhookCaregiver(url + "/call", "local-test", "unit-test")
    bus, inject = EventBus(), AsyncMock()
    events = bus.subscribe()
    desk = AssistanceDesk(port, bus, inject)
    try:
        result = await desk.call("需要护理人员", "urgent")
        called = events.get_nowait()
        assert isinstance(called, CaregiverCalled) and called.delivered == (status == 204)
        assert result["status"] == ("delivered" if status == 204 else "not_delivered")
        if status != 204:
            assert result["message"] == called.message and called.message
        call_id = result["call_id"]
        (row,) = desk.open_calls()
        assert received == [
            dict(
                call_id=call_id,
                reason="需要护理人员",
                urgency="urgent",
                created_at=row["created_at"],
                robot="unit-test",
            )
        ]
        assert row["delivered"] == called.delivered
        assert await desk.acknowledge("missing") == {"status": "unknown"}
        assert await asyncio.gather(desk.acknowledge(call_id), desk.acknowledge(call_id)) == [
            {"status": "acknowledged"},
            {"status": "unknown"},
        ]
        ack = events.get_nowait()
        assert (
            isinstance(ack, CaregiverAcknowledged)
            and ack.call_id == call_id
            and not desk.open_calls()
        )
        inject.assert_awaited_once_with("护理人员已收到呼叫：需要护理人员", True)
    finally:
        await port.close()


BASE = dict(
    CHAT_BASE_URL="http://localhost/v1",
    CHAT_MODEL="llm",
    ASR_WS_URL="ws://localhost/asr",
    TTS_BASE_URL="http://localhost/v1",
    TTS_MODEL="tts",
)


@pytest.mark.parametrize("missing", BASE)
def test_pipeline_required_settings(monkeypatch, tmp_path, missing):
    monkeypatch.chdir(tmp_path)
    for key, val in BASE.items():
        monkeypatch.setenv(key, val)
    assert load_config(["--backend", "pipeline"]).tts_sample_rate == 24000
    monkeypatch.delenv(missing)
    with pytest.raises(ValueError, match=missing):
        load_config(["--backend", "pipeline"])


def test_pipeline_audio_requires_local_vad(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    for key, val in BASE.items():
        monkeypatch.setenv(key, val)
    monkeypatch.setenv("LOCAL_VAD_ENABLED", "false")
    with pytest.raises(ValueError, match="LOCAL_VAD_ENABLED=true"):
        load_config(["--backend", "pipeline"])
    assert not load_config(["--backend", "pipeline", "--text"]).local_vad
    monkeypatch.setenv("LOCAL_VAD_ENABLED", "true")
    assert load_config(["--backend", "pipeline"]).local_vad


@pytest.mark.parametrize(
    "url,key",
    [
        ("CHAT_BASE_URL", "CHAT_API_KEY"),
        ("CAREGIVER_WEBHOOK_URL", "CAREGIVER_WEBHOOK_TOKEN"),
        ("TTS_BASE_URL", "TTS_API_KEY"),
    ],
)
def test_secret_transport(monkeypatch, tmp_path, url, key):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv(key, "test-token")
    monkeypatch.setenv(url, "http://remote.example/v1")
    with pytest.raises(ValueError, match="https"):
        load_config(["--backend", "scripted"])
    for address in ["http://[::1]/v1", "https://remote.example/v1"]:
        monkeypatch.setenv(url, address)
        assert load_config(["--backend", "scripted"]).backend == "scripted"


@pytest.mark.parametrize(
    "key,value",
    [
        ("CAMERA_SIZE", "0x900"),
        ("CAMERA_SIZE", "bad"),
        ("TTS_SAMPLE_RATE", "16k"),
        ("TTS_SAMPLE_RATE", "0"),
    ],
)
def test_invalid_settings(monkeypatch, tmp_path, key, value):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv(key, value)
    with pytest.raises(ValueError, match=key):
        load_config(["--backend", "scripted"])


def test_chat_configuration(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    with pytest.raises(ValueError, match="--text"):
        load_config(["--backend", "chat"])
    for key in ("CHAT_BASE_URL", "CHAT_MODEL"):
        monkeypatch.setenv(key, "")
    for key in ("CHAT_BASE_URL", "CHAT_MODEL"):
        with pytest.raises(ValueError, match=key):
            load_config(["--backend", "chat", "--text"])
        monkeypatch.setenv(key, BASE[key])
    monkeypatch.setenv("CHAT_TEMPERATURE", "0.2")
    assert load_config(["--backend", "chat", "--text"]).chat_temperature == 0.2


@pytest.mark.parametrize(
    "camera,missing", [("", "CAMERA_DEVICE"), ("/dev/video0", "CAREGIVER_WEBHOOK_URL")]
)
async def test_profile_dependency_checked_before_ros(monkeypatch, tmp_path, camera, missing):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("CAMERA_DEVICE", camera)
    monkeypatch.setenv("CAREGIVER_WEBHOOK_URL", "")
    with pytest.raises(ValueError, match=missing):
        await run(load_config(["--profile", "nurse", "--backend", "scripted", "--text"]))
