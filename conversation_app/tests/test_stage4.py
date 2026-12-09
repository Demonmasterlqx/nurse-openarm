import asyncio
import os
from unittest.mock import AsyncMock, Mock

from aiohttp import web
import pytest

from nurse_conversation.assistance import AssistanceDesk
from nurse_conversation.caregiver.webhook import WebhookCaregiver
from nurse_conversation.config import load_config
from nurse_conversation.event_bus import EventBus
from nurse_conversation.events import CaregiverCalled, CaregiverAcknowledged
from nurse_conversation.main import run
from nurse_conversation.memory.json_store import JsonMemory, facts_section
from nurse_conversation.ports import CameraUnavailable


async def test_camera_returns_latest_and_expires_by_header_stamp():
    from rclpy.clock import ClockType
    from rclpy.time import Time
    from sensor_msgs.msg import CompressedImage
    from nurse_conversation.robot.camera_client import CameraClient

    ros = Mock()
    camera = CameraClient(ros, "/test/jpeg")
    with pytest.raises(CameraUnavailable):
        await camera.capture_jpeg()
    callback = ros.node.create_subscription.call_args.args[2]
    for stamp in (10, 11):
        image = CompressedImage(data=bytes([stamp]))
        image.header.stamp.sec = stamp
        callback(image)
    clock = ros.node.get_clock.return_value
    clock.now.return_value = Time(seconds=12, clock_type=ClockType.ROS_TIME)
    assert await camera.capture_jpeg() == b'\x0b'
    clock.now.return_value = Time(seconds=12, nanoseconds=1, clock_type=ClockType.ROS_TIME)
    with pytest.raises(CameraUnavailable):
        await camera.capture_jpeg()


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
    TENCENT_APP_ID="123",
    TENCENT_SECRET_ID="id",
    TENCENT_SECRET_KEY="key",
)


@pytest.mark.parametrize("missing", BASE)
def test_pipeline_required_settings(monkeypatch, tmp_path, missing):
    monkeypatch.chdir(tmp_path)
    for key, val in BASE.items():
        monkeypatch.setenv(key, val)
    assert load_config(["--backend", "pipeline"]).tencent_app_id == "123"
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


def test_camera_topic(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("CAMERA_TOPIC", "/test/jpeg")
    assert load_config(["--backend", "scripted"]).camera_topic == "/test/jpeg"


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
    "camera,missing", [("", "CAMERA_TOPIC"), ("/test/jpeg", "CAREGIVER_WEBHOOK_URL")]
)
async def test_profile_dependency_checked_before_ros(monkeypatch, tmp_path, camera, missing):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("CAMERA_TOPIC", camera)
    monkeypatch.setenv("CAREGIVER_WEBHOOK_URL", "")
    with pytest.raises(ValueError, match=missing):
        await run(load_config(["--profile", "nurse", "--backend", "scripted", "--text"]))
