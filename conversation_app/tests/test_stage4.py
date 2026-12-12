import asyncio
import os
from dataclasses import replace
from unittest.mock import AsyncMock, Mock

from aiohttp import web
import pytest

from nurse_conversation.assistance import AssistanceDesk
from nurse_conversation.caregiver.webhook import WebhookCaregiver
from nurse_conversation.config import load_config
from nurse_conversation.event_bus import EventBus
from nurse_conversation.events import CaregiverCalled, CaregiverAcknowledged
from nurse_conversation.main import enabled_profile, run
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
    settings = {"CHAT_BASE_URL": "http://localhost/v1", "CHAT_MODEL": "llm"}
    for key in settings:
        monkeypatch.setenv(key, "")
    for key, value in settings.items():
        with pytest.raises(ValueError, match=key):
            load_config(["--backend", "chat", "--text"])
        monkeypatch.setenv(key, value)
    monkeypatch.setenv("CHAT_TEMPERATURE", "0.2")
    assert load_config(["--backend", "chat", "--text"]).chat_temperature == 0.2


@pytest.fixture
def nurse_template(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    config = load_config(["--profile", "nurse", "--backend", "scripted", "--no-ui"])
    directory = tmp_path / "nurse"
    directory.mkdir()
    path = directory / "profile.md"
    path.write_text('+++\nschema_version = 1\ntools = ["camera", "perform_taiji", "call_caregiver"]'
                    '\nspeed_scale = 0.8\n+++\n护理助手')
    return replace(config, profiles_dir=tmp_path, memory_path=tmp_path / "memory.json",
                   dialogue_log_dir=tmp_path / "logs", caregiver_webhook_url=""), path


@pytest.mark.parametrize("camera,missing", [("", "CAMERA_TOPIC"), ("/test/jpeg", "CAREGIVER_WEBHOOK_URL")])
async def test_profile_dependency_checked_before_ros(nurse_template, camera, missing):
    config, _ = nurse_template
    with pytest.raises(ValueError, match=missing):
        await run(replace(config, camera_topic=camera))


@pytest.mark.parametrize("authorized", [True, False])
async def test_nurse_starts_with_declared_permissions(nurse_template, monkeypatch, authorized):
    config, path = nurse_template
    if authorized:
        config = replace(config, caregiver_webhook_url="http://127.0.0.1:1")
    else:
        path.write_text(path.read_text().replace(', "call_caregiver"', ""))
    monkeypatch.setattr("nurse_conversation.robot.ros.RosBridge", Mock())
    connected = asyncio.Event()

    async def stdin(handler):
        await handler.connected.wait()
        assert ("call_caregiver" in handler.registry.names()) == authorized
        assert (handler.ctx.assistance is not None) == authorized
        assert "perform_taiji" in handler.registry.names()
        connected.set()

    monkeypatch.setattr("nurse_conversation.main.read_stdin", stdin)
    runner = asyncio.create_task(run(config))
    try:
        async with asyncio.timeout(4):
            await connected.wait()
    finally:
        runner.cancel()
        try:
            await runner
        except asyncio.CancelledError:
            pass


async def test_pipeline_reads_three_independent_views_without_ui(monkeypatch, tmp_path, chat_service, stream):
    import base64
    from io import BytesIO
    import json
    import struct
    import httpx
    from PIL import Image as Photo
    from rclpy.time import Time
    from sensor_msgs.msg import Image, CompressedImage
    from nurse_conversation import ports
    from nurse_conversation.captures import CaptureLog
    from nurse_conversation.conversation_handler import ConversationHandler
    from nurse_conversation.main import make_backend
    from nurse_conversation.profile import make_session
    from nurse_conversation.robot.camera_client import CameraClient
    from nurse_conversation.tools.core import ToolContext
    from nurse_conversation.tools.registry import ToolRegistry

    monkeypatch.chdir(tmp_path)
    url, requests, replies = chat_service
    monkeypatch.setenv("CHAT_BASE_URL", url)
    monkeypatch.setenv("CHAT_MODEL", "deepseek-chat")
    monkeypatch.setenv("QWEN_WORKSPACE_ID", "example")
    monkeypatch.setenv("QWEN_API_KEY", "local-test")
    config = load_config(["--backend", "pipeline", "--text", "--no-ui"])
    profile = enabled_profile(config)
    backend = make_backend(config)
    registry = ToolRegistry(profile.tools)
    session = make_session(profile, registry.schemas(), "", False)
    ros = Mock()
    camera = CameraClient(ros, config.camera_topic, overview=True)
    clock = ros.node.get_clock.return_value
    clock.now.return_value = Time(seconds=10)
    topics = {c.args[1]: c.args[2] for c in ros.node.create_subscription.call_args_list}
    for topic, content in [(config.camera_topic, b"original"), ("/thermal_fusion/rgb_faces/compressed", b"annotated")]:
        message = CompressedImage(data=content)
        message.header.stamp.sec = 10
        topics[topic](message)
    raw = Image(width=2, height=2, step=6, encoding="16SC1", is_bigendian=1,
                data=struct.pack(">hhhhhh", -30, 370, 999, -30, 370, 999))
    raw.header.stamp.sec = 10
    topics["/thermal/temperature"](raw)
    assert camera.frame("thermal")[0].data == struct.pack("<hhhh", -30, 370, -30, 370)
    captured = []

    async def vision(self, url, *, headers, json):
        image, question = json["messages"][-1]["content"]
        jpeg = base64.b64decode(image["image_url"]["url"].split(",")[1])
        captured.append(jpeg)
        if jpeg.startswith(b"\xff\xd8"):
            view = Photo.open(BytesIO(jpeg))
            assert view.height > view.width  # a separate legend below this square fixture
            assert view.getpixel((20, 20))[0] < 40 and view.getpixel((350, 20))[0] > 230
            assert "摄氏" in question["text"]
        return Mock(json=lambda: {"choices": [{"message": {"content": f"观察{len(captured)}"}}]})

    monkeypatch.setattr(httpx.AsyncClient, "post", vision)
    bus = EventBus()
    ctx = ToolContext(None, None, bus, camera, CaptureLog(), backend.attach_image, None, None)
    handler = ConversationHandler(backend, registry, ctx, bus, session)
    async with asyncio.timeout(5):
        await backend.connect(session)
        try:
            await backend.send_text("对比三张图，再看一眼原图。")
            await requests.get()
            calls = []
            for i, source in enumerate([None, "thermal", "faces", "rgb"]):
                args = {"question": "看到了什么？"}
                if source:
                    args["source"] = source
                calls.append(dict(index=i, id=str(i), function=dict(name="camera", arguments=json.dumps(args))))
            await replies.put(stream({"tool_calls": calls}, "tool_calls"))
            incoming = backend.events()
            for _ in calls:
                await handler._tool(await anext(incoming))
            assert await anext(incoming) == ports.ResponseDone()
            messages = (await requests.get())["messages"]
            assert "image_url" not in str(messages) and "data:image" not in str(messages)
            results = [json.loads(item["content"]) for item in messages if item["role"] == "tool"]
            assert [r["source"] for r in results] == ["rgb", "thermal", "faces", "rgb"]
            assert [r["observation"] for r in results] == [f"观察{i}" for i in range(1, 5)]
            assert captured[0] == captured[-1] == b"original" and captured[2] == b"annotated"
            await replies.put(stream({"content": "我看到了三张图。"}, "stop"))
            clock.now.return_value = Time(seconds=12)
            raw.header.stamp.sec = 12
            topics["/thermal/temperature"](raw)
            for view in ("rgb", "faces"):
                result = await registry.call(ctx, "camera", {"source": view, "question": "再看看"})
                assert result["status"] == "unavailable" and result["source"] == view
            assert len(captured) == 4
            assert await camera.capture_jpeg("thermal") == captured[1]
            assert "error" in await registry.call(ctx, "camera", {"source": "other", "question": "看看"})
        finally:
            await backend.close()
