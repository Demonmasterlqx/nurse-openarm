import asyncio
import json
import struct
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
import quickjs
from aiohttp import WSMsgType, WSServerHandshakeError, web
from aiohttp.test_utils import TestClient, TestServer
from nurse_conversation import events, ports
from nurse_conversation.captures import CaptureLog
from nurse_conversation.event_bus import EventBus
from nurse_conversation.profile import load_profile
from nurse_conversation.ui.server import UiServer


def ui(origins=(), **options):
    state = SimpleNamespace(
        latest=lambda: ports.RobotState("executing", "wave", "external", 0.5)
    )
    tasks = SimpleNamespace(
        snapshot=lambda: [], cancel_current=AsyncMock(return_value={"status": "idle"})
    )
    profiles = Path(__file__).resolve().parents[1] / "profiles"
    return UiServer(
        "127.0.0.1",
        0,
        EventBus(),
        None,
        tasks,
        state,
        load_profile(profiles, "nurse"),
        "scripted",
        True,
        origins, SimpleNamespace(facts=lambda: []), CaptureLog(), None, **options,
    )


async def test_overview_frames_expire_independently_and_keep_camera_capture_separate():
    from nurse_conversation.robot.camera_client import CameraClient
    from rclpy.time import Time
    from sensor_msgs.msg import CompressedImage

    ros = Mock()
    clock = ros.node.get_clock.return_value
    clock.now.return_value = Time(seconds=11)
    camera = CameraClient(ros, "/custom/rgb", overview=True)
    topics = {call.args[1]: call.args[2] for call in ros.node.create_subscription.call_args_list}
    assert len(ros.node.create_subscription.call_args_list) == len(topics) == 3
    server = ui(sensor_frame=camera.frame, sensor_source_label="样例 <回放>")
    async with TestClient(TestServer(server.app)) as client:
        index = await client.get("/")
        page = await index.text()
        assert index.headers["Cache-Control"] == "no-store" and "样例 &lt;回放&gt;" in page
        assert all(f"/static/{asset}?v=" in page for asset in ("app.js", "style.css", "sensors.js"))
        missing = await client.get("/sensors/faces")
        assert missing.status == 204 and missing.headers["X-Frame-State"] == "missing"

        rgb = CompressedImage(data=b"\xff\xd8rgb\xff\xd9")
        rgb.header.stamp.sec = 11
        topics["/custom/rgb"](rgb)
        faces = CompressedImage(data=b"\xff\xd8face_max_c\xff\xd9")
        faces.header.stamp.sec = 10
        topics["/thermal_fusion/rgb_faces/compressed"](faces)
        etags = {}
        for name, image in (("rgb", rgb), ("faces", faces)):
            response = await client.get(f"/sensors/{name}")
            assert response.content_type == "image/jpeg" and await response.read() == bytes(image.data)
            assert response.headers["Cache-Control"] == "no-store"
            etags[name] = response.headers["ETag"]
        headers = {"If-None-Match": etags["faces"]}
        assert (await client.get("/sensors/faces", headers=headers)).status == 304
        assert await camera.capture_jpeg() == bytes(rgb.data)
        clock.now.return_value = Time(seconds=12)
        stale = await client.get("/sensors/faces", headers=headers)
        assert stale.status == 204 and stale.headers["X-Frame-State"] == "stale"
        assert (await client.get("/sensors/rgb")).status == 200
        faces.header.stamp.sec = 12
        topics["/thermal_fusion/rgb_faces/compressed"](faces)
        assert (await client.get("/sensors/faces", headers=headers)).status == 200
        clock.now.return_value = Time(seconds=12, nanoseconds=1)
        with pytest.raises(ports.CameraUnavailable):
            await camera.capture_jpeg()


@pytest.mark.parametrize("big_endian", [False, True])
async def test_overview_thermal_preserves_signed_tenths_without_row_padding(big_endian):
    from nurse_conversation.robot.camera_client import CameraClient
    from rclpy.time import Time
    from sensor_msgs.msg import Image

    ros = Mock()
    ros.node.get_clock.return_value.now.return_value = Time(seconds=21)
    camera = CameraClient(ros, "/custom/rgb", overview=True)
    topics = {call.args[1]: call.args[2] for call in ros.node.create_subscription.call_args_list}
    pixels = (-37, 0, 258, 365)
    image = Image(width=2, height=2, encoding="16SC1", is_bigendian=int(big_endian), step=6)
    image.header.stamp.sec = 21
    image.data = struct.pack((">" if big_endian else "<") + "hh2xhh2x", *pixels)
    topics["/thermal/temperature"](image)
    async with TestClient(TestServer(ui(sensor_frame=camera.frame).app)) as client:
        response = await client.get("/sensors/thermal")
        assert response.headers["X-Frame-Width"] == response.headers["X-Frame-Height"] == "2"
        assert await response.read() == struct.pack("<4h", *pixels)
        assert (await client.get("/sensors/rgb")).status == 204


@pytest.fixture
async def media_camera():
    from nurse_conversation.robot.camera_client import CameraClient
    from rclpy.time import Time

    ros = Mock()
    ros.to_loop.side_effect = asyncio.get_running_loop().call_soon_threadsafe
    ros.node.get_clock.return_value.now.return_value = Time(seconds=1_700_000_001, nanoseconds=123)
    camera = CameraClient(ros, "/custom/rgb", overview=True)
    topics = {call.args[1]: call.args[2] for call in ros.node.create_subscription.call_args_list}
    return camera, topics, ros


async def test_media_pushes_signed_thermal_and_original_jpegs_with_capture_times(media_camera):
    from sensor_msgs.msg import CompressedImage, Image

    camera, topics, _ = media_camera
    origin = "https://operator.example"
    server = ui((origin,), sensor_frame=camera.frame, sensor_wait=camera.wait_for_frame)
    async with asyncio.timeout(5), TestClient(TestServer(server.app)) as client:
        for denied in (None, str(client.make_url("/").origin())):
            with pytest.raises(WSServerHandshakeError) as failed:
                await client.ws_connect("/media/rgb", origin=denied)
            assert failed.value.status == 403
        async with (
            client.ws_connect("/media/thermal", origin=origin) as thermal,
            client.ws_connect("/media/rgb", origin=origin) as rgb,
            client.ws_connect("/media/faces", origin=origin) as faces,
        ):
            for stream in (thermal, rgb, faces):
                assert await stream.receive_json() == {"state": "missing"}
            pixels = (-37, 0, 258, 365)
            raw = Image(
                width=2, height=2, encoding="16SC1", is_bigendian=1, step=6,
                data=struct.pack(">hh2xhh2x", *pixels),
            )
            await asyncio.to_thread(topics["/thermal/temperature"], raw)
            metadata = await thermal.receive_json()
            assert (metadata["width"], metadata["height"], metadata["stamp_ns"]) == (2, 2, "0")
            assert await thermal.receive_bytes() == struct.pack("<4h", *pixels)
            await thermal.send_str("ack")
            for stream, topic, jpeg in (
                (rgb, "/custom/rgb", b"\xff\xd8rgb\xff\xd9"),
                (faces, "/thermal_fusion/rgb_faces/compressed", b"\xff\xd8faces\xff\xd9"),
            ):
                image = CompressedImage(data=jpeg)
                image.header.stamp.sec = 1_699_999_999
                await asyncio.to_thread(topics[topic], image)
                assert await stream.receive_json() == {"state": "stale"}
                image.header.stamp.sec = 1_700_000_000
                image.header.stamp.nanosec = 123
                await asyncio.to_thread(topics[topic], image)
                assert await stream.receive_json() == dict(
                    stamp_ns="1700000000000000123", age_ms=1000, ttl_ms=1000, width=0, height=0,
                )
                assert await stream.receive_bytes() == jpeg
                await stream.send_str("ack")


async def test_media_slow_viewer_skips_to_latest_without_blocking_chat_or_other_viewers(media_camera):
    from sensor_msgs.msg import CompressedImage

    camera, topics, ros = media_camera
    publish = topics["/custom/rgb"]
    publish(CompressedImage(data=b"first"))
    ros.to_loop.assert_not_called()
    server = ui(sensor_frame=camera.frame, sensor_wait=camera.wait_for_frame)
    async with asyncio.timeout(5), TestClient(TestServer(server.app)) as client:
        origin = str(client.make_url("/").origin())
        with pytest.raises(WSServerHandshakeError) as failed:
            await client.ws_connect("/media/rgb", origin="https://other.example")
        assert failed.value.status == 403
        async with (
            client.ws_connect("/media/rgb", origin=origin) as slow,
            client.ws_connect("/media/rgb", origin=origin) as fast,
            client.ws_connect("/ws", origin=origin) as chat,
        ):
            assert (await chat.receive_json())["type"] == "snapshot"
            for stream in (slow, fast):
                await stream.receive_json()
                assert await stream.receive_bytes() == b"first"
            for payload in (b"second", b"third", b"latest"):
                await fast.send_str("ack")
                await asyncio.to_thread(publish, CompressedImage(data=payload))
                await fast.receive_json()
                assert await fast.receive_bytes() == payload
            server.bus.publish(events.UserSpeechStarted())
            assert (await chat.receive_json())["event"]["kind"] == "UserSpeechStarted"
            await slow.send_str("ack")
            await slow.receive_json()
            assert await slow.receive_bytes() == b"latest"
            await slow.send_str("invalid")
            assert (await slow.receive()).data == 1002


async def test_media_burst_wakes_all_waiting_viewers_once_with_latest_frame(media_camera):
    from sensor_msgs.msg import CompressedImage

    camera, topics, ros = media_camera
    server = ui(sensor_frame=camera.frame, sensor_wait=camera.wait_for_frame)
    async with asyncio.timeout(5), TestClient(TestServer(server.app)) as client:
        origin = str(client.make_url("/").origin())
        async with (
            client.ws_connect("/media/rgb", origin=origin) as left,
            client.ws_connect("/media/rgb", origin=origin) as right,
        ):
            for stream in (left, right):
                assert await stream.receive_json() == {"state": "missing"}
            for index in range(50):
                topics["/custom/rgb"](CompressedImage(data=bytes([index])))
            ros.to_loop.assert_called_once()
            for stream in (left, right):
                await stream.receive_json()
                assert await stream.receive_bytes() == bytes([49])


@pytest.mark.parametrize("configured", [False, True])
async def test_ui_origin_and_stale_cancel(configured):
    allowed = "https://operator.example"
    server = ui((allowed,) if configured else ())
    async with TestClient(TestServer(server.app)) as client:
        own = str(client.make_url("/").origin())
        for origin in [None, "https://other.example", own if configured else allowed]:
            with pytest.raises(WSServerHandshakeError) as failed:
                await client.ws_connect("/ws", origin=origin)
            assert failed.value.status == 403
        async with client.ws_connect("/ws", origin=allowed if configured else own) as ws:
            assert (await ws.receive_json())["tasks"] == []
            await ws.send_json({"type": "cancel_motion", "task_id": "old"})
            assert await ws.receive_json() == {
                "type": "cancel_result",
                "task_id": "old",
                "result": {"status": "idle"},
            }
            server.tasks.cancel_current.assert_awaited_once_with(announce=True, task_id="old")


async def test_slow_client_disconnects_and_reconnects_with_current_speech(monkeypatch):
    import nurse_conversation.ui.server as module

    monkeypatch.setattr(module, "MAX_CLIENT_EVENTS", 3)
    server = ui()
    async with asyncio.timeout(3), TestClient(TestServer(server.app)) as client:
        origin = str(client.make_url("/").origin())
        async with (
            client.ws_connect("/ws", origin=origin) as slow,
            client.ws_connect("/ws", origin=origin) as fast,
        ):
            await slow.receive_json()
            await fast.receive_json()
            first = next(iter(server.clients))
            blocked = asyncio.Event()
            send = web.WebSocketResponse.send_json

            async def send_json(ws, data, **kwargs):
                if ws is first and data["type"] == "event":
                    blocked.set()
                    await asyncio.Future()
                await send(ws, data, **kwargs)

            monkeypatch.setattr(web.WebSocketResponse, "send_json", send_json)
            for event in [
                events.UserSpeechStarted(),
                *[events.MotionProgress("t", "", 0.1, 0.0) for _ in range(5)],
                events.UserSpeechEnded(),
            ]:
                server.bus.publish(event)
                assert (await fast.receive_json())["event"]["kind"] == type(event).__name__
            assert blocked.is_set() and first not in server.clients
            while (message := await slow.receive()).type == WSMsgType.TEXT:
                pass  # A frame already handed to the transport can arrive before EOF.
            assert message.type in {WSMsgType.CLOSED, WSMsgType.ERROR, WSMsgType.CLOSE}
            async with client.ws_connect("/ws", origin=origin) as reconnected:
                assert (await reconnected.receive_json())["speech"] == {
                    "user": False,
                    "assistant": False,
                }


@pytest.fixture
def browser():
    ctx = quickjs.Context()
    ctx.eval("""
        class Element {
          constructor() { this.children = []; this.handlers = {}; this.classList = { toggle() {}, add() {} }; }
          get lastElementChild() { return this.children[this.children.length-1] || this; }
          get firstElementChild() { return this.children[0]; }
          addEventListener(name, fn) { this.handlers[name] = fn; }
          append(...children) { this.children.push(...children); }
          replaceChildren(...children) { this.children = children; }
          setAttribute() {}
        }
        const elements = new Map();
        const document = { getElementById(id) { if (!elements.has(id)) elements.set(id, new Element()); return elements.get(id); },
                           createElement() { return new Element(); }};
        const location = {protocol: 'http:', host: 'localhost'};
        const setTimeout = () => {};
        class WebSocket { static get OPEN() { return 1; } constructor() { this.readyState = 1; this.messages = []; } send(msg) { this.messages.push(msg); } }
    """)
    ctx.eval(
        (
            Path(__file__).resolve().parents[1] / "src/nurse_conversation/ui/static/app.js"
        ).read_text()
    )
    return ctx.eval


def test_browser_reconnect_keeps_draft_and_restores_speech(browser):
    browser(
        'ws.readyState = 3; ws.onclose(); $("text").value = "停"; $("composer").handlers.submit({preventDefault(){}})'
    )
    assert browser('$("send").disabled && $("text").value === "停" && ws.messages.length === 0')
    browser('setSpeech("user", true); ws.readyState = 1')
    browser("applySnapshot(" + json.dumps(ui().snapshot()) + ")")
    assert browser('!state.speech.user && !$("send").disabled && $("cancel").disabled')
    assert browser('$("text").value === "停" && ws.messages.length === 0')


def test_browser_keeps_live_task_through_fifty_rejections(browser):
    browser('applyEvent({kind:"MotionStarting", task_id:"active", side:"", motion:"wave", t:1})')
    browser(
        'for(let i=0;i<51;i++) applyEvent({kind:"MotionRejected",task_id:String(i),motion:"salute",side:"right",reason:"busy",message:"occupied",started_at:2,t:3})'
    )
    assert browser(
        'activeTask().task_id === "active" && !$("cancel").disabled && state.tasks.size === 51'
    )
    assert (
        browser(
            'JSON.stringify([state.tasks.get("50").side,state.tasks.get("50").reason,state.tasks.get("50").started_at])'
        )
        == '["right","busy",2]'
    )
    browser('$("cancel").handlers.click()')
    assert json.loads(browser("ws.messages[0]")) == {"type": "cancel_motion", "task_id": "active"}


@pytest.mark.parametrize("configured", [True, False])
async def test_camera_memory_and_ack_protocol(configured):
    server = ui()
    fact = ports.MemoryFact("a123", "阿姨", 1.0)
    server.memory = SimpleNamespace(facts=lambda: [fact])
    jpeg = b"\xff\xd8image\xff\xd9"
    capture_id = server.captures.put(jpeg)
    calls = [dict(call_id="c", reason="摔倒", urgency="urgent", created_at=1.0, delivered=True)]
    if configured:
        server.assistance = SimpleNamespace(
            open_calls=lambda: calls, acknowledge=AsyncMock(return_value={"status": "acknowledged"})
        )
    async with TestClient(TestServer(server.app)) as client:
        image = await client.get(f"/camera/{capture_id}.jpg")
        assert (
            await image.read() == jpeg
            and image.content_type == "image/jpeg"
            and image.headers["Cache-Control"] == "no-store"
        )
        assert (await client.get("/camera/missing.jpg")).status == 404
        async with client.ws_connect("/ws", origin=str(client.make_url("/").origin())) as ws:
            snap = await ws.receive_json()
            assert snap["memory"] == [dict(fact_id="a123", text="阿姨", created_at=1.0)]
            assert snap["caregiver_calls"] == (calls if configured else [])
            await ws.send_json({"type": "caregiver_ack", "call_id": "c"})
            assert await ws.receive_json() == {
                "type": "caregiver_ack_result",
                "call_id": "c",
                "result": {"status": "acknowledged" if configured else "unknown"},
            }


def test_browser_replaces_asr_hypothesis(browser):
    for text in ("北", "别动", "别动左手"):
        update = events.TranscriptDelta("user", "turn", text, False, replace=True)
        browser(f"applyEvent({json.dumps(events.to_json(update))})")
        assert browser('state.items.get("turn").body.textContent') == text
