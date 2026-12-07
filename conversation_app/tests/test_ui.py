import asyncio
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
import quickjs
from aiohttp import WSServerHandshakeError, WSMsgType, web
from aiohttp.test_utils import TestClient, TestServer

from nurse_conversation import events, ports
from nurse_conversation.captures import CaptureLog
from nurse_conversation.event_bus import EventBus
from nurse_conversation.profile import load_profile
from nurse_conversation.ui.server import UiServer


def ui(origins=()):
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
        origins, SimpleNamespace(facts=lambda: []), CaptureLog(), None,
    )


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
