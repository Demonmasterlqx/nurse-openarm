import asyncio
from dataclasses import asdict
from pathlib import Path
from unittest.mock import AsyncMock

import aiohttp
import pytest
from nurse_conversation import events, ports
from nurse_conversation.conversation_handler import ConversationHandler
from nurse_conversation.event_bus import EventBus
from nurse_conversation.profile import load_profile
from nurse_conversation.task_manager import TaskManager
from nurse_conversation.tools import wave
from nurse_conversation.tools.core import ToolContext
from nurse_conversation.tools.registry import ToolRegistry
from nurse_conversation.ui.server import UiServer

PROFILES = Path(__file__).resolve().parents[1] / "profiles"
PROFILE = load_profile(PROFILES, "nurse")
SESSION = ports.SessionConfig("instructions", [], "", "hello")
OK = ports.MotionResult(True, "ok", "")
CANCELED = ports.MotionResult(False, "canceled", "stopped")


class FakeHandle:
    def __init__(self, early):
        self.early = early
        self.outcome = asyncio.get_running_loop().create_future()
        self.cancel_requested = asyncio.Event()

    async def started(self):
        return self.early

    async def result(self):
        return await self.outcome

    async def cancel(self):
        self.cancel_requested.set()


class FakeMotion:
    def __init__(self, early=None):
        self.early = early

    async def submit(self, goal, on_feedback):
        self.goal = goal
        self.handle = FakeHandle(self.early)
        if self.early is None:
            on_feedback(ports.MotionFeedback("entering", 0.1, 1.0))
        return self.handle


class FakeState:
    def latest(self):
        return ports.RobotState("idle", "", "", "", 0.0)


class FakeBackend:
    def __init__(self):
        self.queue = asyncio.Queue()
        self.inject = AsyncMock()
        self.interrupt = AsyncMock()
        self.send_tool_result = AsyncMock()
        self.send_text = AsyncMock()
        self.connect = AsyncMock()

    async def events(self):
        while (event := await self.queue.get()) is not None:
            yield event


class FakeAudio:
    playing = False

    async def frames(self):
        await asyncio.Future()
        yield b""

    async def play(self, pcm):
        self.playing = True

    def clear(self):
        self.playing = False


def test_profile_and_registry():
    assert PROFILE.instructions.startswith("## 身份") and PROFILE.speed_scale == 0.8
    registry = ToolRegistry(PROFILE.tools)
    assert registry.names() == PROFILE.tools == [s["name"] for s in registry.schemas()]
    assert "hug" in load_profile(PROFILES, "demo").tools and "hug" not in registry.names()
    with pytest.raises(ValueError, match="unknown"):
        ToolRegistry(["missing"])
    with pytest.raises(ValueError, match="duplicate"):
        ToolRegistry(["wave", "wave"])


@pytest.mark.parametrize(
    "before,after",
    [
        ("+++", "++"),
        ("schema_version = 1", "schema_version = 2"),
        ("schema_version = 1", "schema_version = true"),
        ('tools = ["wave"]', ""),
        ('tools = ["wave"]', 'tools = "wave"'),
        ('tools = ["wave"]', "tools = [3]"),
        ("speed_scale = 1", "speed_scale = 0"),
        ("speed_scale = 1", "speed_scale = 1.1"),
        ("speed_scale = 1", "speed_scale = true"),
        ("speed_scale = 1", "speed_scale = ["),
        ("body", ""),
        ("speed_scale = 1", "speed_scale = 1\nother = 1"),
        ("speed_scale = 1", "speed_scale = 1\nvoice = 4"),
    ],
)
def test_invalid_profile(tmp_path, before, after):
    text = '+++\nschema_version = 1\ntools = ["wave"]\nspeed_scale = 1\n+++\nbody'
    text = text.replace(before, after)
    (tmp_path / "test").mkdir()
    (tmp_path / "test/profile.md").write_text(text)
    with pytest.raises(ValueError):
        load_profile(tmp_path, "test")


def test_discovery_names(monkeypatch):
    monkeypatch.setattr(
        wave,
        "WaveAgain",
        type("WaveAgain", (wave.Wave,), {"__module__": wave.__name__}),
        raising=False,
    )
    with pytest.raises(ValueError, match="duplicate"):
        ToolRegistry(["wave"])
    monkeypatch.setattr(wave.Wave, "name", "wrong")
    with pytest.raises(ValueError, match="module"):
        ToolRegistry(["wave"])


async def test_schema_errors():
    registry = ToolRegistry(PROFILE.tools)
    for name, args in [
        ("hug", {}),
        ("missing", {}),
        ("salute", {}),
        ("salute", {"side": "up"}),
        ("wave", {"speed_scale": 2}),
    ]:
        assert "error" in await registry.call(None, name, args)


@pytest.mark.parametrize("error", ["busy", "not_owner", "safety_check_failed"])
async def test_early_result(error):
    bus = EventBus()
    queue = bus.subscribe()
    motion = FakeMotion(ports.MotionResult(False, error, "reason"))
    tasks = TaskManager(motion, bus, 0.8)
    inject = AsyncMock()
    tasks.bind_inject(inject)
    assert await tasks.start_motion("wave", "") == dict(
        status="rejected", reason=error, message="reason"
    )
    assert isinstance(queue.get_nowait(), events.MotionRejected)
    assert tasks.status()["status"] == "rejected" and "handle" not in tasks.status()
    if error == "safety_check_failed":
        assert isinstance(queue.get_nowait(), events.SafetyTriggered)
        assert inject.await_args.args[1] is True
    else:
        inject.assert_not_awaited()
    assert queue.empty()


@pytest.mark.parametrize(
    "result,announce,event,respond",
    [
        (OK, False, events.MotionCompleted, False),
        (
            ports.MotionResult(False, "controller_failed", "left"),
            False,
            events.MotionFailed,
            True,
        ),
        (CANCELED, False, events.MotionCanceled, False),
        (CANCELED, True, events.MotionCanceled, True),
    ],
)
async def test_task_events(result, announce, event, respond):
    motion, bus = FakeMotion(), EventBus()
    queue, inject = bus.subscribe(), AsyncMock()
    tasks = TaskManager(motion, bus, 0.8)
    tasks.bind_inject(inject)
    assert tasks.status() == {"status": "none"}
    started = await tasks.start_motion("wave", "")
    task_id = started["task_id"]
    assert started["status"] == "accepted" and motion.goal == ports.MotionGoal(
        "wave", "", 0.8, task_id
    )
    assert isinstance(queue.get_nowait(), events.MotionAccepted)
    assert isinstance(queue.get_nowait(), events.MotionProgress)
    if result == CANCELED:
        cancel = asyncio.create_task(tasks.cancel_current(announce))
        await motion.handle.cancel_requested.wait()
        assert not cancel.done()
    motion.handle.outcome.set_result(result)
    assert isinstance(await asyncio.wait_for(queue.get(), 1), event)
    if result == CANCELED:
        assert await cancel == {"status": "canceled", "task_id": task_id}
    assert inject.await_args.args[1] is respond
    assert tasks.snapshot()[0]["finished_at"] and await tasks.cancel_current(False) == {
        "status": "idle"
    }


@pytest.mark.parametrize("local", [False, True])
async def test_handler_interrupt_during_slow_tool(local):
    bus, motion, audio, backend = EventBus(), FakeMotion(), FakeAudio(), FakeBackend()
    queue = bus.subscribe()
    tasks = TaskManager(motion, bus, 0.8)
    tasks.bind_inject(backend.inject)
    await tasks.start_motion("wave", "")
    ctx = ToolContext(tasks, FakeState(), None)
    handler = ConversationHandler(backend, audio, ToolRegistry(PROFILE.tools), ctx, bus, SESSION)
    runner = asyncio.create_task(handler.run())
    await handler.connected.wait()
    await backend.queue.put(ports.AudioOut(b"voice"))
    while not isinstance(await queue.get(), events.AssistantSpeechStarted):
        pass
    if local:
        bus.publish(events.UserSpeechStarted())
    else:
        await backend.queue.put(ports.SpeechStarted())
    while not isinstance(e := await queue.get(), events.AssistantSpeechEnded):
        pass
    assert e.interrupted and not audio.playing and not motion.handle.cancel_requested.is_set()
    backend.interrupt.assert_awaited_once()
    await backend.queue.put(ports.ToolCall("1", "cancel_motion", {}))
    await motion.handle.cancel_requested.wait()
    await backend.queue.put(ports.Transcript("user", "two", "continue", True))
    while not isinstance(await asyncio.wait_for(queue.get(), 1), events.TranscriptDelta):
        pass
    backend.send_tool_result.assert_not_awaited()
    await handler.send_text("hi")
    backend.send_text.assert_awaited_once_with("hi")
    motion.handle.outcome.set_result(CANCELED)
    while not isinstance(await queue.get(), events.ToolCallFinished):
        pass
    await backend.queue.put(None)
    await runner
    assert backend.inject.await_args_list[0].args == ("hello", True)


async def test_ui(unused_tcp_port):
    motion, bus, state, backend = FakeMotion(), EventBus(), FakeState(), FakeBackend()
    tasks = TaskManager(motion, bus, 1.0)
    tasks.bind_inject(backend.inject)
    handler = ConversationHandler(
        backend,
        None,
        ToolRegistry(PROFILE.tools),
        ToolContext(tasks, state, None),
        bus,
        SESSION,
    )
    ui = UiServer("127.0.0.1", unused_tcp_port, bus, handler, tasks, state, PROFILE, "fake", True)
    async with asyncio.TaskGroup() as group:
        server = group.create_task(ui.run())
        group.create_task(handler.run())
        await handler.connected.wait()
        for i in range(201):
            await handler.send_text(str(i))
        started = await tasks.start_motion("wave", "")
        async with asyncio.timeout(2):
            while True:
                try:
                    _, connection = await asyncio.open_connection("127.0.0.1", unused_tcp_port)
                except ConnectionRefusedError:
                    await asyncio.sleep(0.01)
                else:
                    connection.close()
                    await connection.wait_closed()
                    break
        async with (
            aiohttp.ClientSession() as client,
            client.ws_connect(f"http://127.0.0.1:{unused_tcp_port}/ws") as ws,
        ):
            s = await ws.receive_json()
            assert set(s) == {
                "type",
                "profile",
                "backend",
                "text_mode",
                "robot",
                "tasks",
                "transcript",
            }
            assert s["profile"] == dict(name="nurse", tools=PROFILE.tools, speed_scale=0.8)
            assert (
                s["backend"] == dict(name="fake", connected=True, detail="")
                and s["type"] == "snapshot"
            )
            assert (
                s["text_mode"]
                and s["robot"] == asdict(state.latest())
                and s["tasks"] == tasks.snapshot()
            )
            assert [e["text"] for e in s["transcript"]] == list(map(str, range(1, 201)))
            for msg in ("{}", "42", "bad", '{"type":"foo"}', '{"type":"text"}'):
                await ws.send_str(msg)
                assert (await ws.receive_json())["type"] == "error"
            await ws.send_json({"type": "text", "text": "UI input"})
            assert (await ws.receive_json())["event"]["text"] == "UI input"
            await ws.send_json({"type": "cancel_motion"})
            await motion.handle.cancel_requested.wait()
            motion.handle.outcome.set_result(CANCELED)
            e = (await ws.receive_json())["event"]
            assert e["kind"] == "MotionCanceled" and e["task_id"] == started["task_id"]
            assert backend.inject.await_args.args[1] is True
        await backend.queue.put(None)
        server.cancel()


def test_config(tmp_path, monkeypatch):
    from nurse_conversation.config import load_config

    monkeypatch.chdir(tmp_path)
    for key in (
        "NURSE_BACKEND",
        "NURSE_PROFILE",
        "UI_PORT",
        "REALTIME_WS_URL",
        "PIPELINE_ASR_URL",
    ):
        monkeypatch.delenv(key, raising=False)
    (tmp_path / ".env").write_text("NURSE_PROFILE=demo\nUI_PORT=9001\nNURSE_BACKEND=realtime\n")
    with pytest.raises(ValueError, match="REALTIME_WS_URL"):
        load_config([])
    with pytest.raises(ValueError, match="pipeline"):
        load_config(["--backend", "pipeline"])
    config = load_config(["--backend", "scripted", "--ui-port", "9002", "--text", "--no-ui"])
    assert (
        config.text_mode and not config.ui and config.profile == "demo" and config.ui_port == 9002
    )
    assert config.profiles_dir == PROFILES


async def test_concurrent_cancel_keeps_first_initiator():
    motion, inject = FakeMotion(), AsyncMock()
    tasks = TaskManager(motion, EventBus(), 1.0)
    tasks.bind_inject(inject)
    await tasks.start_motion("wave", "")
    motion.handle.cancel = AsyncMock(wraps=motion.handle.cancel)
    tool = asyncio.create_task(tasks.cancel_current(False))
    await motion.handle.cancel_requested.wait()
    operator = asyncio.create_task(tasks.cancel_current(True))
    motion.handle.outcome.set_result(CANCELED)
    assert (await tool) == (await operator)
    motion.handle.cancel.assert_awaited_once()
    inject.assert_awaited_once_with("wave 已取消", False)
