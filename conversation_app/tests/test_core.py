import asyncio
from dataclasses import asdict
from pathlib import Path
from unittest.mock import AsyncMock, Mock

import aiohttp
import pytest
from nurse_conversation import events, ports
from nurse_conversation.captures import CaptureLog
from nurse_conversation.conversation_handler import ConversationHandler
from nurse_conversation.event_bus import EventBus
from nurse_conversation.profile import load_profile
from nurse_conversation.speech import SpeechPlayback
from nurse_conversation.task_manager import TaskManager
from nurse_conversation.tools import wave
from nurse_conversation.tools.core import ToolContext
from nurse_conversation.tools.registry import ToolRegistry
from nurse_conversation.ui.server import UiServer

PROFILES = Path(__file__).resolve().parents[1] / "profiles"
PROFILE = load_profile(PROFILES, "nurse")
SESSION = ports.SessionConfig("instructions", [], "", "hello", True)
OK = ports.MotionResult(True, "ok", "")
CANCELED = ports.MotionResult(False, "canceled", "stopped")


def tool_context(tasks, state, bus):
    return ToolContext(tasks, state, bus, None, CaptureLog(), AsyncMock(), Mock(facts=lambda: []), None)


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
        return ports.RobotState("idle", "", "", 0.0)


class FakeBackend:
    def __init__(self):
        self.queue = asyncio.Queue()
        self.inject = AsyncMock()
        self.interrupt = AsyncMock()
        self.user_speech = AsyncMock()
        self.send_tool_result = AsyncMock()
        self.send_text = AsyncMock()
        self.connect = AsyncMock()

    async def events(self):
        while (event := await self.queue.get()) is not None:
            yield event


class FakeAudio:
    def start(self):
        pass

    playing = False

    async def frames(self):
        await asyncio.Future()
        yield b""

    async def play(self, pcm):
        self.playing = True

    def clear(self):
        self.playing = False


def test_profile_and_registry():
    _, _, body = (PROFILES / "nurse/profile.md").read_text().split("+++", 2)
    assert PROFILE.instructions == body.strip() and PROFILE.speed_scale == 0.8
    assert all("speak" in load_profile(PROFILES, name).tools for name in ("basic", "demo", "nurse"))
    assert PROFILE.wake_words == ["护士", "護士", "nurse"]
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
        ("speed_scale = 1", 'speed_scale = 1\nwake_words = "nurse"'),
        ("speed_scale = 1", 'speed_scale = 1\nwake_words = [" "]'),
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


@pytest.mark.parametrize("error", ["busy", "safety_check_failed"])
async def test_early_result(error):
    bus = EventBus()
    queue = bus.subscribe()
    motion = FakeMotion(ports.MotionResult(False, error, "reason"))
    inject = AsyncMock()
    tasks = TaskManager({"wave": motion}, bus, 0.8, inject)
    assert await tasks.start_motion("wave", "") == dict(
        status="rejected", reason=error, message="reason"
    )
    assert isinstance(queue.get_nowait(), events.MotionStarting)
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
    tasks = TaskManager({"wave": motion}, bus, 0.8, inject)
    assert tasks.status() == {"status": "none"}
    started = await tasks.start_motion("wave", "")
    task_id = started["task_id"]
    assert started["status"] == "accepted" and motion.goal == ports.MotionGoal(
        "wave", "", 0.8, task_id
    )
    assert isinstance(queue.get_nowait(), events.MotionStarting)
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
async def test_vad_alone_preserves_speech_and_motion(local):
    bus, motion, audio, backend = EventBus(), FakeMotion(), FakeAudio(), FakeBackend()
    queue = bus.subscribe()
    tasks = TaskManager({"wave": motion}, bus, 0.8, backend.inject)
    await tasks.start_motion("wave", "")
    ctx = tool_context(tasks, FakeState(), bus)
    async def synthesize(*args):
        yield b"voice"
        await asyncio.Future()

    ctx.speech = SpeechPlayback(synthesize, audio, bus)
    handler = ConversationHandler(backend, audio, ToolRegistry(PROFILE.tools), ctx, bus, SESSION)
    runner = asyncio.create_task(handler.run())
    await handler.connected.wait()
    await backend.queue.put(ports.ToolCall("voice", "speak", {"text": "Hello", "language": "en"}))
    while not isinstance(await queue.get(), events.AssistantSpeechStarted):
        pass
    if local:
        bus.publish(events.UserSpeechStarted())
        bus.publish(events.UserSpeechEnded())
    else:
        await backend.queue.put(ports.SpeechStarted())
    await backend.queue.put(ports.BackendError("processed"))
    while not isinstance(await queue.get(), events.ResponseError):
        pass
    assert audio.playing and not motion.handle.cancel_requested.is_set()
    backend.interrupt.assert_not_awaited()
    # Simulate the pipeline accepting an addressed call during this slow tool.
    assert ctx.speech.interrupt()
    while not isinstance(e := await queue.get(), events.AssistantSpeechEnded):
        pass
    assert e.interrupted and not audio.playing and not motion.handle.cancel_requested.is_set()
    await backend.queue.put(ports.ToolCall("1", "cancel_motion", {}))
    await motion.handle.cancel_requested.wait()
    await backend.queue.put(ports.Transcript("user", "two", "continue", True))
    while not isinstance(await asyncio.wait_for(queue.get(), 1), events.TranscriptDelta):
        pass
    backend.send_tool_result.assert_awaited_once_with("voice", {"status": "interrupted"})
    await handler.send_text("hi")
    backend.send_text.assert_awaited_once_with("hi")
    motion.handle.outcome.set_result(CANCELED)
    while not isinstance(await queue.get(), events.ToolCallFinished):
        pass
    await backend.queue.put(None)
    await runner
    assert backend.inject.await_args_list[0].args == ("hello", True)
    forwarded = [call.args for call in backend.user_speech.await_args_list]
    assert forwarded == ([(True,), (False,)] if local else [])


async def test_ui(unused_tcp_port):
    motion, bus, state, backend = FakeMotion(), EventBus(), FakeState(), FakeBackend()
    tasks = TaskManager({"wave": motion}, bus, 1.0, backend.inject)
    handler = ConversationHandler(
        backend,
        None,
        ToolRegistry(PROFILE.tools),
        tool_context(tasks, state, bus),
        bus,
        SESSION,
    )
    ui = UiServer(
        "127.0.0.1", unused_tcp_port, bus, handler, tasks, state, PROFILE, "fake", True, (),
        handler.ctx.memory, handler.ctx.captures, None
    )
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
            client.ws_connect(
                f"http://127.0.0.1:{unused_tcp_port}/ws",
                origin=f"http://127.0.0.1:{unused_tcp_port}",
            ) as ws,
        ):
            s = await ws.receive_json()
            assert set(s) == {
                "memory", "caregiver_calls",
                "type",
                "profile",
                "backend",
                "text_mode",
                "speech",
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
            await ws.send_json({"type": "cancel_motion", "task_id": started["task_id"]})
            await motion.handle.cancel_requested.wait()
            motion.handle.outcome.set_result(CANCELED)
            replies = [await ws.receive_json(), await ws.receive_json()]
            assert any(m.get("event", {}).get("kind") == "MotionCanceled" for m in replies)
            assert any(
                m.get("result") == {"status": "canceled", "task_id": started["task_id"]}
                for m in replies
            )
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
        "CHAT_BASE_URL",
    ):
        monkeypatch.delenv(key, raising=False)
    (tmp_path / ".env").write_text("NURSE_PROFILE=demo\nUI_PORT=9001\nNURSE_BACKEND=realtime\n")
    with pytest.raises(ValueError, match="REALTIME_WS_URL"):
        load_config(["--text"])
    with pytest.raises(ValueError, match="pipeline"):
        load_config(["--backend", "pipeline"])
    config = load_config(["--backend", "scripted", "--ui-port", "9002", "--text", "--no-ui"])
    assert (
        config.text_mode and not config.ui and config.profile == "demo" and config.ui_port == 9002
    )
    assert config.profiles_dir.resolve() == PROFILES


async def test_concurrent_cancel_keeps_first_initiator():
    motion, inject = FakeMotion(), AsyncMock()
    tasks = TaskManager({"wave": motion}, EventBus(), 1.0, inject)
    await tasks.start_motion("wave", "")
    motion.handle.cancel = AsyncMock(wraps=motion.handle.cancel)
    tool = asyncio.create_task(tasks.cancel_current(False))
    await motion.handle.cancel_requested.wait()
    operator = asyncio.create_task(tasks.cancel_current(True))
    motion.handle.outcome.set_result(CANCELED)
    assert (await tool) == (await operator)
    motion.handle.cancel.assert_awaited_once()
    inject.assert_awaited_once_with("wave 已取消", False)


@pytest.mark.parametrize("channel", ["text", "voice"])
async def test_handover_warns_before_user_confirmation(channel):
    from nurse_conversation.backends.scripted import ScriptedBackend

    bus, motion, backend = EventBus(), FakeMotion(), ScriptedBackend()
    tasks = TaskManager({"handover": motion}, bus, 0.8, backend.inject)
    demo = load_profile(PROFILES, "demo")
    handler = ConversationHandler(
        backend, None, ToolRegistry(demo.tools), tool_context(tasks, FakeState(), bus), bus, SESSION
    )
    queue = bus.subscribe()
    async with asyncio.timeout(2):
        runner = asyncio.create_task(handler.run())
        await handler.connected.wait()
        if channel == "voice":
            await backend.queue.put(ports.SpeechStarted("previous"))
            await backend.queue.put(ports.Transcript("user", "previous", "确认", False))
            while not (
                isinstance(event := await queue.get(), events.TranscriptDelta)
                and event.item_id == "previous"
            ):
                pass
        await handler.send_text("/handover side=left")
        while not isinstance(event := await queue.get(), events.ToolCallFinished):
            pass
        assert "定时松开" in event.result["message"]
        assert event.result["status"] == "awaiting_confirmation" and tasks.snapshot() == []
        await handler.send_text("确认右手递物")
        assert tasks.snapshot() == []
        if channel == "text":
            await handler.send_text("确认左手递物")
        else:
            # A late ASR final from before the prompt cannot authorize motion.
            await backend.queue.put(ports.Transcript("user", "previous", "确认左手递物。", True))
            while not (
                isinstance(event := await queue.get(), events.TranscriptDelta)
                and event.item_id == "previous"
            ):
                pass
            await asyncio.sleep(0)
            assert tasks.snapshot() == []
            await backend.queue.put(ports.SpeechStarted("u"))
            await backend.queue.put(ports.Transcript("user", "u", "确认左手递物。", True))
        while not isinstance(await queue.get(), events.MotionAccepted):
            pass
        assert motion.goal.motion == "handover" and motion.goal.side == "left"
        await handler.send_text("确认左手递物")
        assert len(tasks.snapshot()) == 1
        motion.handle.outcome.set_result(OK)
        await backend.close()
        await runner
        await tasks.close()


async def test_rejected_task_matches_snapshot():
    bus = EventBus()
    queue = bus.subscribe()
    tasks = TaskManager(
        {"salute": FakeMotion(ports.MotionResult(False, "busy", "occupied"))}, bus, 0.8, AsyncMock()
    )
    await tasks.start_motion("salute", "right")
    await queue.get()
    rejected = await queue.get()
    row = tasks.snapshot()[0]
    assert (row["side"], row["reason"], row["message"], row["started_at"], row["finished_at"]) == (
        rejected.side,
        rejected.reason,
        rejected.message,
        rejected.started_at,
        rejected.t,
    )


async def test_failed_cancel_send_can_be_retried_and_result_loss_is_terminal():
    motion, bus = FakeMotion(), EventBus()
    queue = bus.subscribe()
    tasks = TaskManager({"wave": motion}, bus, 0.8, AsyncMock())
    await tasks.start_motion("wave", "")
    motion.handle.cancel = AsyncMock(side_effect=[ports.MotionRequestNotSent("发送失败"), None])
    assert (await tasks.cancel_current(True))["status"] == "unconfirmed"
    stop = asyncio.create_task(tasks.cancel_current(False))
    async with asyncio.timeout(2):
        while motion.handle.cancel.await_count < 2:
            await asyncio.sleep(0)
        motion.handle.outcome.set_exception(ports.MotionUnconfirmed("执行未确认"))
        assert (await stop)["status"] == "unconfirmed"
        while not isinstance(event := await queue.get(), events.MotionFailed):
            pass
    assert event.reason == tasks.status()["status"] == "unconfirmed"
    assert await tasks.cancel_current(True) == {"status": "idle"}
    await tasks.close()


async def test_stop_without_terminal_result_is_unconfirmed(monkeypatch):
    import nurse_conversation.task_manager as manager

    monkeypatch.setattr(manager, "STOP_TIMEOUT", 0.03)
    motion = FakeMotion()
    inject = AsyncMock()
    tasks = TaskManager({"wave": motion}, EventBus(), 0.8, inject)
    await tasks.start_motion("wave", "")
    result = await tasks.cancel_current(True)
    assert result["status"] == "unconfirmed"
    inject.assert_awaited_once_with(f"wave {result['message']}", True)
    assert tasks.status()["status"] == "running"
    motion.handle.outcome.set_result(CANCELED)
    await asyncio.sleep(0)
    assert tasks.status()["status"] == "canceled"
    await tasks.close()


async def test_session_ready_starts_audio_and_recoverable_error_keeps_session():
    from unittest.mock import Mock

    backend, audio, bus = FakeBackend(), FakeAudio(), EventBus()
    ready = asyncio.Event()

    async def connect(session):
        await ready.wait()

    backend.connect = connect
    audio.start = Mock()
    handler = ConversationHandler(
        backend, audio, ToolRegistry([]), tool_context(None, FakeState(), bus), bus, SESSION
    )
    queue = bus.subscribe()
    runner = asyncio.create_task(handler.run())
    await asyncio.sleep(0)
    audio.start.assert_not_called()
    ready.set()
    await handler.connected.wait()
    audio.start.assert_called_once()
    await backend.queue.put(ports.BackendError("request refused"))
    while not isinstance(await asyncio.wait_for(queue.get(), 1), events.ResponseError):
        pass
    assert handler.connected.is_set()
    await backend.queue.put(ports.BackendError("1011 backend failure", fatal=True))
    with pytest.raises(ExceptionGroup):
        await runner
    assert (await queue.get()).detail == "1011 backend failure"


async def test_stalled_audio_send_expires_without_replay(monkeypatch):
    class Microphone(FakeAudio):
        async def frames(self):
            yield b"buffered"

    async def stalled(pcm):
        await asyncio.Future()

    monkeypatch.setattr(ports, "INPUT_BUFFER_SECONDS", 0.03)
    backend = FakeBackend()
    backend.send_audio = AsyncMock(side_effect=stalled)
    bus = EventBus()
    handler = ConversationHandler(
        backend, Microphone(), ToolRegistry([]), tool_context(None, FakeState(), bus), bus, SESSION
    )
    with pytest.raises(ExceptionGroup):
        await asyncio.wait_for(handler.run(), 1)
    backend.send_audio.assert_awaited_once()
    assert "上行超时" in handler.disconnect_detail


async def test_unknown_cancel_ack_is_not_resent():
    motion = FakeMotion()
    tasks = TaskManager({"wave": motion}, EventBus(), 0.8, AsyncMock())
    await tasks.start_motion("wave", "")
    motion.handle.cancel = AsyncMock(side_effect=ports.MotionUnconfirmed("取消应答未确认"))
    first = await tasks.cancel_current(True)
    assert first["status"] == "unconfirmed" and await tasks.cancel_current(False) == first
    motion.handle.cancel.assert_awaited_once()
    motion.handle.outcome.set_result(CANCELED)
    await asyncio.sleep(0)
    assert tasks.status()["status"] == "canceled"
    await tasks.close()


def test_task_manager_requires_result_reporter_at_construction():
    with pytest.raises(TypeError, match="inject"):
        TaskManager({}, EventBus(), 0.8)


async def test_task_manager_routes_by_goal_name():
    care, skill = FakeMotion(), FakeMotion()
    tasks = TaskManager({"wave": care, "pose_home": skill}, EventBus(), 0.8, AsyncMock())
    with pytest.raises(KeyError, match="unknown"):
        await tasks.start_motion("unknown", "left")
    assert not tasks.snapshot()
    for motion, side, port in [("wave", "", care), ("pose_home", "both", skill)]:
        accepted = await tasks.start_motion(motion, side)
        assert port.goal == ports.MotionGoal(motion, side, 0.8, accepted["task_id"])
        port.handle.outcome.set_result(OK)
    await asyncio.sleep(0)
    assert [row["status"] for row in tasks.snapshot()] == ["succeeded", "succeeded"]
    await tasks.close()
