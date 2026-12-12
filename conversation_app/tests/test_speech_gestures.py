import asyncio
from dataclasses import replace
import json
from time import monotonic
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from nurse_conversation import events, ports, speech_gestures
from nurse_conversation.audio.stream import AudioStream
from nurse_conversation.backends.qwen import QwenBackend
from nurse_conversation.backends.tencent_tts import TencentTts
from nurse_conversation.conversation_handler import ConversationHandler
from nurse_conversation.event_bus import EventBus
from nurse_conversation.speech import SpeechPlayback
from nurse_conversation.task_manager import TaskManager
from nurse_conversation.tools.registry import ToolRegistry


@pytest.fixture
def bus():
    return EventBus()


@pytest.fixture
async def output(request, monkeypatch, bus):
    if getattr(request, "param", None) == "qwen":
        return QwenBackend(SimpleNamespace(omni=False), "", "")
    if getattr(request, "param", None) == "tencent":
        monkeypatch.setattr("nurse_conversation.audio.stream.sd.RawStream", Mock())
        return AudioStream("", "", bus, False)
    return SimpleNamespace(last_output=monotonic())


@pytest.fixture
async def session(monkeypatch, bus, output):
    monkeypatch.setattr(speech_gestures, "LEAD_IN", 0.01)
    state = Mock()
    state.latest.return_value = ports.RobotState("idle", "", "", 0)
    player = Mock()
    player.guard.ready.return_value = True
    started, stopped, submitted, release, settled = (asyncio.Event() for _ in range(5))
    release.set()
    settled.set()
    handle = Mock()
    handle.authorize.side_effect = lambda *_: started.set()
    handle.revoke.side_effect = stopped.set

    async def finish():
        await stopped.wait()
        await settled.wait()
        return ports.MotionResult(False, "canceled", "")

    async def submit(*args):
        submitted.set()
        await release.wait()
        return handle

    handle.result = finish
    player.submit = AsyncMock(side_effect=submit)
    explicit = Mock(submit=AsyncMock(return_value=Mock(
        started=AsyncMock(return_value=None), result=AsyncMock(return_value=ports.MotionResult(True, "ok", ""))
    )))
    tasks = TaskManager({"wave": explicit}, bus, 0.8, AsyncMock(), state)
    tasks.gestures = speech_gestures.SpeechGestures(tasks, player, output)
    try:
        async with asyncio.timeout(5):
            yield SimpleNamespace(
                bus=bus, tasks=tasks, player=player, explicit=explicit, handle=handle, state=state,
                started=started, stopped=stopped, submitted=submitted, release=release, settled=settled,
            )
    finally:
        release.set()
        settled.set()
        await tasks.close()


@pytest.mark.parametrize("backend", ["qwen", "pipeline", "chat", "scripted", "realtime"])
def test_only_nurse_voice(backend):
    for profile in ("nurse", "basic", "demo", "pipeline"):
        for text in (True, False):
            config = SimpleNamespace(profile=profile, backend=backend, text_mode=text)
            assert speech_gestures.enabled(config) == (profile == "nurse" and not text and backend in {"qwen", "pipeline"})
    assert not set(speech_gestures.MOTIONS).intersection(ports.CARE_MOTIONS)


@pytest.mark.parametrize("output", ["qwen"], indirect=True)
@pytest.mark.parametrize("interrupt", [False, True])
async def test_qwen_first_completed_write_and_end(session, output, interrupt):
    backend = output
    written = asyncio.Event()
    async def write(pcm):
        await written.wait()

    backend.audio = SimpleNamespace(write=write, drain=AsyncMock(), clear=AsyncMock(), close=AsyncMock())
    handler = ConversationHandler(backend, None, None, session.bus, None)
    downlink = asyncio.create_task(handler._downlink())
    backend.play_task = asyncio.create_task(backend._play())
    try:
        backend.inbox.put_nowait(ports.Transcript("assistant", "message", "你好", True))
        backend.playback.put_nowait((backend.turn, bytes(960)))
        await asyncio.sleep(0.04)
        session.player.submit.assert_not_awaited()
        assert backend.last_output == 0
        written.set()
        await session.started.wait()
        if interrupt:
            await backend.interrupt()
        else:
            backend.playback.put_nowait((backend.turn, None))
        await session.stopped.wait()
        if not interrupt:
            backend.audio.drain.assert_awaited_once()
        session.tasks.inject.assert_not_awaited()
    finally:
        downlink.cancel()
        await asyncio.gather(downlink, return_exceptions=True)
        await backend.close()


@pytest.mark.parametrize("output", ["tencent"], indirect=True)
@pytest.mark.parametrize("interrupt", [False, True])
async def test_deepseek_tencent_pcm_until_drained(session, output, interrupt, tencent_pipeline, chat_service, stream):
    allow_pcm = asyncio.Event()
    queued = asyncio.Event()
    session.bus.add_listener(lambda event: queued.set() if isinstance(event, events.AssistantSpeechStarted) else None)
    pcm = b"\x04\x00" * 480

    async def synth(params, socket):
        await allow_pcm.wait()
        await socket.send_bytes(pcm * 2)

    playback = SpeechPlayback(TencentTts("123", "id", "key").speak, output, session.bus)
    async with tencent_pipeline(synth, playback=playback) as (backend, _, _, incoming):
        await backend.send_text("聊聊今天")
        await chat_service[1].get()
        arguments = json.dumps({"language": "zh-CN", "text": "我们慢慢聊。"})
        call = {"index": 0, "id": "voice", "function": {"name": "speak", "arguments": arguments}}
        await chat_service[2].put(stream({"tool_calls": [call]}, "tool_calls"))
        tool = await anext(incoming)
        ctx = SimpleNamespace(speech=playback)
        say = asyncio.create_task(ToolRegistry(["speak"]).call(ctx, tool.name, tool.arguments))
        await asyncio.sleep(0.04)
        session.player.submit.assert_not_awaited()
        allow_pcm.set()
        await queued.wait()
        assert output.playing and output.last_output == 0
        sink = bytearray(len(pcm))
        output._callback(bytes(len(pcm)), sink, 480, None, None)
        assert sink == pcm and output.last_output > 0
        await session.started.wait()
        assert not say.done()
        if interrupt:
            assert playback.interrupt()
        else:
            output._callback(bytes(len(pcm)), sink, 480, None, None)
        assert (await say)["status"] == ("interrupted" if interrupt else "spoken")
        assert not output.playing
        await session.stopped.wait()
        session.tasks.inject.assert_not_awaited()


async def test_stalled_pcm_skips_dispatch_and_revokes_active(session, output):
    output.last_output = 0
    session.bus.publish(events.AssistantSpeechStarted())
    await asyncio.sleep(0.04)
    session.player.submit.assert_not_awaited()
    session.bus.publish(events.AssistantSpeechEnded(False))
    output.last_output = monotonic()
    session.bus.publish(events.AssistantSpeechStarted())
    await session.started.wait()
    await asyncio.wait_for(session.stopped.wait(), 1)


async def test_output_gap_during_startup_invalidates_lease(session, output):
    session.release.clear()
    session.bus.publish(events.AssistantSpeechStarted())
    await session.submitted.wait()
    output.last_output = 0
    await asyncio.sleep(0.08)
    output.last_output = monotonic()
    session.release.set()
    await session.stopped.wait()
    session.handle.authorize.assert_not_called()


async def test_explicit_does_not_wait_for_unleased_spawn(session):
    session.release.clear()
    explicit_handle = session.explicit.submit.return_value
    canceled = asyncio.Event()
    explicit_handle.cancel = AsyncMock(side_effect=canceled.set)

    async def finished():
        await canceled.wait()
        return ports.MotionResult(False, "canceled", "stopped")

    explicit_handle.result = finished
    session.bus.publish(events.AssistantSpeechStarted())
    await session.submitted.wait()
    assert (await session.tasks.start_motion("wave", ""))["status"] == "accepted"
    assert (await session.tasks.cancel_current(False))["status"] == "canceled"
    explicit_handle.cancel.assert_awaited_once()
    session.release.set()
    await session.stopped.wait()
    session.handle.authorize.assert_not_called()


@pytest.mark.parametrize("blocked", ["operator", "owner", "stop_unconfirmed"])
async def test_priority_rechecks_after_stop(session, blocked):
    session.settled.clear()
    if blocked == "stop_unconfirmed":
        async def unconfirmed():
            await session.settled.wait()
            return ports.MotionResult(False, "unconfirmed", "feedback lost")

        session.handle.result = unconfirmed
    session.bus.publish(events.AssistantSpeechStarted())
    await session.started.wait()
    explicit = asyncio.create_task(session.tasks.start_motion("wave", ""))
    await session.stopped.wait()
    if blocked == "operator":
        session.bus.publish(events.DriveStatus("disable", "enabled", "enabled", False, "pending"))
    if blocked == "owner":
        session.player.guard.ready.return_value = False
    session.settled.set()
    result = await explicit
    assert result["status"] == ("unconfirmed" if blocked == "stop_unconfirmed" else "rejected")
    session.explicit.submit.assert_not_awaited()


async def test_unconfirmed_stop_requires_operator_cycle_and_new_request(session):
    publish = session.bus.publish
    off = events.DriveStatus("off", "disabled", "disabled", False, "confirmed", ("left", "right"))
    on = events.DriveStatus("on", "enabled", "enabled", True, "confirmed", ("left", "right"))
    session.handle.result = AsyncMock(return_value=ports.MotionResult(False, "unconfirmed", "lost"))
    publish(events.AssistantSpeechStarted())
    await session.started.wait()

    async def blocked():
        assert (await session.tasks.start_motion("wave", ""))["status"] == "unconfirmed"
        session.explicit.submit.assert_not_awaited()

    await blocked()
    for invalid in (replace(off, matched=("left",)), replace(off, right="unknown"),
                    replace(off, feedback_only=True), replace(off, status="pending")):
        publish(invalid)
        publish(on)
        await blocked()
    publish(off)
    await blocked()
    publish(replace(on, request_id=off.request_id))
    await blocked()
    publish(replace(off, request_id="new-off"))
    for invalid in (replace(on, matched=("right",)), replace(on, status="unconfirmed"),
                    replace(on, feedback_only=True), replace(on, left="disabled")):
        publish(invalid)
        await blocked()
    session.player.guard.ready.return_value = False
    publish(on)
    await blocked()
    session.player.guard.ready.return_value = True
    session.state.latest.return_value = ports.RobotState("executing", "pose_home", "other", 0)
    await blocked()
    session.state.latest.return_value = ports.RobotState("idle", "", "", 0)
    await asyncio.sleep(0)
    session.player.submit.assert_awaited_once()
    session.handle.authorize.assert_called_once()
    session.explicit.submit.assert_not_awaited()
    assert (await session.tasks.start_motion("wave", ""))["status"] == "accepted"
    session.explicit.submit.assert_awaited_once()


async def test_short_listening_disabled_busy_or_cooldown(session):
    publish = session.bus.publish
    publish(events.AssistantSpeechStarted())
    publish(events.AssistantSpeechEnded(False))
    publish(events.UserSpeechStarted())
    publish(events.AssistantSpeechStarted())
    publish(events.UserSpeechEnded())
    session.player.guard.ready.return_value = False
    publish(events.AssistantSpeechStarted())
    session.player.guard.ready.return_value = True
    session.state.latest.return_value = ports.RobotState("executing", "pose_home", "other", 0)
    publish(events.AssistantSpeechStarted())
    session.state.latest.return_value = ports.RobotState("idle", "", "", 0)
    await asyncio.sleep(0.04)
    session.player.submit.assert_not_awaited()
    publish(events.AssistantSpeechStarted())
    await session.started.wait()
    publish(events.DriveStatus("disable", "enabled", "enabled", False, "pending"))
    await session.stopped.wait()
    publish(events.DriveStatus("enable", "enabled", "enabled", True, "confirmed"))
    publish(events.AssistantSpeechStarted())
    await asyncio.sleep(0.04)
    session.player.submit.assert_awaited_once()
    assert not session.tasks.history


@pytest.mark.parametrize("event", [
    events.AssistantSpeechEnded(True), events.AssistantSpeechEnded(False),
    events.DriveStatus("disable", "enabled", "enabled", False, "pending"),
    events.UserSpeechStarted(), events.BackendStatus(False, ""),
])
async def test_no_late_authorization_during_spawn(session, event):
    session.release.clear()
    session.bus.publish(events.AssistantSpeechStarted())
    await session.submitted.wait()
    session.bus.publish(event)
    session.release.set()
    await session.stopped.wait()
    session.handle.authorize.assert_not_called()


@pytest.mark.parametrize("cancel", [False, True])
async def test_explicit_waits_for_stop_and_cancel_wins(session, cancel):
    session.settled.clear()
    session.bus.publish(events.AssistantSpeechStarted())
    await session.started.wait()
    explicit = asyncio.create_task(session.tasks.start_motion("wave", ""))
    await session.stopped.wait()
    session.explicit.submit.assert_not_awaited()
    if cancel:
        request = asyncio.create_task(session.tasks.cancel_current(False))
        await asyncio.sleep(0)
    session.settled.set()
    if cancel:
        assert (await request)["status"] == (await explicit)["status"] == "canceled"
        session.explicit.submit.assert_not_awaited()
    else:
        assert (await explicit)["status"] == "accepted"
        session.explicit.submit.assert_awaited_once()
