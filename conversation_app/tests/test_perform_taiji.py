import asyncio
import json
import signal
from unittest.mock import AsyncMock, Mock

import pytest
from test_pipeline import tool_round
from test_qwen import local_config as local_config, next_event, qwen as qwen

from nurse_conversation import ports
from nurse_conversation.backends.qwen import explicit_command
from nurse_conversation.config import load_config
from nurse_conversation.event_bus import EventBus
from nurse_conversation.main import enabled_profile, make_backend
from nurse_conversation.profile import make_session
from nurse_conversation.robot.care_player import CarePlayer
from nurse_conversation.task_manager import TaskManager
from nurse_conversation.tools.registry import ToolRegistry


REQUEST = "给我打一套太极，配上音乐"
PROFILES = pytest.mark.parametrize(("profile", "name", "args"), [
    ("nurse", "perform_taiji", {}), ("pipeline", "dance", {"number": "02"}),
])


def test_only_deliberate_performances():
    for text in (REQUEST, "护士，请表演太极云手。", "我想看你打一套太极拳", "来一段太极", "dance 02",
                 "Please perform tai chi with music."):
        assert explicit_command(text) == ("dance", {"number": "02"})
    for text in ("太极", "太极拳有什么好处？", "我每天打太极", "如果我让你打太极", "他说“打太极”",
                 "打断太极", "给我讲讲太极云手", "请放太极音乐", "打太极然后挥手", "打太极，不要音乐"):
        assert explicit_command(text) is None
    assert explicit_command("别打太极了") == ("cancel_motion", {})


async def test_nurse_permissions(local_config, monkeypatch):
    def registry(profile):
        config = load_config(["--backend", "qwen", "--profile", profile])
        return ToolRegistry(enabled_profile(config).tools)

    nurse = registry("nurse")
    assert {"dance", "overstep", "hug", "move_arm"}.isdisjoint(nurse.names())
    assert "perform_taiji" in nurse.names()
    for profile in ("basic", "demo", "pipeline"):
        assert "perform_taiji" not in registry(profile).names()
    for name, args in (("perform_taiji", {"number": "all"}), ("perform_taiji", {"motion": "overstep"}),
                       ("dance", {"number": "02"}), ("overstep", {})):
        assert "error" in await nurse.call(None, name, args)
    monkeypatch.setenv("QWEN_ACTION_ALLOWLIST", "dance,overstep")
    assert "perform_taiji" not in registry("nurse").names()
    monkeypatch.setenv("QWEN_ACTION_ALLOWLIST", "perform_taiji")
    assert "perform_taiji" in registry("nurse").names()
    assert "dance" not in registry("pipeline").names()
    monkeypatch.setenv("QWEN_ACTIONS_ENABLED", "0")
    assert "perform_taiji" not in registry("nurse").names()
    assert "cancel_motion" in registry("nurse").names()


@PROFILES
@pytest.mark.parametrize("fallback", ["0", "1"])
async def test_qwen_deduplicates_late_asr_and_model_calls(qwen, monkeypatch, profile, name, args, fallback):
    monkeypatch.setenv("QWEN_EXPLICIT_COMMANDS_ENABLED", fallback)
    async with qwen(profile_name=profile) as (backend, peer, _, _):
        tools = {tool["function"]["name"] for tool in peer.session["tools"]}
        assert tools & {"perform_taiji", "dance"} == {name}
        await peer.input("user")
        await peer.response("reply")
        await peer.tool("reply", "first", name, **args)
        await peer.final("user", REQUEST)
        await peer.tool("reply", "duplicate", name, **args)
        await peer.tool("reply", "other", "wave")
        assert "error" in await peer.output("other")
        call = await next_event(backend.events(), ports.ToolCall)
        assert (call.name, call.arguments) == (name, args)
        result = {"status": "accepted", "task_id": "one"}
        await backend.send_tool_result(call.call_id, result)
        assert await peer.output("first") == await peer.output("duplicate") == result
        await peer.tool("reply", "later", name, **args)
        assert await peer.output("later") == result
        assert backend.inbox.empty()


@PROFILES
async def test_qwen_refuses_unsolicited_performance(qwen, profile, name, args):
    async with qwen(profile_name=profile) as (_, peer, _, _):
        await peer.input("user", "我每天都打太极。")
        await peer.response("reply")
        await peer.tool("reply", "unsolicited", name, **args)
        assert "error" in await peer.output("unsolicited")


@PROFILES
async def test_pipeline_only_one_requested_action(chat_service, stream, monkeypatch, tmp_path, profile, name, args):
    url, requests, replies = chat_service
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("CHAT_BASE_URL", url)
    monkeypatch.setenv("CHAT_MODEL", "deepseek-chat")
    monkeypatch.setenv("CAREGIVER_WEBHOOK_URL", "http://127.0.0.1:1")
    for key in ("APP_ID", "SECRET_ID", "SECRET_KEY"):
        monkeypatch.setenv("TENCENT_" + key, "test")
    config = load_config(["--backend", "pipeline", "--profile", profile])
    enabled = enabled_profile(config)
    registry = ToolRegistry(enabled.tools)
    backend = make_backend(config)
    backend.asr = AsyncMock()
    incoming = backend.events()
    try:
        async with asyncio.timeout(5):
            await backend.connect(make_session(enabled, registry.schemas(), "", True))
            recognize = backend.asr.open.await_args.args[0]
            recognize(ports.Transcript("user", "voice", REQUEST, True))
            assert (await anext(incoming)).text == REQUEST
            tools = {tool["function"]["name"] for tool in (await requests.get())["tools"]}
            assert tools & {"perform_taiji", "dance", "speak", "overstep"} == {name, "speak"}
            await replies.put(tool_round(stream, (name, args), (name, args), ("wave", {})))
            call = await anext(incoming)
            assert (call.name, call.arguments) == (name, args)
            assert await anext(incoming) == ports.ResponseDone()
            accepted = {"status": "accepted", "task_id": "one"}
            ctx = Mock(tasks=Mock(start_motion=AsyncMock(return_value=accepted)))
            result = await registry.call(ctx, call.name, call.arguments)
            ctx.tasks.start_motion.assert_awaited_once_with("dance_02", "")
            ctx.speech.speak.assert_not_called()
            await backend.send_tool_result(call.call_id, result)
            messages = (await requests.get())["messages"]
            outputs = {
                msg["tool_call_id"]: json.loads(msg["content"]) for msg in messages if msg["role"] == "tool"
            }
            assert outputs["c0"] == outputs["c1"] == result
            assert outputs["c2"]["status"] == "rejected"
            await replies.put(stream({}, "stop"))
            assert await anext(incoming) == ports.ResponseDone()
            await backend.inject(REQUEST, respond=True)
            await requests.get()
            await replies.put(tool_round(stream, (name, args)))
            assert await anext(incoming) == ports.ResponseDone()
            output = (await requests.get())["messages"][-1]
            assert json.loads(output["content"])["status"] == "rejected"
            await replies.put(stream({}, "stop"))
            assert await anext(incoming) == ports.ResponseDone()
    finally:
        await backend.close()


@pytest.mark.parametrize("terminal", ["rejected", "failed", "canceled"])
async def test_perform_taiji_player_result_and_stop(monkeypatch, terminal):
    process = Mock(stdout=asyncio.StreamReader(), wait=AsyncMock(return_value=1))
    launch = AsyncMock(return_value=process)
    monkeypatch.setattr(asyncio, "create_subprocess_exec", launch)
    player = CarePlayer(Mock())
    tasks = TaskManager({"dance_02": player}, EventBus(), 0.8, AsyncMock())
    registry = ToolRegistry(["perform_taiji", "get_task_status", "cancel_motion"])
    ctx = Mock(tasks=tasks)

    def report(event, **fields):
        process.stdout.feed_data((json.dumps(dict(event=event, id="02", **fields)) + "\n").encode())

    def finish():
        report("audio_closed", eos=False, rendered_buffers=409)
        report("arm_stop_sent")
        report(terminal, message="audio error" if terminal == "failed" else "motion stopped")
        process.stdout.feed_eof()

    async with asyncio.timeout(3):
        if terminal == "rejected":
            report("failed", message="audio device unavailable")
            process.stdout.feed_eof()
            result = await registry.call(ctx, "perform_taiji", {})
            assert result == {"status": "rejected", "reason": "failed", "message": "audio device unavailable"}
            assert not tasks.active
            return
        report("prepared", duration_s=20)
        report("scheduled")
        report("pcm", score_s=5)
        reply = await registry.call(ctx, "perform_taiji", {})
        assert reply["status"] == "accepted"
        assert launch.call_args.args == (
            player.executable.with_name("dance_player"), "02", "--speed-scale", "1.0",
        )
        assert (await registry.call(ctx, "get_task_status", {}))["progress"] == 0.25
        assert (await registry.call(ctx, "perform_taiji", {}))["reason"] == "busy"
        launch.assert_awaited_once()
        if terminal == "canceled":
            process.send_signal.side_effect = lambda signum: finish()
            assert (await registry.call(ctx, "cancel_motion", {}))["status"] == "canceled"
            process.send_signal.assert_called_once_with(signal.SIGTERM)
        else:
            finish()
            await asyncio.gather(*tasks.watchers)
        status = await registry.call(ctx, "get_task_status", {})
        assert status["status"] == terminal and status["task_id"] == reply["task_id"]
        assert status["motion"] == "dance_02" and not player.handles
        await tasks.close()
