import asyncio
import base64
import json
from contextlib import asynccontextmanager
from unittest.mock import AsyncMock, Mock
from urllib.parse import parse_qs, urlsplit
from uuid import uuid4

import httpx
import numpy as np
import pytest
from nurse_conversation import events, ports
from nurse_conversation.audio.qwen import QwenAudio
from nurse_conversation.backends.qwen import QwenBackend, explicit_command
from nurse_conversation.captures import CaptureLog
from nurse_conversation.config import QwenSettings, load_config
from nurse_conversation.conversation_handler import ConversationHandler
from nurse_conversation.event_bus import EventBus
from nurse_conversation.main import make_backend
from nurse_conversation.profile import load_profile, make_session
from nurse_conversation.tools.core import ToolContext
from nurse_conversation.tools.registry import ToolRegistry
from websockets.asyncio.server import serve


class Media:
    def __init__(self):
        self.start = AsyncMock()
        self.close = AsyncMock()
        self.clear = AsyncMock()
        self.microphone = asyncio.Queue()
        self.speaker = asyncio.Queue()
        self.write = self.speaker.put
        self.drained = asyncio.Event()
        self.drain = self.drained.wait

    async def frames(self):
        while True:
            yield await self.microphone.get()


class Peer:
    def __init__(self, ws):
        self.ws = ws
        self.received = asyncio.Queue()

    async def send(self, kind, **data):
        await self.ws.send(json.dumps(dict(type=kind, **data)))

    async def expect(self, kind):
        message = await self.received.get()
        assert message["type"] == kind
        return message

    async def input(self, item, text=None):
        await self.send("input_audio_buffer.speech_started", item_id=item)
        if "audio" in self.session:
            await self.expect("session.update")
        if text:
            await self.final(item, text)
        await self.send("input_audio_buffer.speech_stopped", item_id=item)
        await self.send("input_audio_buffer.committed", item_id=item)

    async def final(self, item, text):
        await self.send(
            "conversation.item.input_audio_transcription.completed", item_id=item, transcript=text
        )

    async def response(self, response_id, parent=None):
        await self.send("response.created", response={"id": response_id})
        if parent:
            item = {"type": "message", "role": "assistant", "id": "out-" + response_id}
            await self.send("response.output_item.added", response_id=response_id, item=item)
            await self.send("conversation.item.created", previous_item_id=parent, item=item)

    async def tool(self, response_id, wire_id, name, **args):
        await self.send(
            "response.function_call_arguments.done",
            response_id=response_id,
            call_id=wire_id,
            name=name,
            arguments=json.dumps(args),
        )

    async def done(self, response_id):
        await self.send("response.done", response={"id": response_id, "status": "completed"})

    async def output(self, wire_id):
        result = (await self.expect("conversation.item.create"))["item"]
        assert result["type"] == "function_call_output" and result["call_id"] == wire_id
        return json.loads(result["output"])


@pytest.fixture
def local_config(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    for name in (
        "NURSE_BACKEND", "QWEN_API_KEY", "DASHSCOPE_API_KEY", "QWEN_ACTION_ALLOWLIST",
        "QWEN_MODEL", "QWEN_VOICE", "QWEN_VAD",
    ):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("QWEN_WS_URL", "ws://127.0.0.1:1")
    monkeypatch.setenv("CAREGIVER_WEBHOOK_URL", "http://127.0.0.1:1")


@pytest.fixture
async def qwen(monkeypatch, local_config):
    peers = asyncio.Queue()

    async def accept(ws):
        peer = Peer(ws)
        await peer.send("session.created", session={"turn_detection": {"interrupt_response": True}})
        update = json.loads(await ws.recv())
        assert update["type"] == "session.update"
        peer.session = update["session"]
        await peer.send("session.updated", session=peer.session)
        peers.put_nowait(peer)
        history = False
        async for packet in ws:
            message = json.loads(packet)
            if "audio" not in peer.session and message["type"] == "session.update":
                assert set(message["session"]) == {"instructions"}
            if message["type"] == "conversation.item.create":
                history = True
            if message["type"] == "response.create" and not history:
                assert message["response"]["instructions"]
            peer.received.put_nowait(message)

    @asynccontextmanager
    async def start(audio=True, profile_name="nurse"):
        media = Media()
        factory = Mock(return_value=media)
        monkeypatch.setattr("nurse_conversation.backends.qwen.QwenAudio", factory)
        async with serve(accept, "127.0.0.1", 0) as server, asyncio.timeout(5):
            port = server.sockets[0].getsockname()[1]
            monkeypatch.setenv("QWEN_WS_URL", f"ws://127.0.0.1:{port}")
            config = load_config([] if audio else ["--backend", "qwen", "--text"])
            profile = load_profile(config.profiles_dir, profile_name)
            registry = ToolRegistry(profile.tools)
            backend = make_backend(config)
            try:
                await backend.connect(
                    make_session(profile, registry.schemas(), "", audio)
                )
                yield backend, await peers.get(), media, peers
            finally:
                await backend.close()
            assert (
                factory.call_count
                == media.start.await_count
                == media.close.await_count
                == int(audio)
            )

    return start


def test_model_defaults_and_explicit_overrides():
    env = {"QWEN_WORKSPACE_ID": "example", "QWEN_API_KEY": uuid4().hex}
    audio = QwenSettings.load(env.get)
    assert parse_qs(urlsplit(audio.url).query)["model"] == ["qwen-audio-3.1-realtime-flash"]
    assert not audio.omni and (audio.voice, audio.vad) == ("longanlingxin_v3.1", "server_vad")
    env.update(QWEN_VOICE="custom", QWEN_VAD="smart_turn_v2")
    custom = QwenSettings.load(env.get)
    assert (custom.voice, custom.vad) == ("custom", "smart_turn_v2")
    env.update(QWEN_VOICE="", QWEN_VAD="semantic_vad_ec")
    with pytest.raises(ValueError, match="QWEN_VAD"):
        QwenSettings.load(env.get)
    env.update(QWEN_MODEL="qwen3.8-omni-flash-realtime", QWEN_VAD="")
    omni = QwenSettings.load(env.get)
    assert omni.omni and (omni.voice, omni.vad) == ("Tina", "semantic_vad_ec")
    env.update(QWEN_WS_URL=omni.url, QWEN_MODEL="qwen-audio-3.1-realtime-flash")
    assert QwenSettings.load(env.get) == omni


def test_default_backend_and_profile_authorization(local_config, monkeypatch):
    config = load_config([])
    assert config.backend == "qwen" and config.qwen.transport == "portaudio"
    for name in ("nurse", "demo", "basic"):
        profile = load_profile(config.profiles_dir, name)
        assert {"gripper", "handover", "speak"}.isdisjoint(profile.tools)
        assert "set_face_expression" in profile.tools
        assert "speak" not in profile.instructions
    assert {"hug", "move_arm"} <= set(load_profile(config.profiles_dir, "demo").tools)
    monkeypatch.setenv("QWEN_ACTION_ALLOWLIST", "wave,unknown")
    assert load_config([]).qwen.gestures == {"wave"}
    monkeypatch.setenv("QWEN_ACTIONS_ENABLED", "0")
    assert not load_config([]).qwen.gestures
    monkeypatch.setenv("QWEN_WS_URL", "wss://untrusted.example")
    with pytest.raises(ValueError, match="secure workspace"):
        load_config([])
    monkeypatch.setenv("NURSE_BACKEND", "scripted")
    assert load_config([]).backend == "scripted"


def test_only_explicit_supported_commands():
    for text in ("请挥挥手。", "做一个挥手动作", "你能不能挥手", "please wave"):
        assert explicit_command(text) == ("wave", {})
    assert explicit_command("护士，请用左手敬个礼。") == ("salute", {"side": "left"})
    assert explicit_command("停止手臂动作。") == ("cancel_motion", {})
    assert explicit_command("演示拥抱动作") == ("hug", {})
    assert explicit_command("举起双手") == ("move_arm", {"pose": "hands_up", "side": "both"})
    for text in (
        "你好",
        "你刚才说挥挥手",
        "如果我说挥手",
        "挥手是什么意思",
        "挥手然后敬礼",
        "请不要让脸部屏幕显示微笑。",
        "他说“请让脸部屏幕显示微笑。”",
        "如果让脸部屏幕显示微笑，会怎样？",
        "屏幕上的微笑是什么意思？",
        "微笑",
        "我已经让脸部屏幕显示微笑了。",
        "抱抱我",
        "他说“敬礼”",
        "你能不能不要挥手",
    ):
        assert explicit_command(text) in (None, ("cancel_motion", {}))


def test_face_commands_require_a_specific_display_request():
    for expression, text in {
        "eyes": "请把表情换成待机张望",
        "serious": "让面部屏幕显示严肃的表情",
        "smile": "请让脸部屏幕显示微笑。",
        "wink": "请在屏幕上显示眨眼",
        "think": "换一个思考的表情吧",
    }.items():
        command = ("set_face_expression", {"expression": expression})
        assert explicit_command(text) == command
        assert explicit_command(f"Please set your face to {expression}.") == command


async def next_event(stream, expected):
    async for event in stream:
        if isinstance(event, expected):
            return event


async def test_pcm_late_asr_and_actual_playback_completion(qwen):
    async with qwen() as (backend, peer, media, _):
        session = peer.session
        assert session["modalities"] == ["text", "audio"]
        assert session["voice"] == "longanlingxin_v3.1"
        assert session["input_audio_format"] == session["output_audio_format"] == "pcm"
        assert session["input_audio_transcription"] == {"model": "qwen3-asr-flash-realtime"}
        assert session["turn_detection"] == {"type": "server_vad", "silence_duration_ms": 600}
        assert {"audio", "video", "output_audio"}.isdisjoint(session)
        assert session["instructions"].startswith(backend.session.instructions)
        assert "直接以实时语音回复" in session["instructions"]
        assert all(lang in session["instructions"] for lang in ("粤语", "普通话", "英语"))
        names = {tool["function"]["name"] for tool in session["tools"]}
        assert {"wave", "salute", "camera", "remember"} <= names
        assert names == {tool["name"] for tool in backend.session.tools}
        assert names.isdisjoint({"speak", "hug", "gripper", "handover"})
        media.microphone.put_nowait(bytes(640))
        assert base64.b64decode((await peer.expect("input_audio_buffer.append"))["audio"]) == bytes(
            640
        )
        stream = backend.events()
        await peer.input("u1")
        await peer.response("r1")
        await peer.tool("r1", "one", "wave")
        await peer.send(
            "response.audio.delta", response_id="r1", delta=base64.b64encode(bytes(1920)).decode()
        )
        assert await media.speaker.get() == await media.speaker.get() == bytes(960)
        await peer.final("u1", "请挥挥手。")
        await peer.tool("r1", "one", "wave")
        await peer.tool("r1", "two", "wave")
        await peer.send("response.audio.done", response_id="r1")
        await peer.send("response.text.delta", response_id="r1", delta="好")
        await peer.send("response.audio_transcript.done", response_id="r1", transcript="好的")
        await peer.send("response.text.done", response_id="r1", text="好的")
        await next_event(stream, events.AssistantSpeechStarted)
        assert (await anext(stream)).text == "请挥挥手。"
        call = await anext(stream)
        assert call.name == "wave" and call.current()
        assert (await anext(stream)).text == "好"
        assert (await anext(stream)).text == "好的"
        result = {"status": "accepted", "task_id": "local"}
        await backend.send_tool_result(call.call_id, result)
        assert await peer.output("one") == await peer.output("two") == result
        assert peer.received.empty()
        await peer.done("r1")
        await peer.expect("response.create")
        assert isinstance(await anext(stream), ports.ResponseDone)
        media.drained.set()
        assert not (await anext(stream)).interrupted


async def test_barge_in_rejects_old_continuation_and_stale_callbacks(qwen):
    async with qwen() as (backend, peer, media, _):
        stream = backend.events()
        await peer.input("u1", "请挥挥手。")
        await peer.response("r1")
        await peer.send("response.audio.delta", response_id="r1", delta="AAA=")
        await peer.tool("r1", "old", "wave")
        call = await next_event(stream, ports.ToolCall)
        await peer.done("r1")
        await backend.send_tool_result(call.call_id, {"status": "accepted"})
        await peer.output("old")
        await peer.expect("response.create")
        await peer.input("u2", "停止手臂动作。")
        assert (await next_event(stream, events.AssistantSpeechEnded)).interrupted
        assert not call.current()
        media.clear.assert_awaited_once()
        stop = await next_event(stream, ports.ToolCall)
        assert stop.name == "cancel_motion"
        assert isinstance(await anext(stream), events.UserSpeechEnded)
        await peer.response("late", "u1")
        for response_id in ("late", "r1"):
            await peer.tool(response_id, "ignored-" + response_id, "call_caregiver")
            await peer.send("response.audio.delta", response_id=response_id, delta="AAA=")
        await peer.response("r2", "u2")
        await peer.tool("r2", "stop", "cancel_motion")
        await peer.tool("r2", "also-stop", "cancel_motion")
        await peer.done("r2")
        assert isinstance(await anext(stream), ports.ResponseDone)
        await backend.send_tool_result(stop.call_id, {"status": "canceled"})
        assert await peer.output("stop") == await peer.output("also-stop") == {"status": "canceled"}
        await peer.expect("response.create")
        assert media.speaker.qsize() == 1


async def test_user_interrupts_before_fallback_and_no_auto_cancel(qwen):
    async with qwen() as (backend, peer, media, _):
        stream = backend.events()
        await peer.send(
            "session.updated", session={"turn_detection": {"interrupt_response": False}}
        )
        await peer.input("first", "请挥挥手。")
        await peer.response("old")
        await peer.send("input_audio_buffer.speech_started", item_id="next")
        await peer.expect("response.cancel")
        await peer.final("first", "停止手臂动作。")
        await peer.send("response.audio.delta", response_id="old", delta="AAA=")
        await peer.tool("old", "stale", "cancel_motion")
        await peer.final("next", "请用左手敬礼。")
        call = await next_event(stream, ports.ToolCall)
        assert call.name == "salute" and call.arguments == {"side": "left"}
        assert media.speaker.empty()


async def test_reconnect_discards_unfinished_turn_without_reopening_audio(qwen):
    async with qwen() as (backend, peer, media, peers):
        stream = backend.events()
        await peer.input("old", "请挥挥手。")
        await peer.response("old-response")
        await peer.tool("old-response", "reused", "get_robot_state")
        job = await next_event(stream, ports.ToolCall)
        await peer.ws.close()
        assert not (await anext(stream)).connected
        fresh = await peers.get()
        assert (await anext(stream)).connected and not job.current()
        await backend.send_tool_result(job.call_id, {"state": "idle"})
        await fresh.tool("old-response", "stale", "wave")
        await fresh.input("new", "请选一个适合讲故事的表情。")
        await fresh.response("new-response")
        await fresh.tool("new-response", "reused", "set_face_expression", expression="smile")
        face = await next_event(stream, ports.ToolCall)
        assert face.name == "set_face_expression" and face.arguments == {"expression": "smile"}
        assert media.speaker.empty()


@pytest.mark.parametrize("audio", [True, False])
async def test_explicit_face_once_per_turn_without_provider_call(qwen, monkeypatch, audio):
    monkeypatch.setenv("QWEN_ACTIONS_ENABLED", "0")
    monkeypatch.setenv("QWEN_EXPLICIT_COMMANDS_ENABLED", "0")
    async with qwen(audio=audio) as (backend, peer, _, _):
        stream = backend.events()
        for turn in ("first", "repeat"):
            text = "请让脸部屏幕显示微笑。"
            if audio:
                await peer.input(turn, text)
            else:
                await backend.send_text(text)
                await peer.expect("conversation.item.create")
                await peer.expect("response.create")
            await peer.response(turn)
            if audio:
                await peer.send("response.audio_transcript.done", response_id=turn, transcript="好的")
            else:
                await peer.send("response.text.done", response_id=turn, text="好的")
            await peer.done(turn)
            call = await next_event(stream, ports.ToolCall)
            assert call.current() and call.name == "set_face_expression"
            assert call.arguments == {"expression": "smile"}
            await backend.send_tool_result(call.call_id, {"success": True, "status": "submitted"})
            update = await peer.expect("session.update")
            assert "submitted" in update["session"]["instructions"]
            async for event in stream:
                assert not isinstance(event, ports.ToolCall)
                if isinstance(event, ports.ResponseDone):
                    break


async def test_face_coalesces_early_and_late_calls_and_rejects_mismatch(qwen):
    async with qwen() as (backend, peer, _, _):
        stream = backend.events()
        await peer.input("user")
        await peer.response("answer")
        await peer.tool("answer", "early", "set_face_expression", expression="smile")
        await peer.final("user", "请让脸部屏幕显示微笑。")
        call = await next_event(stream, ports.ToolCall)
        await peer.tool("answer", "wrong", "set_face_expression", expression="wink")
        assert "error" in await peer.output("wrong")
        failure = {"success": False, "status": "unavailable", "expression": "smile"}
        await backend.send_tool_result(call.call_id, failure)
        assert await peer.output("early") == failure
        await peer.tool("answer", "late", "set_face_expression", expression="smile")
        assert await peer.output("late") == failure
        await peer.done("answer")
        assert isinstance(await anext(stream), ports.ResponseDone)
        await peer.expect("response.create")


@pytest.mark.parametrize("audio", [True, False])
async def test_fresh_keyboard_input_and_profile_tools(qwen, audio):
    async with qwen(audio=audio) as (backend, peer, _, _):
        if not audio:
            assert peer.session["modalities"] == ["text"] and peer.session["turn_detection"] is None
            assert "直接以文字回复" in peer.session["instructions"]
        await backend.send_text("请记住我喜欢喝茶")
        item = (await peer.expect("conversation.item.create"))["item"]
        assert item == {
            "type": "message",
            "role": "user",
            "content": [{"type": "input_text", "text": "请记住我喜欢喝茶"}],
        }
        assert await peer.expect("response.create") == {"type": "response.create"}
        await peer.send("conversation.item.created", item=dict(item, id="user"))
        await peer.response("answer", "user")
        await peer.tool("answer", "denied", "salute", side="right")
        assert "error" in await peer.output("denied")
        await peer.tool("answer", "allowed", "remember", fact="喜欢喝茶")
        call = await next_event(backend.events(), ports.ToolCall)
        assert call.name == "remember" and call.arguments == {"fact": "喜欢喝茶"}


async def test_fresh_greeting_interrupted_by_first_ui_message(qwen):
    async with qwen() as (backend, peer, media, _):
        await backend.inject("你好，我是护理助手。", True)
        greeting = (await peer.expect("conversation.item.create"))["item"]
        assert greeting["content"][0]["type"] == "input_text"
        assert "你好，我是护理助手。" in greeting["content"][0]["text"]
        assert await peer.expect("response.create") == {"type": "response.create"}
        await peer.send("conversation.item.created", item=dict(greeting, id="greeting"))
        await backend.send_text("请问现在几点？")
        item = (await peer.expect("conversation.item.create"))["item"]
        await peer.expect("response.create")
        await peer.send("conversation.item.created", item=dict(item, id="typed"))
        await peer.response("late")
        await peer.tool("late", "stale", "call_caregiver")
        await peer.send("response.audio.delta", response_id="late", delta="AAA=")
        await peer.response("reply", "typed")
        await peer.send("response.audio_transcript.done", response_id="reply", transcript="收到")
        event = await anext(backend.events())
        assert event.role == "assistant" and event.text == "收到" and event.final
        assert media.speaker.empty()


async def test_provider_state_call_and_notifications(qwen, monkeypatch):
    monkeypatch.setenv("QWEN_VAD", "smart_turn_v2")
    async with qwen() as (backend, peer, _, _):
        assert peer.session["turn_detection"] == {"type": "smart_turn_v2"}
        stream = backend.events()
        await peer.send("input_audio_buffer.speech_started", item_id="noise")
        await peer.send("input_audio_buffer.speech_stopped", item_id="noise", reason="turn_invalid")
        await peer.final("noise", "停止手臂动作。")
        await peer.input("user", "你對手而家做緊咩？")
        await peer.response("answer")
        item = dict(type="function_call", id="fn", name="get_robot_state", call_id="state")
        await peer.send("response.output_item.added", response_id="answer", item=item)
        await peer.send("conversation.item.created", previous_item_id="user", item=item)
        await peer.send(
            "response.function_call_arguments.done",
            response_id="answer", item_id="fn", call_id="state", name="get_robot_state", arguments="{}",
        )
        item.update(status="completed", arguments="{}")
        await peer.send("response.output_item.done", response_id="answer", item=item)
        await peer.send(
            "response.done", response={"id": "answer", "status": "completed", "output": [item]}
        )
        call = await next_event(stream, ports.ToolCall)
        assert call.name == "get_robot_state" and call.arguments == {}
        assert isinstance(await anext(stream), ports.ResponseDone)
        await backend.send_tool_result(call.call_id, {"state": "idle"})
        assert await peer.output("state") == {"state": "idle"}
        await peer.expect("response.create")
        await peer.response("follow")
        await peer.send("response.audio_transcript.done", response_id="follow", transcript="而家冇郁。")
        await peer.done("follow")
        assert (await anext(stream)).text == "而家冇郁。"
        assert isinstance(await anext(stream), ports.ResponseDone)
        await backend.inject("wave 已完成", False)
        assert "wave 已完成" in (await peer.expect("session.update"))["session"]["instructions"]
        await backend.inject("护理人员已收到呼叫", True)
        notice = (await peer.expect("conversation.item.create"))["item"]
        assert "护理人员已收到呼叫" in notice["content"][0]["text"]
        await peer.expect("response.create")
        await peer.response("notice")
        await peer.tool("notice", "unexpected", "camera", question="看看")
        assert "error" in await peer.output("unexpected")


def camera_handler(backend, jpeg):
    bus = EventBus()
    camera = Mock(capture_jpeg=AsyncMock(return_value=jpeg))
    ctx = ToolContext(None, None, bus, camera, CaptureLog(), backend.attach_image, None, None)
    return ConversationHandler(backend, ToolRegistry(["camera"]), ctx, bus, backend.session)


async def test_audio_camera_workspace_request(monkeypatch):
    settings = QwenSettings.load({"QWEN_WORKSPACE_ID": "example", "QWEN_API_KEY": uuid4().hex}.get)
    backend = QwenBackend(settings, "", "")
    jpeg = b"\xff\xd8rgb\xff\xd9"
    question = "What color is the cup?"
    reply = Mock(json=Mock(return_value={"choices": [{"message": {"content": "Blue cup"}}]}))
    post = AsyncMock(return_value=reply)
    monkeypatch.setattr(httpx.AsyncClient, "post", post)
    assert await backend.attach_image(jpeg, question) == "Blue cup"
    post.assert_awaited_once()
    assert post.await_args.args == (
        "https://example.cn-beijing.maas.aliyuncs.com/compatible-mode/v1/chat/completions",
    )
    assert post.await_args.kwargs["headers"]["Authorization"] == "Bearer " + settings.key
    body = post.await_args.kwargs["json"]
    assert body["model"] == "qwen3-vl-plus"
    image = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode()
    assert body["messages"][-1]["content"] == [
        {"type": "image_url", "image_url": {"url": image}},
        {"type": "text", "text": question},
    ]


async def test_audio_camera_observation_per_call_and_interrupt(qwen, monkeypatch):
    jpeg = b"\xff\xd8rgb\xff\xd9"
    question = "What color is the cup?"
    ready, release = asyncio.Event(), asyncio.Event()

    async def observe(client, url, **kwargs):
        ready.set()
        await release.wait()
        return Mock(json=Mock(return_value={"choices": [{"message": {"content": "Blue cup"}}]}))

    monkeypatch.setattr(httpx.AsyncClient, "post", observe)
    async with qwen() as (backend, peer, _, _):
        handler = camera_handler(backend, jpeg)
        stream = backend.events()
        await peer.input("user", question)
        await peer.response("answer")
        await peer.tool("answer", "one", "camera", question=question)
        await peer.tool("answer", "two", "camera", question=question)
        await peer.done("answer")
        release.set()
        for wire_id in ("one", "two"):
            await handler._tool(await next_event(stream, ports.ToolCall))
            result = await peer.output(wire_id)
            assert result["observation"] == "Blue cup"
            assert handler.ctx.captures.get(result["capture_id"]) == jpeg
        assert handler.ctx.camera.capture_jpeg.await_count == 2
        await peer.expect("response.create")
        await peer.response("follow")
        await peer.tool("follow", "late", "camera", question=question)
        await peer.done("follow")
        call = await next_event(stream, ports.ToolCall)
        await next_event(stream, ports.ResponseDone)
        ready.clear()
        release.clear()
        pending = asyncio.create_task(handler._tool(call))
        await ready.wait()
        await peer.input("next", "請講廣東話")
        await next_event(stream, events.UserSpeechStarted)
        release.set()
        await pending
        assert not call.current()
        await backend.inject("收到", False)
        update = await peer.expect("session.update")
        assert "Blue cup" not in update["session"]["instructions"]


@pytest.mark.parametrize("timeout", [True, False])
async def test_camera_failure_returns_unavailable(local_config, monkeypatch, timeout):
    backend = make_backend(load_config([]))
    reply = Mock(json=Mock(return_value={"choices": []}))
    post = AsyncMock(return_value=reply, side_effect=httpx.ReadTimeout("timeout") if timeout else None)
    monkeypatch.setattr(httpx.AsyncClient, "post", post)
    with pytest.raises(ports.CameraUnavailable, match="Qwen vision request failed"):
        await backend.attach_image(b"jpeg", "杯子在哪？")


async def test_omni_keeps_native_image_and_greeting(qwen, monkeypatch):
    monkeypatch.setenv("QWEN_MODEL", "qwen3.8-omni-flash-realtime")
    async with qwen() as (backend, peer, _, _):
        assert peer.session["audio"]["input"]["format"]["sample_rate"] == 16000
        assert peer.session["audio"]["output"]["voice"] == "Tina"
        vad = {"type": "semantic_vad_ec", "silence_duration_ms": 600}
        assert peer.session["turn_detection"] == vad
        await backend.inject("你好", True)
        assert "你好" in (await peer.expect("response.create"))["response"]["instructions"]
        await peer.response("greet")
        await peer.send("response.audio_transcript.done", response_id="greet", transcript="你好")
        await peer.done("greet")
        await peer.input("user", "帮我看看")
        await peer.response("answer")
        await peer.tool("answer", "photo", "camera", question="看看")
        await peer.done("answer")
        call = await next_event(backend.events(), ports.ToolCall)
        await camera_handler(backend, b"jpeg")._tool(call)
        result = await peer.output("photo")
        assert result["status"] == "captured" and "observation" not in result
        assert (await peer.expect("session.update"))["session"]["turn_detection"] is None
        await peer.expect("input_audio_buffer.append")
        assert base64.b64decode((await peer.expect("input_image_buffer.append"))["image"]) == b"jpeg"
        await peer.expect("input_audio_buffer.commit")
        await peer.send("input_audio_buffer.committed", item_id="image")
        assert (await peer.expect("session.update"))["session"]["turn_detection"] == vad
        await peer.expect("response.create")


async def test_no_late_tool_during_silent_response_retry(qwen, monkeypatch):
    monkeypatch.setattr("nurse_conversation.backends.qwen.SILENT_RESPONSE_TIMEOUT", 0.05)
    async with qwen() as (backend, peer, media, _):
        await backend.send_text("请问现在几点？")
        await peer.expect("conversation.item.create")
        await peer.expect("response.create")
        await peer.response("silent")
        await peer.expect("response.cancel")
        await peer.tool("silent", "late", "call_caregiver", reason="test", urgency="normal")
        await peer.send("response.audio.delta", response_id="silent", delta="AAA=")
        await peer.send("response.done", response={"id": "silent", "status": "cancelled"})
        await peer.expect("response.create")
        await peer.response("retry")
        await peer.send("response.audio_transcript.done", response_id="retry", transcript="收到")
        assert (await anext(backend.events())).text == "收到"
        assert media.speaker.empty()


async def test_demo_explicit_motion_requires_matching_tool_when_fallback_is_off(qwen, monkeypatch):
    monkeypatch.setenv("QWEN_EXPLICIT_COMMANDS_ENABLED", "0")
    async with qwen(audio=False, profile_name="demo") as (backend, peer, _, _):
        for name, text, args in [
            ("hug", "演示一下拥抱动作", {}),
            ("move_arm", "举起左手", {"side": "left", "pose": "hands_up"}),
        ]:
            await backend.send_text(text)
            item = (await peer.expect("conversation.item.create"))["item"]
            await peer.expect("response.create")
            await peer.send("conversation.item.created", item=dict(item, id="user-" + name))
            await peer.response(name, "user-" + name)
            await peer.tool(name, "other-" + name, "wave")
            assert "error" in await peer.output("other-" + name)
            await peer.tool(name, "call-" + name, name, **args)
            call = await next_event(backend.events(), ports.ToolCall)
            assert (call.name, call.arguments) == (name, args)
            await peer.done(name)
            await backend.send_tool_result(call.call_id, {"status": "accepted"})
            assert await peer.output("call-" + name) == {"status": "accepted"}
            await peer.expect("response.create")
            await peer.response("follow-" + name)
            await peer.send("response.text.done", response_id="follow-" + name, text="已开始")
            await peer.done("follow-" + name)
            assert (await next_event(backend.events(), ports.Transcript)).text == "已开始"
            assert await anext(backend.events()) == ports.ResponseDone()


async def test_portaudio_stereo_resampling_and_speaker_recovery(monkeypatch):
    import sounddevice as sd

    capture, failed, speaker = Mock(), Mock(), Mock()
    capture.read.return_value = (np.full(1920, 7, dtype="<i2").tobytes(), False)
    failed.write.side_effect = sd.PortAudioError("device reset")
    outputs = iter((failed, speaker))

    def device(device, samplerate, channels, **options):
        if (samplerate, channels) != (48000, 2):
            raise sd.PortAudioError("unsupported format")
        return capture if device == 3 else next(outputs)

    monkeypatch.setattr(sd, "RawInputStream", device)
    monkeypatch.setattr(sd, "RawOutputStream", device)
    audio = QwenAudio("portaudio", "3", "4")
    await audio.start()
    try:
        assert await anext(audio.frames()) == np.full(320, 7, dtype="<i2").tobytes()
        await audio.write(bytes(960))
        speaker.write.assert_called_once_with(bytes(3840))
        failed.close.assert_called_once()
        await audio.clear()
        speaker.abort.assert_called_once()
    finally:
        await audio.close()
    capture.close.assert_called_once()
    speaker.close.assert_called_once()


async def test_pulse_devices_and_interrupt_keep_capture_open(monkeypatch, local_config):
    monkeypatch.setenv("QWEN_AUDIO_TRANSPORT", "pulse_native")
    monkeypatch.setenv("QWEN_INPUT_SOURCE", "source")
    monkeypatch.setenv("AUDIO_INPUT_DEVICE", "target")
    monkeypatch.setenv("QWEN_OUTPUT_SINK", "sink")
    config = load_config([])
    processes = []

    async def launch(*args, **kwargs):
        proc = Mock(returncode=None, wait=AsyncMock())
        proc.stdout.readexactly = AsyncMock(return_value=bytes(640))
        proc.stdin.drain = AsyncMock()
        processes.append((args, proc))
        return proc

    monkeypatch.setattr(asyncio, "create_subprocess_exec", launch)
    audio = QwenAudio(config.qwen.transport, config.audio_input_device, config.audio_output_device)
    await audio.start()
    try:
        assert await anext(audio.frames()) == bytes(640)
        await audio.write(bytes(960))
        await audio.clear()
        assert [args[0] for args, proc in processes] == ["parec", "pacat", "pacat"]
        assert "--device=target" in processes[0][0] and "--device=sink" in processes[1][0]
        processes[0][1].terminate.assert_not_called()
        processes[1][1].stdin.write.assert_called_once_with(bytes(960))
    finally:
        await audio.close()
    for args, proc in processes:
        proc.terminate.assert_called_once()


@pytest.mark.parametrize("audio", [True, False])
async def test_context_face_and_duplicate_without_explicit_command(qwen, audio):
    async with qwen(audio=audio, profile_name="basic") as (backend, peer, _, _):
        await backend.send_text("今天我得了一等奖！")
        await peer.expect("conversation.item.create")
        await peer.expect("response.create")
        await peer.response("congrats")
        await peer.tool("congrats", "face", "set_face_expression", expression="smile")
        await peer.tool("congrats", "again", "set_face_expression", expression="smile")
        await peer.tool("congrats", "arm", "wave")
        assert "error" in await peer.output("arm")
        call = await anext(backend.events())
        assert call.name == "set_face_expression" and call.arguments == {"expression": "smile"}
        await backend.send_tool_result(call.call_id, {"status": "submitted", "success": True})
        assert await peer.output("face") == await peer.output("again")
        await peer.done("congrats")
        assert await anext(backend.events()) == ports.ResponseDone()
        await peer.expect("response.create")


@pytest.mark.parametrize("omni", [True, False])
async def test_greeting_can_change_face_only(qwen, monkeypatch, omni):
    if omni:
        monkeypatch.setenv("QWEN_MODEL", "qwen3.8-omni-flash-realtime")
    async with qwen() as (backend, peer, _, _):
        await backend.inject("你好！", True)
        if omni:
            note = (await peer.expect("response.create"))["response"]["instructions"]
            assert "主动选择合适的表情" in note
        else:
            note = (await peer.expect("conversation.item.create"))["item"]["content"][0]["text"]
            await peer.expect("response.create")
        assert "不调用工具" not in note and "可调整表情" in note
        await peer.response("hello")
        await peer.tool("hello", "arm", "wave")
        assert "error" in await peer.output("arm")
        await peer.tool("hello", "face", "set_face_expression", expression="smile")
        assert (await anext(backend.events())).name == "set_face_expression"
