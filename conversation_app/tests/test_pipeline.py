import asyncio
import json
from types import SimpleNamespace

import pytest

from nurse_conversation import events, ports
from nurse_conversation.backends.tencent_tts import TencentTts
from nurse_conversation.event_bus import EventBus
from nurse_conversation.speech import SpeechPlayback
from nurse_conversation.tools.registry import ToolRegistry


class Speaker:
    def __init__(self):
        self.pcm = bytearray()
        self.playing = False

    async def play(self, pcm):
        self.pcm.extend(pcm)

    def clear(self):
        self.playing = False


def setup_speech(audio):
    bus = EventBus()
    speech = SpeechPlayback(TencentTts("123", "id", "key").speak, audio, bus)
    return SimpleNamespace(speech=speech), ToolRegistry(["speak"]), bus.subscribe()


async def test_text_replies_do_not_require_speech(tencent_pipeline, chat_service, stream):
    async with tencent_pipeline(audio=False) as (backend, _, _, incoming):
        await chat_service[2].put(stream({"content": "仅显示。"}, "stop"))
        await backend.send_text("hi")
        assert [(await anext(incoming)).final for _ in range(2)] == [False, True]
        assert await anext(incoming) == ports.ResponseDone()


@pytest.mark.parametrize(("language", "args", "voice_id", "volume"), [
    ("zh-CN", {}, 501004, 0), ("zh-CN", {"voice": "male", "volume": 10}, 501005, 10),
    ("en", {}, 501009, 0), ("en", {"voice": "male", "volume": -10}, 501008, -10),
    ("yue", {}, 404000, 0), ("yue", {"voice": "male", "volume": -2.5}, 404001, -2.5),
])
async def test_speech_tool_chain(tencent_pipeline, chat_service, stream, language, args, voice_id, volume):
    audio = Speaker()
    ctx, registry, queue = setup_speech(audio)
    text = "A&B + C？"
    pcm = bytes(range(12))
    requests, replies = chat_service[1:]

    async def synth(params, ws):
        assert (params["Text"], int(params["VoiceType"]), float(params["Volume"])) == (text, voice_id, volume)
        await ws.send_bytes(pcm[:5])
        await ws.send_bytes(pcm[5:])

    async with tencent_pipeline(synth) as (backend, _, _, incoming):
        await backend.send_text("打个招呼")
        await requests.get()
        arguments = dict(text=text, language=language, **args)
        call = {"index": 0, "id": "hello", "function": {"name": "speak", "arguments": json.dumps(arguments)}}
        await replies.put(stream({"tool_calls": [call]}, "tool_calls"))
        event = await anext(incoming)
        assert isinstance(event, ports.ToolCall)
        result = await registry.call(ctx, event.name, event.arguments)
        assert result == {"status": "spoken"} and audio.pcm == pcm
        assert isinstance(queue.get_nowait(), events.AssistantSpeechStarted)
        assert queue.get_nowait().text == text
        assert not queue.get_nowait().interrupted
        await backend.send_tool_result(event.call_id, result)
        await backend.send_text("继续")
        assert (await requests.get())["messages"][-2] == {
            "role": "tool", "tool_call_id": "hello", "content": json.dumps(result),
        }
        await replies.put(stream({}, "stop"))


@pytest.mark.parametrize("interrupt", [True, False])
async def test_queued_speech_during_playback(tencent_pipeline, interrupt):
    audio = Speaker()
    ctx, registry, queue = setup_speech(audio)
    texts = []

    async def synth(params, ws):
        texts.append(params["Text"])
        await ws.send_bytes(b"AB")

    async def say(text):
        return await registry.call(ctx, "speak", {"text": text, "language": "en"})

    async with tencent_pipeline(synth):
        audio.playing = True
        first = asyncio.create_task(say("One"))
        await queue.get()
        second = asyncio.create_task(say("Two"))
        await asyncio.sleep(0)
        assert texts == ["One"] and not first.done()
        if interrupt:
            assert ctx.speech.interrupt()
        audio.playing = False
        expect = {"status": "interrupted" if interrupt else "spoken"}
        assert await asyncio.gather(first, second) == [expect, expect]
        assert texts == (["One"] if interrupt else ["One", "Two"])
        assert await say("Next") == {"status": "spoken"}


async def test_failed_synthesis_then_long_utterance(tencent_pipeline):
    ctx, registry, _ = setup_speech(Speaker())
    parts = []

    async def synth(params, ws):
        if params["Text"] == "fail":
            await ws.send_json({"code": 10004, "message": "synthesis failed"})
        else:
            parts.append(params["Text"])
            await ws.send_bytes(bytes(4))

    async with tencent_pipeline(synth):
        fail = await registry.call(ctx, "speak", {"text": "fail", "language": "en"})
        assert fail == {"status": "failed", "message": "语音合成失败（10004）"}
        text = "好。" * 390 + "😀" * 5
        assert await registry.call(ctx, "speak", {"text": text, "language": "zh-CN"}) == {"status": "spoken"}
        assert "".join(parts) == text and max(len(p.encode()) for p in parts) <= 1800


@pytest.mark.parametrize("args", [{"text": "  "}, {"voice": "other"}, {"language": "fr"}, {"volume": 11}])
async def test_invalid_speech_arguments(args):
    result = await ToolRegistry(["speak"]).call(None, "speak", {"text": "Hi", "language": "en", **args})
    assert "error" in result


@pytest.mark.parametrize("when", ["before_result", "after_result"])
async def test_barge_in_waits_for_new_turn(tencent_pipeline, chat_service, stream, when):
    requests, replies = chat_service[1:]
    call = {"index": 0, "id": "voice", "function": {"name": "speak", "arguments": "{}"}}
    async with tencent_pipeline() as (backend, _, _, incoming):
        await replies.put(stream({"tool_calls": [call]}, "tool_calls"))
        await backend.send_text("first")
        await requests.get()
        assert isinstance(await anext(incoming), ports.ToolCall)
        assert await anext(incoming) == ports.ResponseDone()
        if when == "before_result":
            await backend.send_text("new question")
            await asyncio.sleep(0)
        await backend.send_tool_result("voice", {"status": "interrupted"})
        if when == "after_result":
            with pytest.raises(TimeoutError):
                await asyncio.wait_for(requests.get(), timeout=0.05)
            await backend.send_text("new question")
        history = (await requests.get())["messages"]
        assert history[-2]["tool_call_id"] == "voice"
        assert history[-1] == {"role": "user", "content": "new question"}
        await replies.put(stream({}, "stop"))


@pytest.mark.parametrize("delay", [7, 21])
async def test_tts_first_pcm_deadline(tencent_pipeline, delay):
    async def synth(params, ws):
        if delay > 20:
            await ws.receive()
        else:
            await asyncio.sleep(delay)
            await ws.send_bytes(bytes(4))

    ctx, registry, _ = setup_speech(Speaker())
    async with tencent_pipeline(synth, timeout=30):
        started = asyncio.get_running_loop().time()
        result = await registry.call(ctx, "speak", {"text": "Hello", "language": "en"})
        if delay > 20:
            assert result["status"] == "failed" and asyncio.get_running_loop().time() - started >= 20
        else:
            assert result == {"status": "spoken"}


def tool_round(stream, *calls):
    return stream({"reasoning_content": "hidden", "tool_calls": [
        {"index": index, "id": f"c{index}", "function": {"name": name, "arguments": json.dumps(args)}}
        for index, (name, args) in enumerate(calls)
    ]}, "tool_calls")


async def test_normal_voice_entry_with_web_ui_and_fake_robot(tencent_pipeline, chat_service, stream, monkeypatch, tmp_path, caplog):
    from unittest.mock import AsyncMock, Mock
    from aiohttp.test_utils import TestClient, TestServer
    from nurse_conversation import main
    from nurse_conversation.config import load_config
    from nurse_conversation.ui.server import UiServer

    caplog.set_level("INFO", logger="nurse_conversation")
    requests, replies = chat_service[1:]
    started = asyncio.get_running_loop().create_future()
    microphone = asyncio.Queue()
    audio = Speaker()
    audio.start, audio.close = Mock(), AsyncMock()
    audio.playing = True

    async def frames():
        while True:
            yield await microphone.get()

    audio.frames = frames
    voice = Mock(return_value=audio)
    monkeypatch.setattr("nurse_conversation.audio.stream.AudioStream", voice)
    monkeypatch.setattr("nurse_conversation.robot.ros.RosBridge", Mock())
    monkeypatch.setattr("nurse_conversation.robot.motion_client.MotionClient", Mock())
    face = AsyncMock(return_value={"success": True, "status": "submitted"})
    monkeypatch.setattr("nurse_conversation.robot.face_client.FaceClient", Mock(return_value=Mock(set_expression=face)))
    outcome = asyncio.get_running_loop().create_future()

    async def cancel():
        outcome.set_result(ports.MotionResult(False, "canceled", "stopped"))

    async def submit(goal, feedback):
        assert goal.motion == "wave" and goal.speed_scale == 0.5
        feedback(ports.MotionFeedback("executing", 0.1, 0.5))
        return SimpleNamespace(started=AsyncMock(return_value=None), result=lambda: outcome, cancel=cancel)

    care = Mock(submit=AsyncMock(side_effect=submit), close=AsyncMock())
    monkeypatch.setattr("nurse_conversation.robot.care_player.CarePlayer", Mock(return_value=care))
    monkeypatch.setenv("MEMORY_PATH", str(tmp_path / "memory.json"))

    async def serve(ui):
        started.set_result(ui)
        await asyncio.Future()

    monkeypatch.setattr(UiServer, "run", serve)
    spoken = []

    async def synth(params, ws):
        spoken.append(params["Text"])
        if params["Text"] == "这段无法播放。":
            await ws.send_json({"code": 10004, "message": "private provider detail"})
            return
        await ws.send_bytes(b"\x00\x01")

    async with tencent_pipeline(synth) as (_, peers, packets, _):
        runner = asyncio.create_task(main.run(load_config(["--backend", "pipeline"])))
        try:
            ui = await started
            await ui.handler.connected.wait()
            async with TestClient(TestServer(ui.app)) as client, client.ws_connect(
                "/ws", origin=str(client.make_url("/").origin())
            ) as ws:
                snapshot = await ws.receive_json()
                assert snapshot["profile"]["name"] == "pipeline" and "speak" in snapshot["profile"]["tools"]
                await ws.send_json({"type": "text", "text": "我获奖了，周围没人，请向我挥手！"})
                first = await requests.get()
                assert "speak" in first["messages"][0]["content"]
                face_call = ("set_face_expression", {"expression": "smile"})
                speech = ("speak", {"text": "恭喜你，我向你挥挥手！", "language": "zh-CN"})
                await replies.put(tool_round(stream, face_call, face_call, ("wave", {}), speech, speech))
                while (await ws.receive_json())["event"]["kind"] != "AssistantSpeechStarted":
                    pass
                await ws.send_json({"type": "text", "text": "停下"})
                followup = (await requests.get())["messages"]
                assert followup[-1] == {"role": "user", "content": "停下"}
                assert followup[-7]["reasoning_content"] == "hidden"
                assert sorted(json.loads(r["content"])["status"] for r in followup[-6:-1]) == [
                    "accepted", "interrupted", "interrupted", "submitted", "submitted",
                ]
                await replies.put(tool_round(stream, ("cancel_motion", {})))
                after_cancel = (await requests.get())["messages"]
                assert after_cancel[-1] == {"role": "system", "content": "我已经停下来了。"}
                assert json.loads(after_cancel[-2]["content"])["status"] == "canceled"
                audio.playing = False
                await replies.put(tool_round(stream, ("speak", {"text": "我已经停下来了。", "language": "zh-CN"})))
                while ui.transcript[-1]["text"] != "我已经停下来了。" or ui.speech["assistant"]:
                    await asyncio.sleep(0.01)
                answers = [("你好呀", "你好，我在这里。"), ("你会做什么？", "我可以和你聊聊常用工具。")]
                for question, answer in answers:
                    ui.bus.publish(events.UserSpeechStarted())
                    for _ in range(10):
                        await microphone.put(bytes(ports.FRAME_BYTES))
                    peer = await peers.get()
                    assert len(await packets.get()) == 6400
                    ui.bus.publish(events.UserSpeechEnded())
                    assert json.loads(await packets.get()) == {"type": "end"}
                    await peer.send_json({"code": 0, "result": {"index": 0, "slice_type": 2, "voice_text_str": question}})
                    await peer.send_json({"code": 0, "final": 1})
                    await peer.close()
                    assert (await requests.get())["messages"][-1] == {"role": "user", "content": question}
                    if question == "你好呀":
                        await replies.put(stream({"content": answer}, "stop"))
                        repair = await requests.get()
                        assert repair["tool_choice"]["function"]["name"] == "speak"
                        assert [t["function"]["name"] for t in repair["tools"]] == ["speak"]
                    call = ("speak", {"text": answer, "language": "zh-CN"})
                    await replies.put(stream({"content": answer}) + tool_round(stream, call, call))
                    while ui.transcript[-1]["text"] != answer or ui.speech["assistant"]:
                        await asyncio.sleep(.01)
                    assert sum(row["text"] == answer for row in ui.transcript) == 1
                    assert caplog.text.count(question) == caplog.text.count(answer) == 1
                assert spoken == [speech[1]["text"], "我已经停下来了。", *(a for _, a in answers)]
                await ws.send_json({"type": "text", "text": "再试一次"})
                await requests.get()
                await replies.put(tool_round(stream, ("speak", {"text": "这段无法播放。", "language": "zh-CN"})))
                while ui.speech.get("playback") != "failed":
                    await asyncio.sleep(.01)
                assert not ui.speech["assistant"] and requests.empty()
                assert all(s in caplog.text for s in ("已打断", "播放完成", "腾讯 TTS 失败", "已取消", "挥手", "腾讯 STT"))
                assert all(s not in caplog.text for s in ("hidden", "这段无法播放", "private provider detail", "Signature="))
                assert all("hidden" not in row["text"] for row in ui.transcript)
                face.assert_awaited_once_with("smile")
                care.submit.assert_awaited_once()
                voice.assert_called_once()
                audio.start.assert_called_once()
        finally:
            runner.cancel()
            with pytest.raises(asyncio.CancelledError):
                await runner
        audio.close.assert_awaited_once()


@pytest.mark.parametrize("missing", ["invalid", "json", "text"])
async def test_one_repair_only_and_silence(tencent_pipeline, chat_service, stream, missing):
    requests, replies = chat_service[1:]
    async with tencent_pipeline() as (backend, _, _, incoming):
        await backend.send_text("你好")
        await requests.get()
        if missing == "text":
            await replies.put(stream({"content": "你好！"}, "stop"))
        elif missing == "json":
            await replies.put(stream({"tool_calls": [{"index": 0, "id": "c", "function": {
                "name": "speak", "arguments": "{"}}]}, "tool_calls"))
        else:
            await replies.put(tool_round(stream, ("speak", {"text": "你好！"})))
            call = await anext(incoming)
            await backend.send_tool_result(call.call_id, {"error": "missing language"})
        assert await anext(incoming) == ports.ResponseDone()
        assert "tool_choice" in await requests.get()
        failed_repair = (stream({"tool_calls": [{"index": 0, "id": "repair", "function": {
            "name": "speak", "arguments": "{"}}]}, "tool_calls") if missing == "json"
            else stream({"content": "再次漏播"}, "stop"))
        await replies.put(failed_repair)
        assert isinstance(await anext(incoming), ports.BackendError)
        assert await anext(incoming) == ports.ResponseDone()
        for text in ("", "（保持沉默）", "...", "[微笑，轻轻点头]"):
            await backend.send_text("旁人谈话")
            assert "tool_choice" not in await requests.get()
            await replies.put(stream({"content": text}, "stop"))
            assert await anext(incoming) == ports.ResponseDone()
            assert not backend.chat.reply_wanted.is_set() and requests.empty()


async def test_repair_preserves_tool_result_after_unspoken_action_reply(tencent_pipeline, chat_service, stream):
    requests, replies = chat_service[1:]
    async with tencent_pipeline() as (backend, _, _, incoming):
        await backend.send_text("请向我挥手。")
        await requests.get()
        await replies.put(stream({"content": "我向你挥挥手。"}) + tool_round(stream, ("wave", {})))
        action = await anext(incoming)
        assert action.name == "wave"
        await backend.send_tool_result(action.call_id, {"status": "rejected", "reason": "busy"})
        assert await anext(incoming) == ports.ResponseDone()
        await requests.get()
        await replies.put(stream({}, "stop"))
        assert await anext(incoming) == ports.ResponseDone()
        repair = await requests.get()
        assert repair["tool_choice"]["function"]["name"] == "speak"
        assert any(m["role"] == "tool" and json.loads(m["content"])["reason"] == "busy" for m in repair["messages"])
        await replies.put(tool_round(stream, ("speak", {"language": "zh-CN", "text": "我还在做上一个动作。"})))
        speech = await anext(incoming)
        assert speech.name == "speak" and speech.arguments["text"] == "我还在做上一个动作。"
        await backend.send_tool_result(speech.call_id, {"status": "spoken"})
        assert await anext(incoming) == ports.ResponseDone()
        assert not backend.chat.reply_wanted.is_set()


async def test_cancel_pending_speech_repair(tencent_pipeline, chat_service, stream):
    requests, replies = chat_service[1:]
    async with tencent_pipeline() as (backend, _, _, incoming):
        await backend.send_text("你好")
        await requests.get()
        await replies.put(stream({"content": "你好！"}, "stop"))
        assert "tool_choice" in await requests.get()
        await backend.interrupt()
        await backend.send_text("新问题")
        assert "tool_choice" not in await requests.get()
        await replies.put(stream({}, "stop"))
        assert all([await anext(incoming) == ports.ResponseDone() for _ in range(3)])


async def test_interrupt_while_waiting_for_old_tool(tencent_pipeline, chat_service, stream):
    requests, replies = chat_service[1:]
    async with tencent_pipeline() as (backend, _, _, incoming):
        await backend.send_text("现在是什么状态？")
        await requests.get()
        await replies.put(tool_round(stream, ("get_robot_state", {})))
        call = await anext(incoming)
        assert await anext(incoming) == ports.ResponseDone()
        await backend.send_text("再聊一句")
        await asyncio.sleep(0)  # The new turn waits for the preceding tool result.
        await backend.interrupt()
        await backend.send_tool_result(call.call_id, {"state": "idle"})
        with pytest.raises(TimeoutError):
            await asyncio.wait_for(requests.get(), .15)
        await backend.send_text("新问题")
        assert (await requests.get())["messages"][-1]["content"] == "新问题"
        await replies.put(stream({}, "stop"))
        assert await anext(incoming) == ports.ResponseDone()


@pytest.mark.parametrize("text", ["<think>内部</think>", '{"name":"wave","arguments":{}}', "调用工具 set_face_expression"])
async def test_private_payload_is_not_synthesized(text):
    result = await ToolRegistry(["speak"]).call(None, "speak", {"text": text, "language": "zh-CN"})
    assert "error" in result


async def test_interrupted_camera_result_cannot_reach_next_turn(tencent_pipeline, chat_service, stream, monkeypatch):
    from unittest.mock import AsyncMock, Mock
    from nurse_conversation.captures import CaptureLog
    from nurse_conversation.conversation_handler import ConversationHandler
    from nurse_conversation.tools.core import ToolContext

    started = asyncio.Event()

    async def observe(*args):
        started.set()
        try:
            await asyncio.Future()
        except asyncio.CancelledError:
            return "过时的观察"

    monkeypatch.setattr("nurse_conversation.backends.chat.observe", observe)
    requests, replies = chat_service[1:]
    async with tencent_pipeline() as (backend, _, _, _):
        camera = Mock(capture_jpeg=AsyncMock(return_value=b"fixture"))
        bus = EventBus()
        ctx = ToolContext(None, None, bus, camera, CaptureLog(), backend.attach_image, None, None)
        handler = ConversationHandler(backend, ToolRegistry(["camera"]), ctx, bus, None)
        await backend.send_text("看一下")
        await requests.get()
        await replies.put(tool_round(stream, ("camera", {"question": "什么颜色"})))
        call = await anext(backend.events())
        job = asyncio.create_task(handler._tool(call))
        await started.wait()
        await backend.send_text("不用看了")
        await job
        messages = (await requests.get())["messages"]
        assert messages[-1] == {"role": "user", "content": "不用看了"}
        assert "过时的观察" not in str(messages) and "capture_id" not in str(messages)
        await replies.put(stream({}, "stop"))
