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


@pytest.mark.parametrize("audio", [True, False])
async def test_plain_replies_are_silent(tencent_pipeline, chat_service, stream, audio):
    async with tencent_pipeline(audio=audio) as (backend, _, _, incoming):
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
        assert (await requests.get())["messages"][-1] == {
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
        assert fail == {"status": "failed", "message": "Tencent TTS (10004): synthesis failed"}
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
