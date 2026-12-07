import asyncio
import json

from aiohttp import web
import numpy as np
import pytest

from nurse_conversation import ports


async def test_asr_and_ordered_streaming_tts(tencent_pipeline, chat_service, stream):
    release_first, first_finished = asyncio.Event(), asyncio.Event()

    async def speak(text, ws):
        if text == "一。":
            value = 1500
        else:
            assert text == "二！" and first_finished.is_set()
            value = -2500
        pcm = np.full(2400, value, dtype="<i2").tobytes()
        await ws.send_bytes(pcm[:117])
        if text == "一。":
            await release_first.wait()
        await ws.send_bytes(pcm[117:])
        if text == "一。":
            first_finished.set()

    _, requests, replies = chat_service
    async with tencent_pipeline(speak) as (backend, peers, packets, events):
        await backend.user_speech(True)
        started = await anext(events)
        assert isinstance(started, ports.SpeechStarted)
        ws = await peers.get()
        for _ in range(10):
            await backend.send_audio(np.full(480, -20000, dtype="<i2").tobytes())
        np.testing.assert_array_equal(
            np.frombuffer(await packets.get(), dtype="<i2"), np.full(3200, -20000)
        )
        await backend.user_speech(False)
        assert json.loads(await packets.get()) == {"type": "end"}
        await ws.send_json(
            {"code": 0, "result": {"index": 0, "slice_type": 2, "voice_text_str": "你好"}}
        )
        await ws.send_json({"code": 0, "final": 1})
        await ws.close()
        assert await anext(events) == ports.Transcript(
            "user", started.item_id, "你好", False, replace=True
        )
        assert await anext(events) == ports.Transcript("user", started.item_id, "你好", True)
        assert (await requests.get())["messages"][-1] == {"role": "user", "content": "你好"}
        await replies.put(stream({"content": "一。二"}) + stream({"content": "！"}, "stop"))
        audio = bytearray()
        async for event in events:
            if isinstance(event, ports.AudioOut):
                audio.extend(event.pcm)
                release_first.set()
            elif isinstance(event, ports.ResponseDone):
                break
            else:
                assert isinstance(event, ports.Transcript)
        expected = np.repeat([1500, -2500], 2400)
        np.testing.assert_array_equal(np.frombuffer(audio, dtype="<i2"), expected)


@pytest.mark.parametrize(
    ("prefix", "delta", "first"),
    [
        ("请稍等候", "，", "请稍等候，"),
        ("请稍等候", ",", "请稍等候,"),
        ("请稍等", "，我在。", "请稍等，我在。"),
        ("好" * 59, "好", "好" * 60),
    ],
)
async def test_first_tts_segment_while_chat_streams(
    tencent_pipeline, chat_service, stream, prefix, delta, first
):
    spoken = []
    first_request = asyncio.Event()
    tail = "请慢慢说，我在听"

    async def chat(request):
        response = web.StreamResponse()
        await response.prepare(request)
        await response.write(stream({"content": prefix}) + stream({"content": delta}))
        await first_request.wait()
        await response.write(stream({"content": tail}, "stop"))
        return response

    async def tts(text, ws):
        spoken.append(text)
        first_request.set()
        await ws.send_bytes(bytes(2))

    replies = chat_service[2]
    async with tencent_pipeline(tts) as (backend, _, _, events):
        try:
            await replies.put(chat)
            await backend.send_text("你好")
            async for event in events:
                if isinstance(event, ports.ResponseDone):
                    break
            assert spoken == [first, tail]
        finally:
            first_request.set()


@pytest.mark.parametrize("delay", [7, 21])
async def test_tts_first_byte_read_timeout(tencent_pipeline, chat_service, stream, delay):
    pcm = b"\x01\x00" * 320

    async def synth(text, ws):
        if delay > 20:
            await ws.receive()
        else:
            await asyncio.sleep(delay)
            await ws.send_bytes(pcm)

    replies = chat_service[2]
    async with tencent_pipeline(synth, timeout=30) as (backend, _, _, events):
        await replies.put(stream({"content": "你好。"}, "stop"))
        clock = asyncio.get_running_loop()
        started = clock.time()
        await backend.send_text("打个招呼")
        assert [(await anext(events)).final for _ in range(2)] == [False, True]
        result = await anext(events)
        if delay == 7:
            assert result == ports.AudioOut(pcm)
        else:
            assert isinstance(result, ports.BackendError) and not result.fatal
            assert clock.time() - started >= 20
        assert await anext(events) == ports.ResponseDone()


async def test_text_only_pipeline_skips_tts(tencent_pipeline, chat_service, stream):
    calls = []

    async def synth(text, ws):
        calls.append(text)

    replies = chat_service[2]
    async with tencent_pipeline(synth, audio=False) as (backend, _, _, events):
        await replies.put(stream({"content": "纯文本。"}, "stop"))
        await backend.send_text("hi")
        assert [(await anext(events)).final for _ in range(2)] == [False, True]
        assert await anext(events) == ports.ResponseDone() and not calls


async def test_interrupt_cancels_tts_and_chat(tencent_pipeline, chat_service, stream):
    stopped, release = asyncio.Event(), asyncio.Event()
    spoken = []

    async def slow_tts(text, ws):
        spoken.append(text)
        await ws.send_bytes(bytes(320))
        await ws.receive()
        stopped.set()

    async def slow_chat(request):
        response = web.StreamResponse()
        await response.prepare(request)
        await response.write(stream({"content": "半截。下一句。"}))
        await release.wait()
        return response

    _, requests, replies = chat_service
    async with tencent_pipeline(slow_tts) as (backend, _, _, events):
        try:
            await backend.send_text("first")
            await requests.get()
            await replies.put(slow_chat)
            assert (await anext(events)).text == "半截。下一句。"
            assert isinstance(await anext(events), ports.AudioOut)
            await backend.interrupt()
            await stopped.wait()
            assert spoken == ["半截。"]
            assert await anext(events) == ports.ResponseDone()
            await replies.put(stream({}, "stop"))
            await backend.send_text("again")
            assert [m["role"] for m in (await requests.get())["messages"]] == [
                "system",
                "user",
                "user",
            ]
            assert await anext(events) == ports.ResponseDone()
        finally:
            release.set()


async def test_tencent_error_then_next_turn_succeeds(tencent_pipeline, chat_service, stream):
    async def speak(text, ws):
        if text == "第一句。":
            await ws.send_json({"code": 10004, "message": "synthesis failed"})
        else:
            assert text == "A&B + C？"
            await ws.send_bytes(bytes(4))

    replies = chat_service[2]
    async with tencent_pipeline(speak) as (backend, _, _, events):
        for text in ("第一句。", "A&B + C？"):
            await replies.put(stream({"content": text}, "stop"))
            await backend.send_text("再试一次")
            result = []
            async for event in events:
                if isinstance(event, ports.ResponseDone):
                    break
                if not isinstance(event, ports.Transcript):
                    result.append(event)
            if text == "第一句。":
                assert result == [ports.BackendError("Tencent TTS (10004): synthesis failed")]
            else:
                assert result == [ports.AudioOut(bytes(4))]
