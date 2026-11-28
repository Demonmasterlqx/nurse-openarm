import asyncio
from contextlib import asynccontextmanager

from aiohttp import web
import numpy as np
import pytest

from nurse_conversation import ports
from nurse_conversation.backends.chat import ChatSession
from nurse_conversation.backends.pipeline import FunAsrStream, PipelineBackend, SpeechSynth


@asynccontextmanager
async def pipeline(http_service, chat_service, tts_handler, rate, audio=True):
    peers, packets = asyncio.Queue(), asyncio.Queue()

    async def asr(request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        await peers.put(ws)
        async for msg in ws:
            await packets.put(msg.data if msg.type == web.WSMsgType.BINARY else msg.json())
        return ws

    url = await http_service([web.get("/asr", asr), web.post("/audio/speech", tts_handler)])
    chat_url, requests, replies = chat_service
    backend = PipelineBackend(
        FunAsrStream(url.replace("http:", "ws:") + "/asr"),
        ChatSession(chat_url, "", "llm", None),
        SpeechSynth(url, "", "tts", rate),
        "configured",
    )
    try:
        async with asyncio.timeout(8):
            await backend.connect(ports.SessionConfig("", [], "profile", "", audio))
            if audio:
                ws = await peers.get()
                assert await packets.get() == dict(
                    mode="2pass",
                    chunk_size=[5, 10, 5],
                    chunk_interval=10,
                    wav_name="openarm",
                    is_speaking=True,
                    wav_format="pcm",
                    audio_fs=16000,
                    itn=True,
                )
            else:
                ws = None
            yield backend, backend.events(), ws, packets, requests, replies
    finally:
        await backend.close()


@pytest.mark.parametrize("rate", [16000, 22050])
async def test_asr_and_ordered_streaming_tts(http_service, chat_service, stream, rate):
    second = asyncio.Event()
    samples = rate // 10

    async def speak(request):
        body = await request.json()
        assert (
            body["voice"] == "profile"
            and body["model"] == "tts"
            and body["response_format"] == "pcm"
        )
        if body["input"] == "一。":
            await second.wait()
            value = 1500
        else:
            assert body["input"] == "二！"
            second.set()
            value = -2500
        response = web.StreamResponse()
        await response.prepare(request)
        pcm = np.full(samples, value, dtype="<i2").tobytes()
        await response.write(pcm[:117])
        await asyncio.sleep(0.01)
        await response.write(pcm[117:])
        return response

    async with pipeline(http_service, chat_service, speak, rate) as (
        backend,
        events,
        ws,
        packets,
        requests,
        replies,
    ):
        await backend.send_audio(np.full(480, -20000, dtype="<i2").tobytes())
        np.testing.assert_array_equal(
            np.frombuffer(await packets.get(), dtype="<i2"), np.full(320, -20000)
        )
        await ws.send_json(dict(mode="2pass-online", text="你"))
        started = await anext(events)
        assert isinstance(started, ports.SpeechStarted) and started.item_id
        first = await anext(events)
        await ws.send_json({"mode": "2pass-online", "text": []})
        error = await anext(events)
        assert isinstance(error, ports.BackendError) and not error.fatal
        assert "malformed chunk:" in error.message and await anext(events) == ports.ResponseDone()
        await ws.send_json(dict(mode="2pass-online", text="好"))
        await ws.send_json(dict(mode="2pass-offline", text="你好 "))
        transcripts = [first, await anext(events), await anext(events)]
        assert [(e.text, e.final) for e in transcripts] == [
            ("你", False),
            ("好", False),
            ("你好", True),
        ]
        assert {e.item_id for e in transcripts} == {started.item_id}
        assert (await requests.get())["messages"][-1] == {"role": "user", "content": "你好"}
        await replies.put(stream({"content": "一。二"}) + stream({"content": "！"}, "stop"))
        audio = bytearray()
        async for event in events:
            if isinstance(event, ports.AudioOut):
                audio.extend(event.pcm)
            elif isinstance(event, ports.ResponseDone):
                break
            else:
                assert isinstance(event, ports.Transcript)
        expected = np.repeat([1500, -2500], 2400)
        np.testing.assert_array_equal(np.frombuffer(audio, dtype="<i2"), expected)
        await backend.clear_input()
        assert await packets.get() == {"is_speaking": False}
        segment = (await packets.get())["wav_name"]
        await ws.send_json({"mode": "2pass-offline", "text": "stale", "wav_name": "openarm"})
        await ws.send_json({"mode": "2pass-online", "text": "new", "wav_name": segment})
        new = await anext(events)
        assert isinstance(new, ports.SpeechStarted) and new.item_id != started.item_id
        assert await anext(events) == ports.Transcript("user", new.item_id, "new", False)
        await ws.close()
        assert (await anext(events)).fatal
        with pytest.raises(StopAsyncIteration):
            await anext(events)


async def test_text_only_pipeline_skips_tts(http_service, chat_service, stream):
    calls = []

    async def synth(request):
        calls.append(await request.json())
        return web.Response(body=b"")

    async with pipeline(http_service, chat_service, synth, 16000, audio=False) as (
        backend,
        events,
        _,
        _,
        _,
        replies,
    ):
        await replies.put(stream({"content": "纯文本。"}, "stop"))
        await backend.send_text("hi")
        assert [(await anext(events)).final for _ in range(2)] == [False, True]
        assert await anext(events) == ports.ResponseDone() and not calls


async def test_interrupt_cancels_tts_and_chat(http_service, chat_service, stream):
    started, stopped, release = asyncio.Event(), asyncio.Event(), asyncio.Event()

    async def slow_tts(request):
        transport = request.transport
        started.set()
        try:
            while not transport.is_closing():
                await asyncio.sleep(0.01)
        finally:
            stopped.set()
        return web.Response()

    async def slow_chat(request):
        response = web.StreamResponse()
        await response.prepare(request)
        await response.write(stream({"content": "半截。"}))
        await release.wait()
        return response

    async with pipeline(http_service, chat_service, slow_tts, 16000) as (
        backend,
        events,
        _,
        _,
        requests,
        replies,
    ):
        try:
            await backend.send_text("first")
            await requests.get()
            await replies.put(slow_chat)
            await started.wait()
            await backend.interrupt()
            await stopped.wait()
            assert (await anext(events)).text == "半截。"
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
