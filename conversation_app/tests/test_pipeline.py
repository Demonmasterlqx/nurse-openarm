import asyncio
from contextlib import asynccontextmanager

from aiohttp import web
import numpy as np
import pytest

from nurse_conversation import ports
from nurse_conversation.backends.chat import ChatSession
from nurse_conversation.backends.pipeline import FunAsrStream, PipelineBackend, SpeechSynth


@asynccontextmanager
async def pipeline(
    http_service, chat_service, tts_handler=None, rate=24000, audio=True, *, timeout=8
):
    peers, packets = asyncio.Queue(), asyncio.Queue()

    async def asr(request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        await peers.put(ws)
        async for msg in ws:
            await packets.put(msg.data if msg.type == web.WSMsgType.BINARY else msg.json())
        return ws

    routes = [web.get("/asr", asr)]
    if tts_handler is not None:
        routes.append(web.post("/audio/speech", tts_handler))
    url = await http_service(routes)
    chat_url, requests, replies = chat_service
    backend = PipelineBackend(
        FunAsrStream(url.replace("http:", "ws:") + "/asr"),
        ChatSession(chat_url, "", "llm", None),
        SpeechSynth(url, "", "tts", rate),
        "configured",
    )
    try:
        async with asyncio.timeout(timeout):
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
    release_first, first_finished = asyncio.Event(), asyncio.Event()
    samples = rate // 10

    async def speak(request):
        body = await request.json()
        assert (
            body["voice"] == "profile"
            and body["model"] == "tts"
            and body["response_format"] == "pcm"
        )
        if body["input"] == "一。":
            value = 1500
        else:
            assert body["input"] == "二！" and first_finished.is_set()
            value = -2500
        response = web.StreamResponse()
        await response.prepare(request)
        pcm = np.full(samples, value, dtype="<i2").tobytes()
        await response.write(pcm[:117])
        if body["input"] == "一。":
            await release_first.wait()
        await response.write(pcm[117:])
        await response.write_eof()
        if body["input"] == "一。":
            first_finished.set()
        return response

    async with pipeline(http_service, chat_service, speak, rate) as (
        backend,
        events,
        ws,
        packets,
        requests,
        replies,
    ):
        await backend.user_speech(True)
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
        await backend.user_speech(False)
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
                release_first.set()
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
    http_service, chat_service, stream, prefix, delta, first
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

    async def tts(request):
        spoken.append((await request.json())["input"])
        first_request.set()
        return web.Response(body=bytes(2))

    async with pipeline(http_service, chat_service, tts) as (backend, events, _, _, _, replies):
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
async def test_tts_first_byte_read_timeout(http_service, chat_service, stream, delay):
    pcm = b"\x01\x00" * 320

    async def synth(request):
        await asyncio.sleep(delay)
        return web.Response(body=pcm, content_type="audio/pcm")

    async with pipeline(http_service, chat_service, synth, timeout=30) as (
        backend, events, _, _, _, replies
    ):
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


@pytest.mark.parametrize("end_before_offline", [False, True])
async def test_local_vad_joins_asr_segments(http_service, chat_service, stream, end_before_offline):
    async with pipeline(http_service, chat_service) as (backend, events, ws, _, requests, replies):
        await backend.user_speech(True)
        await ws.send_json(dict(mode="2pass-online", text="你"))
        started = await anext(events)
        assert isinstance(started, ports.SpeechStarted)
        item = started.item_id
        assert await anext(events) == ports.Transcript("user", item, "你", False)
        await ws.send_json(dict(mode="2pass-offline", text="你好"))
        assert await anext(events) == ports.Transcript("user", item, "好", False)
        await ws.send_json(dict(mode="2pass-online", text="跟我"))
        assert await anext(events) == ports.Transcript("user", item, "跟我", False)
        if end_before_offline:
            await backend.user_speech(False)
        await ws.send_json(dict(mode="2pass-offline", text="跟我打个招呼吧"))
        assert await anext(events) == ports.Transcript("user", item, "打个招呼吧", False)
        if not end_before_offline:
            assert backend.queue.empty() and requests.empty()
            await backend.user_speech(False)
        assert await anext(events) == ports.Transcript("user", item, "你好跟我打个招呼吧", True)
        messages = (await requests.get())["messages"]
        assert [m["content"] for m in messages if m["role"] == "user"] == ["你好跟我打个招呼吧"]
        await replies.put(stream({}, "stop"))
        assert await anext(events) == ports.ResponseDone()


async def test_clear_input_discards_pending_turn(http_service, chat_service):
    async with pipeline(http_service, chat_service) as (backend, events, ws, packets, requests, _):
        await backend.user_speech(True)
        await ws.send_json(dict(mode="2pass-offline", text="半句话"))
        pending = await anext(events)
        assert pending == ports.Transcript("user", pending.item_id, "半句话", False)
        await backend.clear_input()
        assert await packets.get() == {"is_speaking": False}
        name = (await packets.get())["wav_name"]
        await backend.user_speech(False)
        assert requests.empty()
        await ws.send_json(dict(mode="2pass-online", text="新", wav_name=name))
        started = await anext(events)
        assert isinstance(started, ports.SpeechStarted) and started.item_id != pending.item_id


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
    stopped, release = asyncio.Event(), asyncio.Event()
    spoken = []

    async def slow_tts(request):
        spoken.append((await request.json())["input"])
        transport = request.transport
        response = web.StreamResponse()
        await response.prepare(request)
        await response.write(bytes(320))
        try:
            while not transport.is_closing():
                await asyncio.sleep(0.01)
        finally:
            stopped.set()
        return response

    async def slow_chat(request):
        response = web.StreamResponse()
        await response.prepare(request)
        await response.write(stream({"content": "半截。下一句。"}))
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
