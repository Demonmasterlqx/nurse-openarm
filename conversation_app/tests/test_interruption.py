import asyncio
import logging
from unittest.mock import AsyncMock

import pytest
from aiohttp import web
from nurse_conversation import interruption, ports
from nurse_conversation.backends.pipeline import PipelineBackend
from nurse_conversation.event_bus import EventBus
from nurse_conversation.speech import SpeechPlayback


class Speaker:
    playing = False

    async def play(self, pcm):
        self.playing = True

    def clear(self):
        self.playing = False


@pytest.fixture
async def playback():
    async def synthesize(*_):
        yield b"pcm"

    speech = SpeechPlayback(synthesize, Speaker(), EventBus())
    yield speech
    speech.interrupt()


async def say(speech, text="Welcome to the garden."):
    task = asyncio.create_task(speech.speak(text, "en", 0, "female"))
    while not speech.audio.playing:
        await asyncio.sleep(0)
    return task


def transcript(text, final, item="mic"):
    return ports.Transcript("user", item, text, final, replace=not final)


@pytest.mark.parametrize(
    ("name", "partial", "final"),
    [
        ("护士", "护士请帮我", "护士，请帮我倒杯水。"),
        ("護士", "护士唔该", "護士，唔該等陣。"),
        ("nurse", "NURSE can you", "Nurse, can you help me?"),
        ("藍姑娘", "蓝姑娘唔该", "蓝姑娘唔该帮手。"),
        ("Care Buddy", "Hey, care buddy, wait", "Hey, CARE BUDDY, wait!"),
    ],
)
async def test_addressed_request_clears_queue_and_submits_only_final(
    playback, name, partial, final
):
    output, classify = [], AsyncMock()
    gate = interruption.WakeGate(playback, [name], "active", classify, output.append)
    active = await say(playback)
    queued = asyncio.create_task(playback.speak("Second.", "en", 0, "female"))
    await asyncio.sleep(0)
    start = ports.SpeechStarted("mic")
    gate.observe(start)
    gate.observe(transcript(name, False))
    assert playback.audio.playing
    gate.observe(transcript(partial, False))
    assert await asyncio.gather(active, queued) == [{"status": "interrupted"}] * 2
    for _ in range(2):
        gate.observe(transcript(final, True))
    assert output == [start, transcript(final, True)]
    classify.assert_not_awaited()


async def test_bare_call_followup_and_rewritten_asr(playback):
    output = []
    gate = interruption.WakeGate(playback, ["护士"], "rules", AsyncMock(), output.append)
    playing = await say(playback)
    start = ports.SpeechStarted("mic")
    gate.observe(start)
    gate.observe(transcript("护士帮我", False))
    gate.observe(transcript("护士帮我拿过水。", True))
    assert playback.audio.playing and output == [start]
    gate.observe(start)
    gate.observe(transcript("护士", False))
    assert playback.audio.playing
    gate.observe(transcript("護士！", True))
    assert (await playing)["status"] == "interrupted" and output == [start, start]
    gate.observe(ports.SpeechStarted("next"))
    followup = transcript("今天星期几？", True, "next")
    gate.observe(followup)
    assert output[-1] == followup
    playing = await say(playback)
    gate.observe(start)
    gate.observe(transcript("护士，请帮我", False))
    gate.observe(transcript("故事刚刚开始", True))
    assert (await playing)["status"] == "interrupted" and output[-1] == start


async def test_noise_echo_subword_and_late_final_never_reach_chat(tencent_pipeline, playback):
    async with tencent_pipeline(playback=playback) as (backend, _, _, incoming):
        first = await say(playback, "如果需要帮忙，请说「护士，请帮我」。")
        observe = backend.asr.emit
        for i, text in enumerate(("确认左手递物。", "Where is the nursery?", "護士，請幫我。")):
            start = ports.SpeechStarted(str(i))
            observe(start)
            observe(transcript(text, True, start.item_id))
            assert await anext(incoming) == start
        start = ports.SpeechStarted("late")
        observe(start)
        playback.audio.clear()
        assert (await first)["status"] == "spoken"
        second = await say(playback, "如果需要帮忙，请说「护士，请帮我」。")
        observe(transcript("护士，唔该等阵", True, "late"))
        assert await anext(incoming) == start and backend.queue.empty()
        assert playback.audio.playing and not backend.chat.reply_wanted.is_set()
        assert all(m["role"] != "user" for m in backend.chat.messages)
        playback.audio.clear()
        assert (await second)["status"] == "spoken"


@pytest.mark.parametrize(
    ("mode", "result", "stop"),
    [
        ("shadow", "interrupt", False),
        ("active", "interrupt", True),
        ("active", "ignore", False),
        ("active", "wait", False),
        ("active", "yes", False),
        ("active", None, False),
    ],
)
async def test_isolated_classifier(
    tencent_pipeline, chat_service, playback, caplog, mode, result, stop
):
    caplog.set_level(logging.INFO, logger=interruption.__name__)
    text = "Excuse me, nurse, is it Tuesday?"
    async with tencent_pipeline(playback=playback, interrupt_mode=mode) as (
        backend,
        _,
        _,
        incoming,
    ):
        backend.chat.add_system("private context")
        active = await say(playback)
        observe = backend.asr.emit
        observe(ports.SpeechStarted("mic"))
        assert isinstance(await anext(incoming), ports.SpeechStarted)
        for _ in range(2):
            observe(transcript(text, False))
            observe(transcript(text, True))
        body = await chat_service[1].get()
        assert body["model"] == "llm" and body["stream"] is False and "tools" not in body
        assert len(body["messages"]) == 2 and "private context" not in str(body)
        assert text in body["messages"][1]["content"] and playback.audio.playing
        assert backend.chat.messages[-1] == {"role": "system", "content": "private context"}

        async def reply(_):
            return web.json_response(
                {"choices": [{"message": {"content": result}, "finish_reason": "stop"}]}
            )

        await chat_service[2].put(reply if result else 503)
        await asyncio.gather(*backend.gate.workers)
        assert (backend.chat.messages[-1]["role"] == "user") == stop
        assert playback.audio.playing != stop and not backend.gate.turns
        if stop:
            assert await anext(incoming) == transcript(text, True)
        else:
            assert backend.queue.empty() and chat_service[1].empty()
        assert f"mode={mode}" in caplog.text and "latency_ms=" in caplog.text
        assert text not in caplog.text
        playback.audio.clear()
        assert (await active)["status"] == ("interrupted" if stop else "spoken")


@pytest.mark.parametrize("when", ["gap", "error", "timeout", "new_playback", "new_input", "close"])
async def test_inflight_classifier_lifecycle(playback, monkeypatch, when):
    monkeypatch.setattr(interruption, "INTENT_TIMEOUT", 0.08 if when == "timeout" else 2)
    output, release, asked = [], asyncio.Event(), asyncio.Event()

    async def classify(*_):
        asked.set()
        await release.wait()
        return "interrupt"

    gate = interruption.WakeGate(playback, ["nurse"], "active", classify, output.append)
    active = await say(playback)
    start = ports.SpeechStarted("mic")
    gate.observe(start)
    gate.observe(transcript("Nurse, what time is it?", True))
    await asked.wait()
    if when == "new_playback":
        playback.audio.clear()
        assert (await active)["status"] == "spoken"
        active = await say(playback)
    elif when == "new_input":
        gate.observe(ports.SpeechStarted("later"))
        gate.observe(ports.InputDiscarded("later"))
    elif when in {"gap", "close"}:
        backend = PipelineBackend(AsyncMock(), AsyncMock())
        backend.gate = gate
        await (backend.clear_input() if when == "gap" else backend.close())
    elif when == "error":
        gate.observe(ports.InputDiscarded("mic"))
    if when != "timeout":
        release.set()
    await asyncio.gather(*gate.workers, return_exceptions=True)
    gate.observe(transcript("Nurse, help me", True))
    expected = [start, ports.SpeechStarted("later")] if when == "new_input" else [start]
    assert output == expected and playback.audio.playing and not gate.turns
    playback.audio.clear()
    assert (await active)["status"] == "spoken"


async def test_microphone_started_before_first_pcm_is_an_idle_turn():
    ready, release = asyncio.Event(), asyncio.Event()

    async def slow(*_):
        ready.set()
        await release.wait()
        yield b"pcm"

    speech = SpeechPlayback(slow, Speaker(), EventBus())
    output = []
    gate = interruption.WakeGate(speech, ["护士"], "rules", AsyncMock(), output.append)
    call = asyncio.create_task(speech.speak("hello", "en", 0, "female"))
    await ready.wait()
    start = ports.SpeechStarted("mic")
    gate.observe(start)
    release.set()
    while not speech.audio.playing:
        await asyncio.sleep(0)
    ordinary = transcript("今天天气怎么样？", True)
    gate.observe(ordinary)
    assert output == [start, ordinary] and speech.audio.playing
    speech.audio.clear()
    assert (await call)["status"] == "spoken"
