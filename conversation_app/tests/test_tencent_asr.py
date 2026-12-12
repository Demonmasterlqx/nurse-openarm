import asyncio
import json

import pytest
from nurse_conversation import ports
from nurse_conversation.backends import tencent_asr


async def sentence(ws, index, slice_type, text):
    await ws.send_json(
        {
            "code": 0,
            "result": {
                "index": index,
                "slice_type": slice_type,
                "voice_text_str": text,
            },
        }
    )


async def test_streaming_turn(tencent_pipeline, chat_service):
    async with tencent_pipeline() as (
        app,
        peers,
        packets,
        events,
    ):
        frame = bytes([0x11, 0]) * 480
        await app.send_audio(bytes(960))
        for _ in range(10):
            await app.send_audio(frame)
        assert peers.empty()
        await app.user_speech(True)
        item = (await anext(events)).item_id
        ws = await peers.get()
        assert await packets.get() == bytes([0x11, 0]) * 3200
        await sentence(ws, 0, 1, "北")
        await sentence(ws, 0, 1, "别")
        await sentence(ws, 0, 2, "别动")
        for text in ("北", "别", "别动"):
            assert await anext(events) == ports.Transcript(
                "user", item, text, False, replace=True
            )
        await app.user_speech(False)
        await asyncio.sleep(0.03)
        await app.user_speech(True)
        await app.send_audio(frame)
        await sentence(ws, 1, 2, "左手")  # short segment with only a final
        assert await anext(events) == ports.Transcript(
            "user", item, "别动左手", False, replace=True
        )
        await app.user_speech(False)
        assert await packets.get() == bytes([0x11, 0]) * 320
        assert json.loads(await packets.get()) == {"type": "end"}
        assert chat_service[1].empty() and peers.empty()
        await ws.send_json({"code": 0, "final": 1})
        await ws.close()
        assert await anext(events) == ports.Transcript("user", item, "别动左手", True)
        assert (await chat_service[1].get())["messages"][-1]["content"] == "别动左手"
        assert chat_service[1].empty()
        await chat_service[2].put(
            b'data: {"choices":[{"delta":{},"finish_reason":"stop"}]}\n\n'
        )


@pytest.mark.parametrize("failure", ["clear", "quota", "disconnect", "no_final"])
async def test_discard_and_recover(
    tencent_pipeline, chat_service, monkeypatch, failure
):
    monkeypatch.setattr(tencent_asr, "IO_TIMEOUT", 0.7)
    async with tencent_pipeline() as (
        app,
        peers,
        packets,
        events,
    ):
        await app.user_speech(True)
        first = (await anext(events)).item_id
        ws = await peers.get()
        await sentence(ws, 0, 2, "旧指令")
        assert (await anext(events)).text == "旧指令"
        if failure == "clear":
            await app.clear_input()
        else:
            if failure == "quota":
                await ws.send_json({"code": 4004, "message": "资源包耗尽"})
            elif failure == "disconnect":
                await ws.close()
            else:
                await app.user_speech(False)
                assert json.loads(await packets.get()) == {"type": "end"}
            error = await anext(events)
            assert isinstance(error, ports.BackendError) and not error.fatal
            if failure == "quota":
                assert "4004" in error.message
        await app.user_speech(False)
        await asyncio.sleep(tencent_asr.END_GRACE + 0.03)
        assert chat_service[1].empty()
        await app.user_speech(True)
        second = (await anext(events)).item_id
        assert first != second
        new = await peers.get()
        await app.user_speech(False)
        assert json.loads(await packets.get()) == {"type": "end"}
        await sentence(new, 0, 2, "新指令")
        await new.send_json({"code": 0, "final": 1})
        await new.close()
        assert (await anext(events)).text == "新指令"
        assert await anext(events) == ports.Transcript("user", second, "新指令", True)
        assert (await chat_service[1].get())["messages"][-1]["content"] == "新指令"
        await chat_service[2].put(
            b'data: {"choices":[{"delta":{},"finish_reason":"stop"}]}\n\n'
        )


async def test_delayed_final_keeps_turn_order(
    tencent_pipeline, chat_service
):
    async with tencent_pipeline() as (
        app,
        peers,
        packets,
        events,
    ):
        streams = []
        for text in ("一", "二"):
            await app.user_speech(True)
            item = (await anext(events)).item_id
            ws = await peers.get()
            streams.append((ws, item, text))
            await app.user_speech(False)
            assert json.loads(await packets.get()) == {"type": "end"}
        for ws, item, text in reversed(streams):
            await sentence(ws, 0, 2, text)
            assert await anext(events) == ports.Transcript(
                "user", item, text, False, replace=True
            )
            await ws.send_json({"code": 0, "final": 1})
            await ws.close()
            if text == "二":
                assert chat_service[1].empty()
        for _, item, text in streams:
            assert await anext(events) == ports.Transcript("user", item, text, True)
        assert [
            m["content"]
            for m in (await chat_service[1].get())["messages"]
            if m["role"] == "user"
        ] == ["一", "二"]
        await chat_service[2].put(
            b'data: {"choices":[{"delta":{},"finish_reason":"stop"}]}\n\n'
        )


@pytest.mark.parametrize('failure', ['empty', 'quota', 'gap'])
async def test_overlapping_turn_cleanup(tencent_pipeline, failure):
    from unittest.mock import Mock

    from nurse_conversation.speech import Utterance

    playback = Mock(current=Utterance('Welcome'))
    async with tencent_pipeline(playback=playback) as (app, peers, packets, events):
        await app.user_speech(True)
        item = (await anext(events)).item_id
        ws = await peers.get()
        await sentence(ws, 0, 1, '护士')
        await app.user_speech(False)
        await app.user_speech(True)  # Same ASR stream during the end grace period.
        assert list(app.gate.turns) == [item]
        if failure == 'gap':
            await app.clear_input()
        elif failure == 'quota':
            await ws.send_json({'code': 4004, 'message': 'quota'})
            assert isinstance(await anext(events), ports.BackendError)
        else:
            await app.user_speech(False)
            assert json.loads(await packets.get()) == {'type': 'end'}
            await sentence(ws, 0, 2, '')
            await ws.send_json({'code': 0, 'final': 1})
        while app.gate.turns:
            await asyncio.sleep(0.01)
        assert app.queue.empty() and not app.chat.reply_wanted.is_set()
        playback.interrupt.assert_not_called()
        await ws.close()
