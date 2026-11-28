import asyncio
import base64
import json
from contextlib import asynccontextmanager
from urllib.parse import parse_qs, urlsplit

import pytest
from websockets.asyncio.server import serve

from nurse_conversation import ports
from nurse_conversation.backends.realtime import RealtimeBackend


@asynccontextmanager
async def session(model="test model", audio=True):
    peers = asyncio.Queue()

    async def accept(ws):
        await peers.put(ws)
        await ws.wait_closed()

    async with serve(accept, "127.0.0.1", 0) as server, asyncio.timeout(5):
        port = server.sockets[0].getsockname()[1]
        url = f"ws://127.0.0.1:{port}/session?tenant=local&model=url-model"
        backend = RealtimeBackend(url, "test-key", model)
        config = ports.SessionConfig(
            "护理助手", [{"type": "function", "name": "wave"}], "alloy", "", audio
        )
        connecting = asyncio.create_task(backend.connect(config))
        ws = await peers.get()
        assert ws.request.headers["Authorization"] == "Bearer test-key"
        assert parse_qs(urlsplit(ws.request.path).query) == {
            "tenant": ["local"],
            "model": [model or "url-model"],
        }
        assert json.loads(await ws.recv()) == {
            "type": "session.update",
            "session": {
                "instructions": config.instructions,
                "voice": "alloy",
                "tools": config.tools,
                "modalities": ["text", "audio"] if audio else ["text"],
                "input_audio_format": "pcm16",
                "output_audio_format": "pcm16",
                "turn_detection": {"type": "server_vad"},
                "input_audio_transcription": {"model": "whisper-1"},
            },
        }
        assert not connecting.done()
        await ws.send(json.dumps({"type": "session.updated"}))
        await connecting
        events = asyncio.Queue()

        async def listen():
            async for event in backend.events():
                await events.put(event)
            await events.put(None)

        reader = asyncio.create_task(listen())
        try:
            yield backend, ws, events
        finally:
            await backend.close()
            await reader


def done(response_id, status, output=()):
    return {
        "type": "response.done",
        "response": {
            "id": response_id,
            "status": status,
            "output": output,
            "status_details": {"reason": "test reason"},
        },
    }


def call(name, call_id, arguments="{}", status="completed"):
    return dict(
        type="function_call", name=name, call_id=call_id, arguments=arguments, status=status
    )


async def receive(ws):
    return json.loads(await ws.recv())


async def test_realtime_wire_protocol():
    async with session(model="") as (backend, ws, events):
        pcm = bytes(range(240)) * 4
        encoded = base64.b64encode(pcm).decode()
        await backend.send_audio(pcm)
        assert await receive(ws) == {"type": "input_audio_buffer.append", "audio": encoded}
        await backend.clear_input()
        assert await receive(ws) == {"type": "input_audio_buffer.clear"}
        await backend.inject("record", False)
        await backend.send_text("你好")
        for role, text in [("system", "record"), ("user", "你好")]:
            assert (await receive(ws))["item"] == {
                "type": "message",
                "role": role,
                "content": [{"type": "input_text", "text": text}],
            }
        assert (await receive(ws))["type"] == "response.create"
        await ws.send(json.dumps({"type": "response.created", "response": {"id": "r"}}))
        for msg, expected in [
            (
                {
                    "type": "response.audio.delta",
                    "response_id": "r",
                    "item_id": "a",
                    "content_index": 0,
                    "delta": encoded,
                },
                ports.AudioOut(pcm),
            ),
            (
                {"type": "response.audio_transcript.delta", "item_id": "a", "delta": "你"},
                ports.Transcript("assistant", "a", "你", False),
            ),
            (
                {"type": "response.audio_transcript.done", "item_id": "a", "transcript": "你好"},
                ports.Transcript("assistant", "a", "你好", True),
            ),
            (
                {
                    "type": "conversation.item.input_audio_transcription.completed",
                    "item_id": "u",
                    "transcript": "hi",
                },
                ports.Transcript("user", "u", "hi", True),
            ),
            ({"type": "input_audio_buffer.speech_started", "item_id": "u"}, ports.SpeechStarted("u")),
        ]:
            await ws.send(json.dumps(msg))
            assert await events.get() == expected
        await backend.interrupt()
        assert await receive(ws) == {"type": "response.cancel", "response_id": "r"}
        truncate = {
            "type": "conversation.item.truncate",
            "item_id": "a",
            "content_index": 0,
            "audio_end_ms": 20,
        }
        assert await receive(ws) == truncate
        await ws.send(json.dumps(done("r", "completed", [call("wave", "withdrawn")])))
        assert await events.get() == ports.ResponseDone()
        await ws.send(json.dumps({"type": "response.created", "response": {"id": "new"}}))
        await ws.send(json.dumps({"type": "input_audio_buffer.speech_started"}))
        assert await events.get() == ports.SpeechStarted()
        await backend.interrupt()  # Previous audio is draining while another response is active.
        assert await receive(ws) == truncate
        await ws.close()
        assert await events.get() is None


@pytest.mark.parametrize("status", ["cancelled", "incomplete", "failed", "completed"])
async def test_only_completed_function_items_run(status):
    async with session() as (_, ws, events):
        await ws.send(
            json.dumps(
                {
                    "type": "response.function_call_arguments.done",
                    "response_id": "r",
                    "name": "wave",
                    "arguments": "{}",
                    "call_id": "a",
                }
            )
        )
        await ws.send(
            json.dumps(
                done("r", status, [call("wave", "a"), call("hug", "b", status="incomplete")])
            )
        )
        assert await events.get() == ports.ResponseDone()
        if status == "completed":
            assert await events.get() == ports.ToolCall("a", "wave", {})
        if status in {"incomplete", "failed"}:
            assert "test reason" in (await events.get()).message
        await ws.close()
        assert await events.get() is None


async def test_multiple_tools_and_text_share_one_continuation():
    async with session() as (backend, ws, events):
        await backend.send_text("first")
        await receive(ws)
        assert (await receive(ws))["type"] == "response.create"
        await backend.send_text("second")  # Before the server even acknowledges the first response.
        assert (await receive(ws))["item"]["role"] == "user"
        await ws.send(json.dumps({"type": "response.created", "response": {"id": "r"}}))
        await ws.send(
            json.dumps(done("r", "completed", [call("wave", "a"), call("salute", "b", "{")]))
        )
        assert await events.get() == ports.ResponseDone()
        assert await events.get() == ports.ToolCall("a", "wave", {})
        invalid = (await receive(ws))["item"]
        assert invalid["call_id"] == "b" and "error" in json.loads(invalid["output"])
        await backend.inject("安全检查失败", True)
        assert (await receive(ws))["item"]["role"] == "system"
        await backend.send_tool_result("a", {"status": "rejected"})
        assert (await receive(ws))["item"]["call_id"] == "a"
        assert (await receive(ws))["type"] == "response.create"
        with pytest.raises(TimeoutError):
            await asyncio.wait_for(ws.recv(), 0.03)


async def test_session_error_and_abnormal_close_are_distinct():
    async with session() as (_, ws, events):
        await ws.send(json.dumps({"type": "error", "error": {"message": "bad request"}}))
        assert await events.get() == ports.BackendError("bad request")
        await ws.send(json.dumps({"type": "input_audio_buffer.speech_started"}))
        assert await events.get() == ports.SpeechStarted()
        await ws.close(1011, "service failed")
        error = await events.get()
        assert error.fatal and "1011" in error.message and "service failed" in error.message


async def test_server_vad_wins_concurrent_response_create():
    async with session() as (backend, ws, events):
        await backend.send_text("first")
        await receive(ws)
        creation = await receive(ws)
        await ws.send(json.dumps({"type": "response.created", "response": {"id": "server-vad"}}))
        await ws.send(
            json.dumps(
                {
                    "type": "error",
                    "error": {
                        "event_id": creation["event_id"],
                        "code": "conversation_already_has_active_response",
                        "message": "already active",
                    },
                }
            )
        )
        assert await events.get() == ports.BackendError("already active")
        await backend.inject("another turn", True)
        assert (await receive(ws))["item"]["role"] == "system"
        await ws.send(json.dumps(done("server-vad", "completed")))
        assert await events.get() == ports.ResponseDone()
        assert (await receive(ws))["type"] == "response.create"


async def test_close_during_session_setup_reports_reason():
    async def fail(ws):
        await ws.recv()
        await ws.close(1011, "setup failure")

    async with serve(fail, "127.0.0.1", 0) as server:
        port = server.sockets[0].getsockname()[1]
        backend = RealtimeBackend(f"ws://127.0.0.1:{port}", "", "")
        try:
            with pytest.raises(ConnectionError, match="1011.*setup failure"):
                await backend.connect(ports.SessionConfig("", [], "", "", True))
        finally:
            await backend.close()


async def test_waiting_turn_gets_reply_after_prior_creation_is_refused():
    async with session() as (backend, ws, events):
        await backend.send_text("first")
        await receive(ws)
        first = await receive(ws)
        await backend.send_text("second")
        assert (await receive(ws))["item"]["role"] == "user"
        await ws.send(
            json.dumps(
                {
                    "type": "error",
                    "error": {"event_id": first["event_id"], "message": "request refused"},
                }
            )
        )
        assert await events.get() == ports.BackendError("request refused")
        second = await receive(ws)
        assert second["type"] == "response.create" and second["event_id"] != first["event_id"]


async def test_text_session_and_image_after_tool_outputs():
    async with session(audio=False) as (backend, ws, events):
        for kind, key, final in [("delta", "delta", False), ("done", "text", True)]:
            await ws.send(
                json.dumps({"type": "response.text." + kind, "item_id": "a", key: "你好"})
            )
            assert await events.get() == ports.Transcript("assistant", "a", "你好", final)
        await ws.send(
            json.dumps(done("r", "completed", [call("camera", "cam"), call("wave", "arm")]))
        )
        assert await events.get() == ports.ResponseDone()
        assert (await events.get()).name == "camera" and (await events.get()).name == "wave"
        await backend.attach_image(b"abc", "look")
        await backend.send_tool_result("cam", {"status": "captured"})
        await backend.send_tool_result("arm", {"status": "accepted"})
        assert [(await receive(ws))["item"]["call_id"] for _ in range(2)] == ["cam", "arm"]
        assert (await receive(ws))["item"] == {
            "type": "message",
            "role": "user",
            "content": [
                {"type": "input_text", "text": "look"},
                {"type": "input_image", "image_url": "data:image/jpeg;base64,YWJj"},
            ],
        }
        assert (await receive(ws))["type"] == "response.create"
