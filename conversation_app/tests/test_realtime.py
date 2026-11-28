import asyncio
import base64
import json
from urllib.parse import parse_qs, urlsplit

from nurse_conversation import ports
from nurse_conversation.backends.realtime import RealtimeBackend
from websockets.asyncio.server import serve


async def test_realtime_wire_protocol():
    peers = asyncio.Queue()

    async def accept(ws):
        await peers.put(ws)
        await ws.wait_closed()

    async with serve(accept, "127.0.0.1", 0) as server, asyncio.timeout(5):
        port = server.sockets[0].getsockname()[1]
        backend = RealtimeBackend(
            f"ws://127.0.0.1:{port}/session?tenant=local", "test-key", "test model"
        )
        session = ports.SessionConfig(
            "护理助手", [{"type": "function", "name": "wave"}], "alloy", ""
        )
        await backend.connect(session)
        ws = await peers.get()
        assert ws.request.headers["Authorization"] == "Bearer test-key"
        assert parse_qs(urlsplit(ws.request.path).query) == {
            "tenant": ["local"],
            "model": ["test model"],
        }

        async def receive():
            return json.loads(await ws.recv())

        assert await receive() == {
            "type": "session.update",
            "session": {
                "instructions": session.instructions,
                "voice": "alloy",
                "tools": session.tools,
                "modalities": ["text", "audio"],
                "input_audio_format": "pcm16",
                "output_audio_format": "pcm16",
                "turn_detection": {"type": "server_vad"},
                "input_audio_transcription": {"model": "whisper-1"},
            },
        }
        pcm = bytes(range(240)) * 4
        encoded = base64.b64encode(pcm).decode()
        await backend.send_audio(pcm)
        assert await receive() == {
            "type": "input_audio_buffer.append",
            "audio": encoded,
        }
        await backend.send_text("你好")
        await backend.inject("record", False)
        await backend.inject("speak", True)
        for role, text, respond in [
            ("user", "你好", True),
            ("system", "record", False),
            ("system", "speak", True),
        ]:
            assert await receive() == {
                "type": "conversation.item.create",
                "item": {
                    "type": "message",
                    "role": role,
                    "content": [{"type": "input_text", "text": text}],
                },
            }
            if respond:
                assert await receive() == {"type": "response.create"}

        stream = backend.events()
        await ws.send(json.dumps({"type": "session.updated"}))
        messages = [
            (
                {
                    "type": "response.audio.delta",
                    "item_id": "previous",
                    "content_index": 1,
                    "delta": encoded,
                },
                ports.AudioOut(pcm),
            ),
            *[
                (
                    {
                        "type": "response.audio.delta",
                        "item_id": "a",
                        "content_index": 0,
                        "delta": encoded,
                    },
                    ports.AudioOut(pcm),
                )
            ]
            * 2,
            (
                {
                    "type": "response.audio_transcript.delta",
                    "item_id": "a",
                    "delta": "你",
                },
                ports.Transcript("assistant", "a", "你", False),
            ),
            (
                {
                    "type": "response.audio_transcript.done",
                    "item_id": "a",
                    "transcript": "你好",
                },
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
            (
                {
                    "type": "response.function_call_arguments.done",
                    "name": "salute",
                    "call_id": "c",
                    "arguments": '{"side":"left"}',
                },
                ports.ToolCall("c", "salute", {"side": "left"}),
            ),
            ({"type": "input_audio_buffer.speech_started"}, ports.SpeechStarted()),
            ({"type": "response.done"}, ports.ResponseDone()),
            (
                {"type": "error", "error": {"message": "test"}},
                ports.BackendError("test"),
            ),
        ]
        for message, expected in messages:
            await ws.send(json.dumps(message))
            assert await anext(stream) == expected
        await backend.interrupt()
        assert await receive() == {"type": "response.cancel"}
        assert await receive() == {
            "type": "conversation.item.truncate",
            "item_id": "a",
            "content_index": 0,
            "audio_end_ms": 40,
        }
        await backend.send_tool_result("c", {"status": "accepted"})
        result = await receive()
        assert result["type"] == "conversation.item.create" and result["item"]["call_id"] == "c"
        assert result["item"]["type"] == "function_call_output" and json.loads(
            result["item"]["output"]
        ) == {"status": "accepted"}
        assert await receive() == {"type": "response.create"}
        await ws.send(
            json.dumps(
                {
                    "type": "response.function_call_arguments.done",
                    "call_id": "bad",
                    "name": "wave",
                    "arguments": "{",
                }
            )
        )
        await ws.send(json.dumps({"type": "response.done"}))
        assert await anext(stream) == ports.ResponseDone()
        assert "error" in json.loads((await receive())["item"]["output"])
        assert await receive() == {"type": "response.create"}
        await ws.close()
        assert await anext(stream, None) is None
        await backend.close()
