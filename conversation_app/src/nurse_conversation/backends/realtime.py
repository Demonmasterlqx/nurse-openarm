"""OpenAI-compatible Realtime WebSocket backend.  Coupling: network."""

import asyncio
import base64
import json
from collections.abc import AsyncIterator
from urllib.parse import parse_qsl, urlencode, urlsplit, urlunsplit

from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed

from ..ports import (
    SAMPLE_RATE,
    AudioOut,
    BackendError,
    BackendEvent,
    ResponseDone,
    SessionConfig,
    SpeechStarted,
    ToolCall,
    Transcript,
)


class RealtimeBackend:
    """Implements ports.ConversationBackend over the Realtime event protocol.

    connect: open `{url}?model={model}` with `Authorization: Bearer {key}` when a
      key is set; send `session.update` with instructions, voice, tools,
      pcm16 in/out at 24 kHz, server_vad turn detection and input transcription.
    send_audio: `input_audio_buffer.append` (base64).
    send_text: `conversation.item.create` (user input_text) + `response.create`.
    send_tool_result: `conversation.item.create` (function_call_output) + `response.create`.
    inject: `conversation.item.create` (system message input_text);
      `response.create` when respond is True.
    interrupt: `response.cancel`, then `conversation.item.truncate` of the
      current assistant item. V1 truncates at the duration of audio emitted
      for that item so far; it overstates what was heard by the playback
      buffer length, which is accepted.
    events: map server events to ports types:
      response.audio.delta                         -> AudioOut
      response.audio_transcript.delta / .done      -> Transcript(role="assistant")
      conversation.item.input_audio_transcription.completed -> Transcript(role="user", final=True)
      response.function_call_arguments.done        -> ToolCall (arguments json-decoded)
      input_audio_buffer.speech_started            -> SpeechStarted
      response.done                                -> ResponseDone
      error                                        -> BackendError
    A closed socket ends the iterator; no reconnect in V1.
    """

    def __init__(self, url: str, api_key: str, model: str) -> None:
        parts = urlsplit(url)
        query = dict(parse_qsl(parts.query, keep_blank_values=True))
        query["model"] = model
        self.url = urlunsplit(parts._replace(query=urlencode(query)))
        self.headers = {"Authorization": f"Bearer {api_key}"} if api_key else {}
        self.socket = None
        self.writing = asyncio.Lock()
        self.audio_item = None
        self.audio_bytes = 0

    async def connect(self, session: SessionConfig) -> None:
        self.socket = await connect(self.url, additional_headers=self.headers)
        settings = dict(
            instructions=session.instructions,
            tools=session.tools,
            modalities=["text", "audio"],
            input_audio_format="pcm16",
            output_audio_format="pcm16",
            turn_detection={"type": "server_vad"},
            input_audio_transcription={"model": "whisper-1"},
        )
        if session.voice:
            settings["voice"] = session.voice
        await self._send({"type": "session.update", "session": settings})

    async def _send(self, *events):
        async with self.writing:
            for event in events:
                await self.socket.send(json.dumps(event, ensure_ascii=False))

    async def _item(self, item, respond):
        messages = [{"type": "conversation.item.create", "item": item}]
        if respond:
            messages.append({"type": "response.create"})
        await self._send(*messages)

    async def _message(self, role, text, respond):
        await self._item(
            {
                "type": "message",
                "role": role,
                "content": [{"type": "input_text", "text": text}],
            },
            respond,
        )

    async def send_audio(self, pcm: bytes) -> None:
        await self._send(
            {
                "type": "input_audio_buffer.append",
                "audio": base64.b64encode(pcm).decode("ascii"),
            }
        )

    async def send_text(self, text: str) -> None:
        await self._message("user", text, True)

    def events(self) -> AsyncIterator[BackendEvent]:
        return self._events()

    async def _events(self):
        try:
            async for frame in self.socket:
                event = json.loads(frame)
                match event["type"]:
                    case "response.audio.delta":
                        item = (event["item_id"], event["content_index"])
                        if item != self.audio_item:
                            self.audio_item, self.audio_bytes = item, 0
                        pcm = base64.b64decode(event["delta"], validate=True)
                        self.audio_bytes += len(pcm)
                        yield AudioOut(pcm)
                    case "response.audio_transcript.delta":
                        yield Transcript("assistant", event["item_id"], event["delta"], False)
                    case "response.audio_transcript.done":
                        yield Transcript("assistant", event["item_id"], event["transcript"], True)
                    case "conversation.item.input_audio_transcription.completed":
                        yield Transcript("user", event["item_id"], event["transcript"], True)
                    case "response.function_call_arguments.done":
                        try:
                            arguments = json.loads(event["arguments"])
                        except json.JSONDecodeError as exc:
                            await self.send_tool_result(
                                event["call_id"],
                                {"error": f"invalid tool arguments: {exc.msg}"},
                            )
                            continue
                        yield ToolCall(event["call_id"], event["name"], arguments)
                    case "input_audio_buffer.speech_started":
                        yield SpeechStarted()
                    case "response.done":
                        yield ResponseDone()
                    case "error":
                        yield BackendError(event["error"]["message"])
        except ConnectionClosed:
            return

    async def send_tool_result(self, call_id: str, result: dict) -> None:
        await self._item(
            {
                "type": "function_call_output",
                "call_id": call_id,
                "output": json.dumps(result, ensure_ascii=False),
            },
            True,
        )

    async def inject(self, text: str, respond: bool) -> None:
        await self._message("system", text, respond)

    async def interrupt(self) -> None:
        messages = [{"type": "response.cancel"}]
        if self.audio_item is not None:
            item_id, index = self.audio_item
            messages.append(
                {
                    "type": "conversation.item.truncate",
                    "item_id": item_id,
                    "content_index": index,
                    "audio_end_ms": self.audio_bytes * 1000 // (SAMPLE_RATE * 2),
                }
            )
        await self._send(*messages)

    async def close(self) -> None:
        if self.socket is not None:
            await self.socket.close()
