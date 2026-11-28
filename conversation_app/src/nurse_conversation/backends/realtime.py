"""Realtime WebSocket backend, using the project's existing wire protocol."""

import asyncio
import base64
import json
from urllib.parse import parse_qsl, urlencode, urlsplit, urlunsplit
from uuid import uuid4

from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed, ConnectionClosedError

from ..ports import (
    SAMPLE_RATE,
    AudioOut,
    BackendError,
    ResponseDone,
    SessionConfig,
    SpeechStarted,
    ToolCall,
    Transcript,
)


class RealtimeBackend:
    def __init__(self, url: str, api_key: str, model: str) -> None:
        if model:
            parts = urlsplit(url)
            query = dict(parse_qsl(parts.query, keep_blank_values=True), model=model)
            url = urlunsplit(parts._replace(query=urlencode(query)))
        self.url = url
        self.headers = {"Authorization": f"Bearer {api_key}"} if api_key else {}
        self.socket = None
        self.writing = asyncio.Lock()
        self.creating = None  # client event ID until response.created
        self.active = None  # server response ID during generation
        self.want_reply = False
        self.open_calls = set()
        self.images = []
        self.audio_item = None
        self.audio_bytes = 0
        self.canceled = None

    async def connect(self, session: SessionConfig) -> None:
        self.audio = session.audio
        self.socket = await connect(self.url, additional_headers=self.headers)
        settings = dict(
            instructions=session.instructions,
            tools=session.tools,
            modalities=["text", "audio"] if session.audio else ["text"],
            input_audio_format="pcm16",
            output_audio_format="pcm16",
            turn_detection={"type": "server_vad"},
            input_audio_transcription={"model": "whisper-1"},
        )
        if session.voice:
            settings["voice"] = session.voice
        try:
            await self._send({"type": "session.update", "session": settings})
            async with asyncio.timeout(10):
                while True:
                    event = json.loads(await self.socket.recv())
                    if event["type"] == "session.updated":
                        return
                    if event["type"] == "error":
                        raise ConnectionError(event["error"]["message"])
        except ConnectionClosed as exc:
            raise ConnectionError(str(exc)) from exc
        except TimeoutError as exc:
            raise ConnectionError("等待 session.updated 超时") from exc

    async def _send(self, *events):
        async with self.writing:
            for event in events:
                await self.socket.send(json.dumps(event, ensure_ascii=False))

    async def _flush_reply(self):
        if self.want_reply and not (self.creating or self.active or self.open_calls):
            self.want_reply = False
            self.creating = uuid4().hex
            await self._send({"type": "response.create", "event_id": self.creating})

    async def _message(self, role, text, respond):
        item = {"type": "message", "role": role, "content": [{"type": "input_text", "text": text}]}
        await self._send({"type": "conversation.item.create", "item": item})
        if respond:
            self.want_reply = True
            await self._flush_reply()

    async def send_audio(self, pcm: bytes) -> None:
        await self._send(
            {"type": "input_audio_buffer.append", "audio": base64.b64encode(pcm).decode("ascii")}
        )

    async def clear_input(self):
        await self._send({"type": "input_audio_buffer.clear"})

    async def send_text(self, text: str) -> None:
        await self._message("user", text, True)

    async def events(self):
        try:
            async for frame in self.socket:
                event = json.loads(frame)
                match event["type"]:
                    case "response.created":
                        self.creating = None
                        self.active = event["response"]["id"]
                    case "response.audio.delta" if self.audio:
                        item = (event["response_id"], event["item_id"], event["content_index"])
                        if item != self.audio_item:
                            self.audio_item, self.audio_bytes = item, 0
                        pcm = base64.b64decode(event["delta"], validate=True)
                        self.audio_bytes += len(pcm)
                        yield AudioOut(pcm)
                    case "response.audio_transcript.delta" | "response.text.delta":
                        yield Transcript("assistant", event["item_id"], event["delta"], False)
                    case "response.audio_transcript.done":
                        yield Transcript("assistant", event["item_id"], event["transcript"], True)
                    case "response.text.done":
                        yield Transcript("assistant", event["item_id"], event["text"], True)
                    case "conversation.item.input_audio_transcription.completed":
                        yield Transcript("user", event["item_id"], event["transcript"], True)
                    case "input_audio_buffer.speech_started":
                        yield SpeechStarted(event.get("item_id"))
                    case "response.done":
                        response = event["response"]
                        self.creating = None
                        if self.active == response["id"]:
                            self.active = None
                        calls = []
                        if response["status"] == "completed" and response["id"] != self.canceled:
                            calls = [
                                i
                                for i in response["output"]
                                if i["type"] == "function_call" and i.get("status") == "completed"
                            ]
                        self.open_calls.update(i["call_id"] for i in calls)
                        yield ResponseDone()
                        if response["status"] in {"failed", "incomplete"}:
                            yield BackendError(
                                json.dumps(response["status_details"], ensure_ascii=False)
                            )
                        for item in calls:
                            try:
                                arguments = json.loads(item["arguments"])
                            except json.JSONDecodeError as exc:
                                await self.send_tool_result(
                                    item["call_id"], {"error": f"invalid tool arguments: {exc.msg}"}
                                )
                            else:
                                yield ToolCall(item["call_id"], item["name"], arguments)
                        await self._flush_reply()
                    case "error":
                        error = event["error"]
                        if error.get("code") == "conversation_already_has_active_response":
                            # Server VAD can create a response before our request reaches it.
                            self.want_reply = True
                            self.creating = error["event_id"]
                        elif self.creating and error.get("event_id") == self.creating:
                            self.creating = None
                            await self._flush_reply()
                        yield BackendError(error["message"])
        except ConnectionClosedError as exc:
            yield BackendError(str(exc), fatal=True)

    async def send_tool_result(self, call_id: str, result: dict) -> None:
        item = {
            "type": "function_call_output",
            "call_id": call_id,
            "output": json.dumps(result, ensure_ascii=False),
        }
        await self._send({"type": "conversation.item.create", "item": item})
        if len(self.open_calls) == 1 and self.images:
            images, self.images = self.images, []
            await self._send(*images)
        self.open_calls.remove(call_id)
        self.want_reply = True
        await self._flush_reply()

    async def attach_image(self, jpeg: bytes, note: str) -> None:
        url = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
        item = {
            "type": "message",
            "role": "user",
            "content": [
                {"type": "input_text", "text": note},
                {"type": "input_image", "image_url": url},
            ],
        }
        event = {"type": "conversation.item.create", "item": item}
        if self.open_calls:
            self.images.append(event)
        else:
            await self._send(event)

    async def inject(self, text: str, respond: bool) -> None:
        await self._message("system", text, respond)

    async def user_speech(self, active: bool) -> None:
        pass

    async def interrupt(self) -> None:
        if self.audio_item is None:
            return
        response_id, item_id, index = self.audio_item
        messages = []
        if self.active == response_id:
            self.canceled = response_id
            messages.append({"type": "response.cancel", "response_id": response_id})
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
