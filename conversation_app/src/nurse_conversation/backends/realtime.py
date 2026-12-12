"""Text-only Realtime WebSocket backend."""

import asyncio
import base64
import json
from urllib.parse import parse_qsl, urlencode, urlsplit, urlunsplit
from uuid import uuid4

from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed, ConnectionClosedError

from .. import dialogue_log
from ..dialogue_log.stream import Responses
from ..ports import (
    BackendError,
    ResponseDone,
    SessionConfig,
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
        self.trace = Responses()
        self.text_responses = set()

    async def connect(self, session: SessionConfig) -> None:
        if session.audio:
            raise ValueError("realtime requires --text")
        self.socket = await connect(self.url, additional_headers=self.headers)
        settings = dict(
            instructions=session.instructions,
            tools=session.tools,
            modalities=["text"],
        )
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
            self.trace.start("response.create")
            await self._send({"type": "response.create", "event_id": self.creating})

    async def _message(self, role, text, respond):
        item = {"type": "message", "role": role, "content": [{"type": "input_text", "text": text}]}
        await self._send({"type": "conversation.item.create", "item": item})
        if respond:
            self.want_reply = True
            await self._flush_reply()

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
                        self.trace.created(self.active)
                    case "response.text.delta":
                        yield Transcript("assistant", event["item_id"], event["delta"], False)
                    case "response.text.done":
                        response_id = event.get("response_id") or self.active
                        self.text_responses.add(response_id)
                        dialogue_log.link(event["item_id"], self.trace.responses.get(response_id))
                        yield Transcript("assistant", event["item_id"], event["text"], True)
                    case "response.done":
                        response = event["response"]
                        request = self.trace.done(response, observed=response["id"] in self.text_responses)
                        self.text_responses.discard(response["id"])
                        self.creating = None
                        if self.active == response["id"]:
                            self.active = None
                        calls = []
                        if response["status"] == "completed":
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
                                dialogue_log.wire_call(request, item["call_id"], item["name"], None, invalid_json=True)
                                await self.send_tool_result(
                                    item["call_id"], {"error": f"invalid tool arguments: {exc.msg}"}
                                )
                            else:
                                dialogue_log.wire_call(request, item["call_id"], item["name"], arguments)
                                yield ToolCall(item["call_id"], item["name"], arguments)
                        await self._flush_reply()
                    case "error":
                        error = event["error"]
                        self.trace.error(error)
                        if error.get("code") == "conversation_already_has_active_response":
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
        dialogue_log.wire_result(call_id, result)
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
        dialogue_log.injection(text, respond)
        await self._message("system", text, respond)

    async def interrupt(self) -> None:
        pass

    async def close(self) -> None:
        if self.socket is not None:
            await self.socket.close()
