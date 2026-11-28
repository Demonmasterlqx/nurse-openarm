"""Deterministic backend without any model.  Coupling: none.

Used for simulation runs, UI development and tests. Text-only: send_audio is
ignored and no AudioOut is produced.

send_text grammar:
  /<tool> [key=value ...]   -> emits ToolCall(name=<tool>, arguments={key: value})
                               with a fresh call_id
  anything else             -> emits assistant Transcript "收到：<text>" (final)
                               and ResponseDone
send_tool_result            -> emits assistant Transcript "<tool> -> <json result>"
                               and ResponseDone
inject(text, respond)       -> emits assistant Transcript "[系统] <text>" when
                               respond is True, then ResponseDone
"""

import asyncio
import json
from collections.abc import AsyncIterator
from uuid import uuid4

from ..ports import BackendEvent, ResponseDone, SessionConfig, ToolCall, Transcript


class ScriptedBackend:
    def __init__(self) -> None:
        self.queue = asyncio.Queue()
        self.calls = {}
        self.images = []

    def reply(self, text):
        self.queue.put_nowait(Transcript("assistant", uuid4().hex, text, True))
        self.queue.put_nowait(ResponseDone())

    async def connect(self, session: SessionConfig) -> None:
        pass

    async def send_audio(self, pcm: bytes) -> None:
        pass

    async def clear_input(self) -> None:
        pass

    async def send_text(self, text: str) -> None:
        parts = text.split()
        if (
            parts
            and parts[0].startswith("/")
            and len(parts[0]) > 1
            and all("=" in arg for arg in parts[1:])
        ):
            name = parts[0][1:]
            args = dict(arg.split("=", 1) for arg in parts[1:])
            call_id = uuid4().hex
            self.calls[call_id] = name
            self.queue.put_nowait(ToolCall(call_id, name, args))
        else:
            self.reply(f"收到：{text}")

    async def events(self) -> AsyncIterator[BackendEvent]:
        while (event := await self.queue.get()) is not None:
            yield event

    async def send_tool_result(self, call_id: str, result: dict) -> None:
        name = self.calls.pop(call_id)
        if not self.calls:
            for image in self.images:
                self.queue.put_nowait(image)
            self.images.clear()
        self.reply(f"{name} -> {json.dumps(result, ensure_ascii=False)}")

    async def attach_image(self, jpeg: bytes, note: str) -> None:
        event = Transcript("assistant", uuid4().hex, f"[看到图片] {note}，{len(jpeg)} 字节", True)
        if self.calls:
            self.images.append(event)
        else:
            self.queue.put_nowait(event)

    async def inject(self, text: str, respond: bool) -> None:
        if respond:
            self.reply(f"[系统] {text}")

    async def user_speech(self, active: bool) -> None:
        pass

    async def interrupt(self) -> None:
        pass

    async def close(self) -> None:
        self.queue.put_nowait(None)
