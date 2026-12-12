"""Text simulation. /name key=value requests are visible in operator events."""

import asyncio
from collections.abc import AsyncIterator
from uuid import uuid4

from .. import dialogue_log
from ..ports import BackendEvent, ResponseDone, SessionConfig, ToolCall, Transcript


class ScriptedBackend:
    def __init__(self) -> None:
        self.queue = asyncio.Queue()
        self.calls = {}

    def reply(self, text):
        item_id = uuid4().hex
        dialogue_log.link(item_id)
        self.queue.put_nowait(Transcript("assistant", item_id, text, True))
        self.queue.put_nowait(ResponseDone())

    async def connect(self, session: SessionConfig) -> None:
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
            dialogue_log.link(call_id)
            self.calls[call_id] = name
            self.queue.put_nowait(ToolCall(call_id, name, args))
        else:
            self.reply("我在听。")

    async def events(self) -> AsyncIterator[BackendEvent]:
        while (event := await self.queue.get()) is not None:
            yield event

    async def send_tool_result(self, call_id: str, result: dict) -> None:
        name = self.calls.pop(call_id)
        status = result.get("status", result.get("state"))
        if result.get("reason") == "busy":
            self.reply("我还在做上一个动作。")
        elif status == "accepted":
            self.reply({"wave": "我向你挥挥手。", "salute": "我向你敬个礼。"}.get(name, "我开始做这个动作了。"))
        else:
            self.reply({
                "running": "我还在做这个动作。", "executing": "我还在做这个动作。",
                "starting": "我正在准备。", "stopping": "我正在停下来。",
                "idle": "我现在没有在做动作。", "none": "我还没做过动作。",
                "succeeded": "我已经做完了。", "canceled": "我已经停下来了。",
                "cancel_rejected": "我没能停下来，请保持距离。",
                "unconfirmed": "我还无法确认结果。", "captured": "我拍到这张图了。",
                "submitted": "我这就换个表情。", "remembered": "我记住了。",
                "forgotten": "我已经忘记了。", "delivered": "我已发出呼叫，正在等护理人员确认。",
            }.get(status, "我现在没能做到。"))

    async def attach_image(self, jpeg: bytes, note: str) -> None:
        pass

    async def inject(self, text: str, respond: bool) -> None:
        dialogue_log.injection(text, respond)
        if respond:
            if text.startswith("护理人员已收到呼叫"):
                self.reply("护理人员已确认收到呼叫。")
            elif text.startswith("我") or text.startswith("为了安全"):
                self.reply(text)
            else:
                self.reply("您好，我在这里。")

    async def interrupt(self) -> None:
        pass

    async def close(self) -> None:
        self.queue.put_nowait(None)
