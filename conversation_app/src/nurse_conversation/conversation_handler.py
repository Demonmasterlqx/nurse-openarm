"""Route backend events and tool calls for one conversation."""

import asyncio
from dataclasses import replace
from uuid import uuid4

from . import events, ports
from .event_bus import EventBus
from .ports import ConversationBackend, SessionConfig
from .tools.core import ToolContext
from .tools.registry import ToolRegistry


class ConversationHandler:
    def __init__(
        self,
        backend: ConversationBackend,
        registry: ToolRegistry,
        ctx: ToolContext,
        bus: EventBus,
        session: SessionConfig,
    ) -> None:
        self.backend = backend
        self.registry, self.ctx, self.bus = registry, ctx, bus
        self.session = session
        self.connected = asyncio.Event()
        self.pending = set()
        self.disconnect_detail = ""

    def _schedule(self, job):
        task = self.group.create_task(job)
        self.pending.add(task)
        task.add_done_callback(self.pending.discard)

    async def run(self) -> None:
        try:
            await self.backend.connect(self.session)
            async with asyncio.TaskGroup() as self.group:
                self.connected.set()
                self.bus.publish(events.BackendStatus(True, ""))
                if self.session.greeting:
                    await self.backend.inject(self.session.greeting, True)
                try:
                    await self._downlink()
                finally:
                    self.connected.clear()
                    for task in self.pending:
                        task.cancel()
        except (ConnectionError, TimeoutError) as exc:
            self.disconnect_detail = str(exc)
            raise
        finally:
            self.connected.clear()
            self.bus.publish(events.BackendStatus(False, self.disconnect_detail))

    async def _tool(self, call):
        ctx = self.ctx
        if call.current is not None and not call.current():
            return
        if call.current is not None and call.name == "camera":

            async def attach_image(jpeg, note):
                if not call.current():
                    raise ports.CameraUnavailable("Camera request was interrupted")
                await self.backend.attach_image(jpeg, note)

            ctx = replace(ctx, attach_image=attach_image)
        self.bus.publish(events.ToolCallRequested(call.call_id, call.name, call.arguments))
        result = await self.registry.call(ctx, call.name, call.arguments)
        self.bus.publish(events.ToolCallFinished(call.call_id, call.name, result))
        await self.backend.send_tool_result(call.call_id, result)

    async def _downlink(self):
        async for event in self.backend.events():
            if isinstance(event, ports.Transcript):
                self.bus.publish(
                    events.TranscriptDelta(event.role, event.item_id, event.text, event.final, event.replace)
                )
                if event.role == "user" and event.final:
                    self._confirm_handover(event.text, event.item_id)
            elif isinstance(event, events.Event):
                self.bus.publish(event)
            elif isinstance(event, ports.ToolCall):
                self._schedule(self._tool(event))
            elif isinstance(event, ports.SpeechStarted):
                self.ctx.tasks.confirmation_utterance = event.item_id
            elif isinstance(event, ports.BackendError):
                if event.fatal:
                    self.disconnect_detail = event.message
                    raise ConnectionError(event.message)
                self.bus.publish(events.ResponseError(event.message))

    async def _handover(self, side):
        result = await self.ctx.tasks.start_motion("handover", side)
        await self.backend.inject(f"递物请求结果：{result}", True)

    def _confirm_handover(self, text, utterance=None):
        side = self.ctx.tasks.confirm_handover(text, utterance)
        if side:
            self._schedule(self._handover(side))
        return side

    async def send_text(self, text: str) -> None:
        await self.connected.wait()
        self.bus.publish(events.TranscriptDelta("user", uuid4().hex, text, True))
        if not self._confirm_handover(text):
            await self.backend.send_text(text)
