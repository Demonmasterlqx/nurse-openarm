"""Route backend events and tool calls for one conversation."""

import asyncio
from dataclasses import replace
from uuid import uuid4

from . import dialogue_log, events, ports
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
        audio: ports.AudioIO | None = None,
    ) -> None:
        self.backend = backend
        self.registry, self.ctx, self.bus = registry, ctx, bus
        self.session, self.audio = session, audio
        self.connected = asyncio.Event()
        self.pending = set()
        self.disconnect_detail = ""

    def _schedule(self, job):
        task = self.group.create_task(job)
        self.pending.add(task)
        task.add_done_callback(self.pending.discard)

    async def run(self) -> None:
        queue = self.bus.subscribe() if self.audio else None
        try:
            await self.backend.connect(self.session)
            async with asyncio.TaskGroup() as self.group:
                if self.audio:
                    self.audio.start()
                    self._schedule(self._local_speech(queue))
                    self._schedule(self._uplink())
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
            if queue is not None:
                self.bus.unsubscribe(queue)
            self.bus.publish(events.BackendStatus(False, self.disconnect_detail))

    async def _uplink(self):
        try:
            async for pcm in self.audio.frames():
                async with asyncio.timeout(ports.INPUT_BUFFER_SECONDS):
                    if pcm is None:
                        await self.backend.clear_input()
                    else:
                        await self.backend.send_audio(pcm)
            raise ConnectionError("麦克风已断开")
        except TimeoutError as exc:
            self.disconnect_detail = "麦克风上行超时，语段已丢弃"
            raise ConnectionError(self.disconnect_detail) from exc
        except ConnectionError as exc:
            self.disconnect_detail = str(exc)
            raise

    async def _local_speech(self, queue):
        while True:
            event = await queue.get()
            if isinstance(event, events.UserSpeechStarted):
                await self.backend.user_speech(True)
            elif isinstance(event, events.UserSpeechEnded):
                await self.backend.user_speech(False)

    async def _tool(self, call):
        ctx = self.ctx
        if call.current is not None and not call.current():
            dialogue_log.skipped(call)
            await self.backend.send_tool_result(call.call_id, {"status": "interrupted"})
            return
        if call.current is not None and call.name == "camera":

            async def attach_image(jpeg, note):
                if not call.current():
                    raise ports.CameraUnavailable("Camera request was interrupted")
                observation = await self.backend.attach_image(jpeg, note)
                if not call.current():
                    raise ports.CameraUnavailable("Camera request was interrupted")
                return observation

            ctx = replace(ctx, attach_image=attach_image)
        with dialogue_log.execution(call):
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
            elif isinstance(event, events.Event):
                self.bus.publish(event)
            elif isinstance(event, ports.ToolCall):
                self._schedule(self._tool(event))
            elif isinstance(event, ports.BackendError):
                if event.fatal:
                    self.disconnect_detail = event.message
                    raise ConnectionError(event.message)
                self.bus.publish(events.ResponseError(event.message))

    async def send_text(self, text: str) -> None:
        await self.connected.wait()
        self.bus.publish(events.TranscriptDelta("user", uuid4().hex, text, True))
        await self.backend.send_text(text)
