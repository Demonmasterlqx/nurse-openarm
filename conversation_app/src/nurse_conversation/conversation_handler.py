"""Connect audio, backend and tools for the lifetime of one conversation."""

import asyncio
from uuid import uuid4

from . import events, ports
from .event_bus import EventBus
from .ports import AudioIO, ConversationBackend, SessionConfig
from .tools.core import ToolContext
from .tools.registry import ToolRegistry


class ConversationHandler:
    def __init__(
        self,
        backend: ConversationBackend,
        audio: AudioIO | None,
        registry: ToolRegistry,
        ctx: ToolContext,
        bus: EventBus,
        session: SessionConfig,
    ) -> None:
        self.backend, self.audio = backend, audio
        self.registry, self.ctx, self.bus = registry, ctx, bus
        self.session = session
        self.speaking = False
        self.interrupted = False
        self.connected = asyncio.Event()
        self.drain = None
        self.pending = set()
        self.disconnect_detail = ""

    def _schedule(self, job):
        task = self.group.create_task(job)
        self.pending.add(task)
        task.add_done_callback(self.pending.discard)
        return task

    async def run(self) -> None:
        queue = self.bus.subscribe()
        try:
            await self.backend.connect(self.session)
            if self.audio is not None:
                self.audio.start()
            async with asyncio.TaskGroup() as self.group:
                self.connected.set()
                self.bus.publish(events.BackendStatus(True, ""))
                if self.session.greeting:
                    await self.backend.inject(self.session.greeting, True)
                workers = [
                    self._schedule(self._downlink()),
                    self._schedule(self._local_speech(queue)),
                ]
                if self.audio is not None:
                    workers.append(self._schedule(self._uplink()))
                try:
                    await asyncio.wait(workers, return_when=asyncio.FIRST_COMPLETED)
                finally:
                    self.connected.clear()
                    for task in self.pending:
                        task.cancel()
        except (ConnectionError, TimeoutError) as exc:
            self.disconnect_detail = str(exc)
            raise
        finally:
            self.connected.clear()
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
                await self._interrupt()
            elif isinstance(event, events.UserSpeechEnded):
                await self.backend.user_speech(False)

    async def _interrupt(self):
        if self.speaking:
            self.speaking = False
            self.interrupted = self.drain is None
            self.audio.clear()
            self.bus.publish(events.AssistantSpeechEnded(True))
            await self.backend.interrupt()

    async def _finish_audio(self):
        while self.audio.playing:
            await asyncio.sleep(0.02)
        if self.speaking:
            self.speaking = False
            self.bus.publish(events.AssistantSpeechEnded(False))

    async def _tool(self, call):
        self.bus.publish(events.ToolCallRequested(call.call_id, call.name, call.arguments))
        result = await self.registry.call(self.ctx, call.name, call.arguments)
        self.bus.publish(events.ToolCallFinished(call.call_id, call.name, result))
        await self.backend.send_tool_result(call.call_id, result)

    async def _downlink(self):
        async for event in self.backend.events():
            if (
                isinstance(event, ports.AudioOut)
                and self.audio is not None
                and not self.interrupted
            ):
                if self.drain is not None:
                    self.drain.cancel()
                    self.drain = None
                if not self.speaking:
                    self.speaking = True
                    self.bus.publish(events.AssistantSpeechStarted())
                await self.audio.play(event.pcm)
            elif isinstance(event, ports.Transcript):
                self.bus.publish(
                    events.TranscriptDelta(event.role, event.item_id, event.text, event.final, event.replace)
                )
                if event.role == "user" and event.final:
                    self._confirm_handover(event.text, event.item_id)
            elif isinstance(event, ports.ToolCall):
                self._schedule(self._tool(event))
            elif isinstance(event, ports.SpeechStarted):
                self.ctx.tasks.confirmation_utterance = event.item_id
                await self._interrupt()
            elif isinstance(event, ports.ResponseDone):
                self.interrupted = False
                if self.speaking and self.drain is None:
                    self.drain = self._schedule(self._finish_audio())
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
