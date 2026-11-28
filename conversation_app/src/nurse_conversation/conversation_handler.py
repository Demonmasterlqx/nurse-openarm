"""Connects audio, backend, tools and the event bus for one session."""

import asyncio
from uuid import uuid4

from . import events, ports
from .event_bus import EventBus
from .ports import AudioIO, ConversationBackend, SessionConfig
from .tools.core import ToolContext
from .tools.registry import ToolRegistry


class ConversationHandler:
    """Session core. Runs until the backend or the audio device closes.

    run() starts these concurrent loops:

    1. uplink    audio.frames() -> backend.send_audio()      (skipped when audio is None)
    2. downlink  backend.events():
                   AudioOut     -> audio.play(); publish AssistantSpeechStarted on the
                                   first chunk of a response
                   Transcript   -> publish TranscriptDelta
                   ToolCall     -> dispatch in its own asyncio task (see below)
                   SpeechStarted-> barge-in (see below)
                   ResponseDone -> publish AssistantSpeechEnded(interrupted=False)
                                   once audio.playing turns False
                   BackendError -> publish BackendStatus(connected=False) and raise
    3. barge-in  on local UserSpeechStarted (from the bus) or SpeechStarted while the
                 assistant is speaking: audio.clear(); backend.interrupt();
                 publish AssistantSpeechEnded(interrupted=True).
                 Barge-in never cancels a motion.

    Tool dispatch: publish ToolCallRequested; result = await registry.call(ctx, ...);
    publish ToolCallFinished; backend.send_tool_result(). Tool calls run as
    separate tasks so a slow tool (cancel_motion waits for the arms to stop)
    does not block the downlink.
    """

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
        self.disconnect_detail = ""

    async def run(self) -> None:
        """connect(), publish BackendStatus(connected=True), speak the greeting
        via backend.inject(greeting, respond=True) when non-empty, then run the
        loops above until one of them ends."""
        queue = self.bus.subscribe()
        try:
            await self.backend.connect(self.session)
            self.connected.set()
            self.bus.publish(events.BackendStatus(True, ""))
            if self.session.greeting:
                await self.backend.inject(self.session.greeting, True)
            async with asyncio.TaskGroup() as group:
                workers = [
                    group.create_task(self._downlink()),
                    group.create_task(self._local_speech(queue)),
                ]
                if self.audio is not None:
                    workers.append(group.create_task(self._uplink()))
                await asyncio.wait(workers, return_when=asyncio.FIRST_COMPLETED)
                for task in workers:
                    task.cancel()
        finally:
            self.connected.clear()
            self.bus.unsubscribe(queue)
            self.bus.publish(events.BackendStatus(False, self.disconnect_detail))

    async def _uplink(self):
        async for pcm in self.audio.frames():
            await self.backend.send_audio(pcm)

    async def _local_speech(self, queue):
        while True:
            if isinstance(await queue.get(), events.UserSpeechStarted):
                await self._interrupt()

    async def _interrupt(self):
        if self.speaking:
            self.speaking = False
            self.interrupted = self.drain is None
            self.audio.clear()
            await self.backend.interrupt()
            self.bus.publish(events.AssistantSpeechEnded(True))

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
        async with asyncio.TaskGroup() as group:
            pending = set()
            try:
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
                            events.TranscriptDelta(
                                event.role, event.item_id, event.text, event.final
                            )
                        )
                    elif isinstance(event, ports.ToolCall):
                        task = group.create_task(self._tool(event))
                        pending.add(task)
                        task.add_done_callback(pending.discard)
                    elif isinstance(event, ports.SpeechStarted):
                        await self._interrupt()
                    elif isinstance(event, ports.ResponseDone):
                        self.interrupted = False
                        if self.speaking and self.drain is None:
                            self.drain = group.create_task(self._finish_audio())
                    elif isinstance(event, ports.BackendError):
                        self.disconnect_detail = event.message
                        raise RuntimeError(event.message)
            finally:
                for task in pending:
                    task.cancel()
                if self.drain is not None:
                    self.drain.cancel()

    async def send_text(self, text: str) -> None:
        """Typed user turn from --text mode or the Web UI. Publishes a final
        user TranscriptDelta, then backend.send_text()."""
        await self.connected.wait()
        self.bus.publish(events.TranscriptDelta("user", uuid4().hex, text, True))
        await self.backend.send_text(text)
