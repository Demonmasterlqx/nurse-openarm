"""Play speech tool calls in order. A user interruption discards the pending utterances."""

import asyncio
from collections.abc import AsyncGenerator, Callable
from contextlib import aclosing
from dataclasses import dataclass
from uuid import uuid4

from .event_bus import EventBus
from .events import AssistantSpeechEnded, AssistantSpeechStarted, TranscriptDelta
from .ports import AudioIO, SpeechUnavailable


@dataclass(eq=False, frozen=True)
class Utterance:
    text: str


class SpeechPlayback:
    def __init__(
        self,
        synthesize: Callable[[str, str, float, str], AsyncGenerator[bytes, None]],
        audio: AudioIO,
        bus: EventBus,
    ) -> None:
        self.synthesize, self.audio, self.bus = synthesize, audio, bus
        self.lock = asyncio.Lock()
        self.generation = 0
        self.active: asyncio.Task[None] | None = None
        self.current: Utterance | None = None
        self.last: Utterance | None = None

    def interrupt(self) -> bool:
        self.generation += 1
        if self.active is None or self.active.done() or self.active.cancelling():
            return False
        self.current = None
        self.audio.clear()
        self.active.cancel()
        return True

    async def speak(self, text: str, language: str, volume: float, voice: str) -> dict:
        generation = self.generation
        async with self.lock:
            if generation != self.generation:
                return {"status": "interrupted"}
            self.active = asyncio.create_task(self._play(text, language, volume, voice))
            try:
                await self.active
            except asyncio.CancelledError:
                if asyncio.current_task().cancelling():
                    raise
                return {"status": "interrupted"}
            except SpeechUnavailable as exc:
                return {"status": "failed", "message": str(exc)}
            finally:
                self.active = None
            return {"status": "spoken"}

    async def _play(self, text, language, volume, voice):
        started = finished = False
        try:
            async with aclosing(self.synthesize(text, language, volume, voice)) as stream:
                async for pcm in stream:
                    await self.audio.play(pcm)
                    if not started:
                        self.current = self.last = Utterance(text)
                        started = True
                        self.bus.publish(AssistantSpeechStarted())
                        self.bus.publish(TranscriptDelta("assistant", uuid4().hex, text, True))
            if not started:
                raise SpeechUnavailable("语音合成没有返回音频")
            while self.audio.playing:
                await asyncio.sleep(0.02)
            finished = True
        finally:
            if started:
                self.current = None
                if not finished:
                    self.audio.clear()
                self.bus.publish(AssistantSpeechEnded(interrupted=not finished))
