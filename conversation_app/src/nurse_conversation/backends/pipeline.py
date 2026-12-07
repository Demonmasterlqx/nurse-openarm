"""Streaming speech recognition, chat completions and sentence-by-sentence TTS."""

import asyncio
from contextlib import aclosing

from websockets.exceptions import WebSocketException

from ..pcm import samples_16khz
from ..ports import (
    AudioOut,
    BackendError,
    ResponseDone,
    SessionConfig,
    Transcript,
)
from .chat import ChatSession, ChatTurns
from .tencent_asr import TencentAsrStream
from .tencent_tts import TencentTts


def _segment_end(text: str, first: bool) -> int:
    """Return the length ready for TTS, or zero while waiting for more text."""
    for i, char in enumerate(text[:60]):
        if char in "。！？!?；;\n":
            return i + 1
        if first and char in "，," and len(text[:i].strip()) >= 4:
            return i + 1
    return 60 if len(text) >= 60 else 0


class PipelineBackend(ChatTurns):
    def __init__(self, asr: TencentAsrStream, chat: ChatSession, tts: TencentTts) -> None:
        super().__init__(chat)
        self.asr, self.tts = asr, tts

    def _on_asr(self, event):
        self.queue.put_nowait(event)
        if isinstance(event, Transcript) and event.final:
            self._submit_text(event.text)

    async def connect(self, session: SessionConfig) -> None:
        self.audio = session.audio
        await self.asr.open(self._on_asr)
        await super().connect(session)

    async def user_speech(self, active: bool) -> None:
        await self.asr.user_speech(active)

    async def send_audio(self, pcm: bytes) -> None:
        await self.asr.send(samples_16khz(pcm).round().astype("<i2").tobytes())

    async def clear_input(self) -> None:
        await self.asr.end_segment()

    async def _reply(self):
        if not self.audio:
            await super()._reply()
            return
        sentences: asyncio.Queue[str | None] = asyncio.Queue()

        async def synthesize():
            while (sentence := await sentences.get()) is not None:
                async with aclosing(self.tts.speak(sentence)) as speech:
                    async for pcm in speech:
                        self.queue.put_nowait(AudioOut(pcm))

        try:
            async with asyncio.TaskGroup() as group, aclosing(self.chat.complete()) as reply:
                group.create_task(synthesize())
                first = True
                text = ""
                async for event in reply:
                    if isinstance(event, ResponseDone):
                        break
                    self.queue.put_nowait(event)
                    if isinstance(event, Transcript) and not event.final:
                        text += event.text
                        while end := _segment_end(text, first):
                            sentence, text = text[:end], text[end:]
                            if sentence.strip():
                                sentences.put_nowait(sentence)
                                first = False
                    elif isinstance(event, BackendError):
                        text = ""
                if text.strip():
                    sentences.put_nowait(text)
                sentences.put_nowait(None)
        except* (WebSocketException, OSError, ValueError) as errors:
            self.queue.put_nowait(BackendError(str(errors.exceptions[0]) or "TTS request failed"))
        self.queue.put_nowait(ResponseDone())

    async def close(self) -> None:
        await self.asr.close()
        await super().close()
