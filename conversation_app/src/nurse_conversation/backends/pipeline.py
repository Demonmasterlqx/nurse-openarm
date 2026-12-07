"""Streaming microphone recognition feeding the shared chat session."""

from ..interruption import WakeGate
from ..pcm import samples_16khz
from ..ports import InputDiscarded, SessionConfig, Transcript
from ..speech import SpeechPlayback
from .chat import ChatSession, ChatTurns
from .tencent_asr import TencentAsrStream


class PipelineBackend(ChatTurns):
    def __init__(self, asr: TencentAsrStream, chat: ChatSession) -> None:
        super().__init__(chat)
        self.asr = asr
        self.gate: WakeGate | None = None

    def bind_playback(self, speech: SpeechPlayback, wake_words: list[str], mode: str):
        self.gate = WakeGate(speech, wake_words, mode, self.chat.classify_interruption, self._on_asr)

    def _on_asr(self, event):
        if isinstance(event, InputDiscarded):
            return
        self.queue.put_nowait(event)
        if isinstance(event, Transcript) and event.final:
            self._submit_text(event.text)

    async def connect(self, session: SessionConfig) -> None:
        await self.asr.open(self.gate.observe if self.gate else self._on_asr)
        await super().connect(session)

    async def user_speech(self, active: bool) -> None:
        await self.asr.user_speech(active)

    async def send_audio(self, pcm: bytes) -> None:
        await self.asr.send(samples_16khz(pcm).round().astype("<i2").tobytes())

    async def clear_input(self) -> None:
        if self.gate:
            await self.gate.clear()
        await self.asr.end_segment()

    async def close(self) -> None:
        if self.gate:
            await self.gate.clear()
        await self.asr.close()
        await super().close()
