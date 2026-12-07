"""Streaming microphone recognition feeding the shared chat session."""

from ..pcm import samples_16khz
from ..ports import SessionConfig, Transcript
from .chat import ChatSession, ChatTurns
from .tencent_asr import TencentAsrStream


class PipelineBackend(ChatTurns):
    def __init__(self, asr: TencentAsrStream, chat: ChatSession) -> None:
        super().__init__(chat)
        self.asr = asr

    def _on_asr(self, event):
        self.queue.put_nowait(event)
        if isinstance(event, Transcript) and event.final:
            self._submit_text(event.text)

    async def connect(self, session: SessionConfig) -> None:
        await self.asr.open(self._on_asr)
        await super().connect(session)

    async def user_speech(self, active: bool) -> None:
        await self.asr.user_speech(active)

    async def send_audio(self, pcm: bytes) -> None:
        await self.asr.send(samples_16khz(pcm).round().astype("<i2").tobytes())

    async def clear_input(self) -> None:
        await self.asr.end_segment()

    async def close(self) -> None:
        await self.asr.close()
        await super().close()
