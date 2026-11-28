"""Full-duplex PortAudio stream with hardware AEC and local Silero VAD."""

import asyncio
from collections.abc import AsyncIterator
from threading import Lock
from time import monotonic

import sounddevice as sd

from ..event_bus import EventBus
from ..events import UserSpeechEnded, UserSpeechStarted
from ..ports import FRAME_SAMPLES, INPUT_BUFFER_SECONDS, SAMPLE_RATE
from .vad import SileroVad


MAX_INPUT_FRAMES = int(INPUT_BUFFER_SECONDS * SAMPLE_RATE / FRAME_SAMPLES)
END = object()


class AudioStream:
    def __init__(
        self, input_device: str, output_device: str, bus: EventBus, local_vad: bool
    ) -> None:
        self.loop = asyncio.get_running_loop()
        self.input = asyncio.Queue(MAX_INPUT_FRAMES)
        self.discarding = False
        self.bus = bus
        self.vad = SileroVad() if local_vad else None
        self.playback = bytearray()
        self.lock = Lock()
        devices = tuple(
            int(d) if d.isdecimal() else d or None for d in (input_device, output_device)
        )
        self.stream = sd.RawStream(
            device=devices,
            samplerate=SAMPLE_RATE,
            channels=1,
            dtype="int16",
            blocksize=FRAME_SAMPLES,
            callback=self._callback,
            finished_callback=self._finished,
        )

    def start(self):
        self.stream.start()

    def _empty_input(self):
        while not self.input.empty():
            self.input.get_nowait()

    def _finish_input(self):
        self._empty_input()
        self.input.put_nowait(END)

    def _finished(self):
        self.loop.call_soon_threadsafe(self._finish_input)

    def _capture(self, pcm, captured_at):
        change = self.vad.update(pcm) if self.vad is not None else None
        if change == "start":
            self.bus.publish(UserSpeechStarted())
        elif change == "end":
            self.bus.publish(UserSpeechEnded())
        if self.discarding:
            if change == "end":
                self.discarding = False
            return
        if self.input.full():
            self._empty_input()
            self.input.put_nowait(None)
            self.discarding = change != "end"
            return
        self.input.put_nowait((captured_at, pcm))

    def _callback(self, indata, outdata, frames, timing, status):
        self.loop.call_soon_threadsafe(self._capture, bytes(indata), monotonic())
        with self.lock:
            chunk = self.playback[: len(outdata)]
            del self.playback[: len(chunk)]
        outdata[:] = chunk.ljust(len(outdata), b"\0")

    async def frames(self) -> AsyncIterator[bytes | None]:
        while (entry := await self.input.get()) is not END:
            if entry is not None:
                captured_at, pcm = entry
                if monotonic() - captured_at <= INPUT_BUFFER_SECONDS:
                    yield pcm
                    continue
                self._empty_input()
                self.discarding = True
            yield None
            if self.vad is None:
                raise ConnectionError("麦克风上行积压，未启用本地语音边界检测，请重新连接")

    async def play(self, pcm: bytes) -> None:
        with self.lock:
            self.playback.extend(pcm)

    def clear(self) -> None:
        with self.lock:
            self.playback.clear()

    @property
    def playing(self) -> bool:
        with self.lock:
            return bool(self.playback)

    async def close(self) -> None:
        try:
            self.stream.abort()
        finally:
            self.stream.close()
