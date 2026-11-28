"""Microphone and speaker.  Coupling: sound card (sounddevice / PortAudio).  Stage 3.

Implements ports.AudioIO.

- One full-duplex sounddevice stream at 24 kHz mono int16, blocksize 480.
  The callback runs on the PortAudio thread: it only copies the input block
  into an asyncio queue (via loop.call_soon_threadsafe) and fills the output
  block from a playback byte buffer (silence when empty).
- AEC: V1 relies on a speakerphone with hardware echo cancellation, so frames()
  yields input as is. Software AEC (WebRTC APM, far-end = the output block)
  plugs in here later without changing the port.
- Local VAD: when enabled, each input frame goes through vad.SileroVad and
  this class publishes UserSpeechStarted / UserSpeechEnded on the bus.
- clear() empties the playback buffer; `playing` is True while it is non-empty.
"""

import asyncio
from collections.abc import AsyncIterator
from threading import Lock

import sounddevice as sd

from ..event_bus import EventBus
from ..events import UserSpeechEnded, UserSpeechStarted
from ..ports import FRAME_SAMPLES, SAMPLE_RATE
from .vad import SileroVad


class AudioStream:
    def __init__(
        self, input_device: str, output_device: str, bus: EventBus, local_vad: bool
    ) -> None:
        self.loop = asyncio.get_running_loop()
        self.input = asyncio.Queue()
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
        try:
            self.stream.start()
        except sd.PortAudioError:
            self.stream.close()
            raise

    def _finished(self):
        self.loop.call_soon_threadsafe(self.input.put_nowait, None)

    def _callback(self, indata, outdata, frames, timing, status):
        self.loop.call_soon_threadsafe(self.input.put_nowait, bytes(indata))
        with self.lock:
            chunk = self.playback[: len(outdata)]
            del self.playback[: len(chunk)]
        outdata[:] = chunk.ljust(len(outdata), b"\0")

    async def frames(self) -> AsyncIterator[bytes]:
        while (pcm := await self.input.get()) is not None:
            if self.vad is not None:
                change = self.vad.update(pcm)
                if change == "start":
                    self.bus.publish(UserSpeechStarted())
                elif change == "end":
                    self.bus.publish(UserSpeechEnded())
            yield pcm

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
