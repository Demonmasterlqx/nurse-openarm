"""Streaming ASR + chat LLM + TTS as three services.  Coupling: network.

    microphone --pcm--> FunAsrStream --final text--> ChatSession --sentences--> SpeechSynth --pcm--> AudioOut
                            |                                                       |
                       2pass-online partial -> SpeechStarted (barge-in)       resampled to 24 kHz

ASR: FunASR runtime WebSocket server (funasr_wss_server / funasr-runtime-sdk),
2pass mode. It does its own endpointing, so this backend needs no VAD.
LLM: the same OpenAI-compatible chat completions as ChatBackend (ChatSession).
TTS: OpenAI-compatible POST {tts_url}/audio/speech returning raw PCM16 mono
(response_format="pcm") at TTS_SAMPLE_RATE (CosyVoice and most local TTS
servers ship this endpoint; OpenAI itself answers 24 kHz).

Implements ports.ConversationBackend.

- send_audio: resample 24 kHz -> 16 kHz (numpy, as audio/vad.py does) and
  forward to ASR. clear_input: send {"is_speaking": false} to end the ASR
  segment and drop its pending text.
- First "2pass-online" text of a segment -> SpeechStarted and a partial user
  Transcript. Both share the item_id of every user transcript in that segment.
  Non-empty "2pass-offline" text -> final user Transcript, ChatSession.add_user,
  reply wanted.
- Reply: stream the completion; emit assistant Transcript deltas as text
  arrives; cut the text into sentences at 。！？!?；; or newline (or 60
  characters without punctuation) and send each sentence to TTS in order.
  TTS requests for the next sentence may start while the previous one is
  still streaming, but AudioOut is emitted strictly in sentence order.
  ResponseDone after the last PCM chunk of the reply.
- Tool calls, rounds, attach_image, inject: exactly as ChatBackend.
- session.audio is False (--text): skip TTS; text replies only.
- interrupt(): cancel the completion stream and every pending TTS request of
  the current reply; no partial assistant text enters history.
- Session voice -> TTS "voice"; empty voice uses TTS_VOICE from config.
- Service errors: BackendError(fatal=False) + ResponseDone; ASR socket
  closing ends events() with BackendError(fatal=True).
"""

import asyncio
from collections.abc import AsyncIterator
from contextlib import aclosing
import json
import re
from uuid import uuid4

import httpx
import numpy as np
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed

from ..pcm import samples_16khz
from ..ports import (
    AudioOut,
    BackendError,
    ResponseDone,
    SAMPLE_RATE,
    SessionConfig,
    SpeechStarted,
    Transcript,
)
from .chat import ChatSession, ChatTurns


class FunAsrStream:
    """One FunASR 2pass WebSocket for the session."""

    def __init__(self, url: str) -> None:
        self.url = url
        self.socket = None
        self.wav_name = "openarm"
        self.discard_segment = False

    async def open(self) -> None:
        self.socket = await connect(self.url)
        await self.socket.send(
            json.dumps(
                {
                    "mode": "2pass",
                    "chunk_size": [5, 10, 5],
                    "chunk_interval": 10,
                    "wav_name": self.wav_name,
                    "is_speaking": True,
                    "wav_format": "pcm",
                    "audio_fs": 16000,
                    "itn": True,
                }
            )
        )

    async def send(self, pcm16k: bytes) -> None:
        await self.socket.send(pcm16k)

    async def end_segment(self) -> None:
        self.discard_segment = True
        await self.socket.send(json.dumps({"is_speaking": False}))
        self.wav_name = uuid4().hex
        await self.socket.send(json.dumps({"is_speaking": True, "wav_name": self.wav_name}))

    async def results(self) -> AsyncIterator[tuple[str, str] | BackendError]:
        """Read 2pass results and report malformed messages without closing the socket."""
        async for message in self.socket:
            try:
                data = json.loads(message)
                if not isinstance(data, dict) or not isinstance(mode := data.get("mode"), str):
                    raise ValueError("expected mode string")
                if not isinstance(text := data.get("text"), str):
                    raise ValueError("expected text string")
                name = data.get("wav_name")
                if name is not None and not isinstance(name, str):
                    raise ValueError("expected wav_name string")
            except ValueError as exc:
                yield BackendError(f"malformed chunk: {exc}")
                continue
            if name is not None and name != self.wav_name:
                continue
            if self.discard_segment and name is None:
                if mode == "2pass-offline":
                    self.discard_segment = False
                continue
            self.discard_segment = False
            yield mode, text

    async def close(self) -> None:
        if self.socket is not None:
            await self.socket.close()


class SpeechSynth:
    """Stream raw mono PCM from /audio/speech, resampling to 24 kHz."""

    def __init__(self, url: str, api_key: str, model: str, sample_rate: int) -> None:
        self.url = url.rstrip("/") + "/audio/speech"
        self.model, self.rate = model, sample_rate
        self.client = httpx.AsyncClient(
            headers={"Authorization": f"Bearer {api_key}"} if api_key else {}
        )

    async def speak(self, text: str, voice: str) -> AsyncIterator[bytes]:
        body = dict(model=self.model, input=text, voice=voice, response_format="pcm")
        async with self.client.stream("POST", self.url, json=body) as response:
            response.raise_for_status()
            tail = b""
            read = emitted = 0
            buffer = np.empty(0, dtype="<i2")
            start = 0
            async for chunk in response.aiter_bytes():
                chunk = tail + chunk
                size = len(chunk) // 2 * 2
                tail = chunk[size:]
                if not size:
                    continue
                if self.rate == SAMPLE_RATE:
                    yield chunk[:size]
                    continue
                samples = np.frombuffer(chunk[:size], dtype="<i2")
                read += len(samples)
                buffer = np.concatenate((buffer, samples))
                # Keep the fractional interpolation position across HTTP chunks.
                count = min(
                    (read - 1) * SAMPLE_RATE // self.rate + 1, round(read * SAMPLE_RATE / self.rate)
                )
                if count > emitted:
                    positions = np.arange(emitted, count) * self.rate / SAMPLE_RATE - start
                    yield (
                        np.interp(positions, np.arange(len(buffer)), buffer)
                        .round()
                        .astype("<i2")
                        .tobytes()
                    )
                    emitted = count
                    keep = min(read - 1, emitted * self.rate // SAMPLE_RATE)
                    buffer = buffer[keep - start :]
                    start = keep
            if tail:
                raise ValueError("TTS returned incomplete PCM16")
            if len(buffer):
                remaining = round(read * SAMPLE_RATE / self.rate) - emitted
                if remaining:
                    yield np.full(remaining, buffer[-1], dtype="<i2").tobytes()

    async def close(self) -> None:
        await self.client.aclose()


SENTENCE = re.compile(r".{0,59}?[。！？!?；;\n]|.{60}", re.DOTALL)


class PipelineBackend(ChatTurns):
    def __init__(self, asr: FunAsrStream, chat: ChatSession, tts: SpeechSynth, voice: str) -> None:
        super().__init__(chat)
        self.asr, self.tts, self.voice = asr, tts, voice
        self.listener = None
        self.utterance = None

    async def connect(self, session: SessionConfig) -> None:
        self.audio = session.audio
        self.voice = session.voice or self.voice
        await self.asr.open()
        self.listener = asyncio.create_task(self._listen())
        await super().connect(session)

    async def _listen(self):
        try:
            async for result in self.asr.results():
                if isinstance(result, BackendError):
                    self.queue.put_nowait(result)
                    self.queue.put_nowait(ResponseDone())
                    continue
                mode, text = result
                if mode == "2pass-online" and text.strip():
                    if self.utterance is None:
                        self.utterance = uuid4().hex
                        self.queue.put_nowait(SpeechStarted(self.utterance))
                    self.queue.put_nowait(Transcript("user", self.utterance, text, False))
                elif mode == "2pass-offline":
                    if text := text.strip():
                        self.queue.put_nowait(
                            Transcript("user", self.utterance or uuid4().hex, text, True)
                        )
                        await self.send_text(text)
                    self.utterance = None
        except (ConnectionClosed, OSError) as exc:
            detail = str(exc)
        else:
            detail = "FunASR socket closed"
        self.queue.put_nowait(BackendError(detail, fatal=True))
        self.queue.put_nowait(None)

    async def send_audio(self, pcm: bytes) -> None:
        await self.asr.send(samples_16khz(pcm).round().astype("<i2").tobytes())

    async def clear_input(self) -> None:
        self.utterance = None
        await self.asr.end_segment()

    async def _reply(self):
        if not self.audio:
            await super()._reply()
            return
        sentences = asyncio.Queue()

        async def synthesize(sentence, chunks):
            async with aclosing(self.tts.speak(sentence, self.voice)) as speech:
                async for pcm in speech:
                    await chunks.put(pcm)
            await chunks.put(None)

        def submit(sentence):
            if sentence.strip():
                chunks = asyncio.Queue(maxsize=4)
                sentences.put_nowait(chunks)
                group.create_task(synthesize(sentence, chunks))

        async def play_in_order():
            while (chunks := await sentences.get()) is not None:
                while (pcm := await chunks.get()) is not None:
                    self.queue.put_nowait(AudioOut(pcm))

        try:
            async with asyncio.TaskGroup() as group, aclosing(self.chat.complete()) as reply:
                group.create_task(play_in_order())
                text = ""
                async for event in reply:
                    if isinstance(event, ResponseDone):
                        break
                    self.queue.put_nowait(event)
                    if isinstance(event, Transcript) and not event.final:
                        text += event.text
                        while match := SENTENCE.match(text):
                            submit(match[0])
                            text = text[match.end() :]
                    elif isinstance(event, BackendError):
                        text = ""
                submit(text)
                sentences.put_nowait(None)
        except* (httpx.HTTPError, ValueError) as errors:
            self.queue.put_nowait(BackendError(str(errors.exceptions[0]) or "TTS request failed"))
        self.queue.put_nowait(ResponseDone())

    async def close(self) -> None:
        if self.listener is not None:
            self.listener.cancel()
            await asyncio.gather(self.listener, return_exceptions=True)
        await super().close()
        await self.asr.close()
        await self.tts.close()
