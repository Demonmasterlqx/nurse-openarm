"""Streaming ASR + chat LLM + TTS as three services.  Coupling: network.

    microphone --pcm--> FunAsrStream --final text--> ChatSession --sentences--> SpeechSynth --pcm--> AudioOut
                            |                                                       |
                       2pass-online partial -> SpeechStarted (barge-in)       resampled to 24 kHz

ASR: FunASR runtime WebSocket server (funasr_wss_server / funasr-runtime-sdk),
2pass mode. FunASR identifies segments within a turn delimited by local VAD.
LLM: the same OpenAI-compatible chat completions as ChatBackend (ChatSession).
TTS: OpenAI-compatible POST {tts_url}/audio/speech returning raw PCM16 mono
(response_format="pcm") at TTS_SAMPLE_RATE (CosyVoice and most local TTS
servers ship this endpoint; OpenAI itself answers 24 kHz).

Implements ports.ConversationBackend.

- send_audio: resample 24 kHz -> 16 kHz (numpy, as audio/vad.py does) and
  forward to ASR. clear_input: send {"is_speaking": false} to end the ASR
  segment and discard the whole pending turn.
- The first online text in a turn signals SpeechStarted immediately. Partial
  transcripts and the final transcript share that turn's item_id. Offline
  segments accumulate while local VAD detects speech. Once the speaker stops
  and all online text has an offline result, join the segments and request one reply.
- Reply: emit assistant Transcript deltas as they arrive. Split speech at
  。！？!?；; or newline, with a limit of 60 characters. The first segment
  can also end at ， or , after at least four characters. Stream PCM from
  each TTS request to AudioOut before requesting the next segment. Emit
  ResponseDone after the last PCM chunk.
- Tool calls, rounds, attach_image, inject: exactly as ChatBackend.
- session.audio is False (--text): skip TTS; text replies only.
- interrupt(): cancel the completion and active TTS stream and discard the
  queued segments. Partial assistant text stays out of history.
- Session voice -> TTS "voice"; empty voice uses TTS_VOICE from config.
- Service errors: BackendError(fatal=False) + ResponseDone; ASR socket
  closing ends events() with BackendError(fatal=True).
"""

import asyncio
from collections.abc import AsyncIterator
from contextlib import aclosing
import json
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

# Allow up to 20 s for local Kokoro to synthesize a sentence under full load.
TTS_TIMEOUT = httpx.Timeout(connect=5, read=20, write=5, pool=5)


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
            headers={"Authorization": f"Bearer {api_key}"} if api_key else {},
            timeout=TTS_TIMEOUT,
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


def _segment_end(text: str, first: bool) -> int:
    """Return the length ready for TTS, or zero while waiting for more text."""
    for i, char in enumerate(text[:60]):
        if char in "。！？!?；;\n":
            return i + 1
        if first and char in "，," and len(text[:i].strip()) >= 4:
            return i + 1
    return 60 if len(text) >= 60 else 0


class PipelineBackend(ChatTurns):
    def __init__(self, asr: FunAsrStream, chat: ChatSession, tts: SpeechSynth, voice: str) -> None:
        super().__init__(chat)
        self.asr, self.tts, self.voice = asr, tts, voice
        self.listener = None
        self.speaking = False
        self.segments: list[str] = []
        self._reset_turn()

    def _reset_turn(self):
        self.utterance = uuid4().hex
        self.segments.clear()
        self.online_text = None  # No online text yet in this turn.

    async def _finish_turn_if_ready(self):
        if self.speaking or self.online_text:
            return
        if self.segments:
            text = "".join(self.segments)
            self.queue.put_nowait(Transcript("user", self.utterance, text, True))
            await self.send_text(text)
        self._reset_turn()

    async def user_speech(self, active: bool) -> None:
        self.speaking = active
        if not active:
            await self._finish_turn_if_ready()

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
                    if self.online_text is None:
                        self.queue.put_nowait(SpeechStarted(self.utterance))
                        self.online_text = ""
                    self.online_text += text
                    self.queue.put_nowait(Transcript("user", self.utterance, text, False))
                elif mode == "2pass-offline":
                    text = text.strip()
                    if not text and not self.online_text:
                        continue
                    if text:
                        self.segments.append(text)
                        # The UI appends partials. Only show the previously unseen suffix;
                        # the turn final will replace any inaccurate online transcription.
                        shown = self.online_text or ""
                        if text.startswith(shown) and (suffix := text[len(shown) :]):
                            self.queue.put_nowait(Transcript("user", self.utterance, suffix, False))
                    if self.online_text is not None:
                        self.online_text = ""
                    await self._finish_turn_if_ready()
        except (ConnectionClosed, OSError) as exc:
            detail = str(exc)
        else:
            detail = "FunASR socket closed"
        finally:
            self._reset_turn()
        self.queue.put_nowait(BackendError(detail, fatal=True))
        self.queue.put_nowait(None)

    async def send_audio(self, pcm: bytes) -> None:
        await self.asr.send(samples_16khz(pcm).round().astype("<i2").tobytes())

    async def clear_input(self) -> None:
        self._reset_turn()
        await self.asr.end_segment()

    async def _reply(self):
        if not self.audio:
            await super()._reply()
            return
        sentences: asyncio.Queue[str | None] = asyncio.Queue()

        async def synthesize():
            while (sentence := await sentences.get()) is not None:
                async with aclosing(self.tts.speak(sentence, self.voice)) as speech:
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
