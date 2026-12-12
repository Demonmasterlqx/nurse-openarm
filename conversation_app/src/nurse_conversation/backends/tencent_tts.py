"""Tencent realtime TTS, one signed WebSocket per segment."""

import asyncio
import base64
from collections.abc import AsyncGenerator
from contextlib import aclosing
import hmac
import json
import re
import time
from urllib.parse import quote, urlencode
from uuid import uuid4

from websockets.asyncio.client import connect
from websockets.exceptions import WebSocketException

from .. import dialogue_log
from ..ports import SAMPLE_RATE, SpeechUnavailable


ENDPOINT = "tts.cloud.tencent.com/stream_ws"
VOICE_TYPES = {
    "zh-CN": {"female": 501004, "male": 501005},
    "en": {"female": 501009, "male": 501008},
    "yue": {"female": 404000, "male": 404001},
}


def _segments(text):
    # The service accepts 1800 UTF-8 bytes per request.
    remaining = text.encode("utf-8")
    while len(remaining) > 1800:
        prefix = remaining[:1800].decode("utf-8", errors="ignore")
        breaks = list(re.finditer(r"[。！？.!?；;，,\s]+", prefix))
        segment = prefix[:breaks[-1].end()] if breaks else prefix
        if segment.strip():
            yield segment
        remaining = remaining[len(segment.encode("utf-8")) :]
    if remaining.strip():
        yield remaining.decode("utf-8")


class TencentTts:
    def __init__(self, app_id: str, secret_id: str, secret_key: str) -> None:
        self.app_id = app_id
        self.secret_id = secret_id
        self.secret_key = secret_key.encode()

    def _signed_url(self, text: str, voice_type: int, volume: float) -> str:
        now = int(time.time())
        params = {
            "Action": "TextToStreamAudioWS",
            "AppId": self.app_id,
            "Codec": "pcm",
            "Expired": now + 300,
            "SampleRate": SAMPLE_RATE,
            "SecretId": self.secret_id,
            "SessionId": str(uuid4()),
            "Text": text,
            "Timestamp": now,
            "VoiceType": voice_type,
            "Volume": volume,
        }
        # Tencent signs the unescaped values, then URL-encodes them for transport.
        query = "&".join(f"{key}={params[key]}" for key in sorted(params))
        digest = hmac.digest(self.secret_key, f"GET{ENDPOINT}?{query}".encode(), "sha1")
        params["Signature"] = base64.b64encode(digest).decode()
        return f"wss://{ENDPOINT}?{urlencode(params, quote_via=quote)}"

    async def speak(
        self, text: str, language: str, volume: float, voice: str
    ) -> AsyncGenerator[bytes, None]:
        try:
            for segment in _segments(text):
                url = self._signed_url(segment, VOICE_TYPES[language][voice], volume)
                with dialogue_log.model("tts", text=segment, language=language, volume=volume,
                                        voice=voice, voice_type=VOICE_TYPES[language][voice]) as request:
                    received = False
                    async with aclosing(self._receive(url)) as chunks:
                        async for pcm in chunks:
                            received = True
                            yield pcm
                    request.finish(status="synthesized" if received else "empty")
        except (WebSocketException, OSError, ValueError) as exc:
            raise SpeechUnavailable(f"语音合成失败（{type(exc).__name__}）") from None

    async def _receive(self, url):
        async with connect(url, open_timeout=5, close_timeout=1) as socket:
            tail = b""
            while True:
                async with asyncio.timeout(20):
                    frame = await socket.recv()
                if isinstance(frame, bytes):
                    data = tail + frame
                    size = len(data) // 2 * 2
                    tail = data[size:]
                    if size:
                        yield data[:size]
                    continue
                status = json.loads(frame)
                if not isinstance(status, dict) or "code" not in status:
                    raise ValueError("Tencent TTS returned an invalid status")
                if status["code"] != 0:
                    raise SpeechUnavailable(f"语音合成失败（{status['code']}）")
                if status.get("final") == 1:
                    if tail:
                        raise ValueError("Tencent TTS returned incomplete PCM16")
                    return
