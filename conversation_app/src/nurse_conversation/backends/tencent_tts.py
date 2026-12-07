"""Tencent realtime TTS, one signed WebSocket per segment."""

import asyncio
import base64
from collections.abc import AsyncIterator
import hmac
import json
import time
from urllib.parse import quote, urlencode
from uuid import uuid4

from websockets.asyncio.client import connect

from ..ports import SAMPLE_RATE


ENDPOINT = "tts.cloud.tencent.com/stream_ws"
MANDARIN_VOICE = 501004  # 月华, 24 kHz conversational voice


class TencentTts:
    def __init__(self, app_id: str, secret_id: str, secret_key: str) -> None:
        self.app_id = app_id
        self.secret_id = secret_id
        self.secret_key = secret_key.encode()

    def _signed_url(self, text: str) -> str:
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
            "VoiceType": MANDARIN_VOICE,
        }
        # Tencent signs the unescaped values, then URL-encodes them for transport.
        query = "&".join(f"{key}={params[key]}" for key in sorted(params))
        digest = hmac.digest(self.secret_key, f"GET{ENDPOINT}?{query}".encode(), "sha1")
        params["Signature"] = base64.b64encode(digest).decode()
        return f"wss://{ENDPOINT}?{urlencode(params, quote_via=quote)}"

    async def speak(self, text: str) -> AsyncIterator[bytes]:
        async with connect(self._signed_url(text), open_timeout=5, close_timeout=1) as socket:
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
                    raise ValueError(f"Tencent TTS ({status['code']}): {status.get('message', '')}")
                if status.get("final") == 1:
                    if tail:
                        raise ValueError("Tencent TTS returned incomplete PCM16")
                    return
