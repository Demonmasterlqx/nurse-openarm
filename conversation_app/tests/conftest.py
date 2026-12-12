import asyncio
import base64
from contextlib import asynccontextmanager
import hmac
import json
from urllib.parse import urlsplit

from aiohttp import web
from aiohttp.test_utils import TestServer
import pytest
import websocket
from websockets.asyncio.client import connect

from nurse_conversation import ports
from nurse_conversation.config import load_config
from nurse_conversation.main import make_backend


@pytest.fixture
async def http_service():
    servers = []

    async def start(routes, *, signed=False):
        app = web.Application()
        app.add_routes(routes)
        server = TestServer(app)
        await server.start_server(**({"access_log": None} if signed else {}))
        servers.append(server)
        return str(server.make_url("/")).rstrip("/")

    yield start
    for server in servers:
        await server.close()


def sse(delta, finish=None):
    return (
        "data: " + json.dumps({"choices": [{"delta": delta, "finish_reason": finish}]}) + "\n\n"
    ).encode()


@pytest.fixture
async def chat_service(http_service):
    requests, replies = asyncio.Queue(), asyncio.Queue()

    async def completion(request):
        await requests.put(await request.json())
        reply = await replies.get()
        if callable(reply):
            return await reply(request)
        if isinstance(reply, int):
            return web.Response(status=reply)
        return web.Response(content_type="text/event-stream", body=reply)

    url = await http_service([web.post("/chat/completions", completion)])
    return url, requests, replies


@pytest.fixture
def stream():
    return sse


@pytest.fixture
async def tencent_pipeline(http_service, chat_service, monkeypatch, tmp_path):
    peers, packets = asyncio.Queue(), asyncio.Queue()

    async def serve(request):
        params = dict(request.query)
        signature = params.pop("signature")
        query = "&".join(f"{key}={params[key]}" for key in sorted(params))
        signed = f"asr.cloud.tencent.com{request.path}?{query}".encode()
        assert base64.b64decode(signature) == hmac.digest(b"key", signed, "sha1")
        assert (
            params["engine_model_type"],
            params["voice_format"],
            params["needvad"],
            params["convert_num_mode"],
        ) == ("16k_zh_en_2.0", "1", "1", "1")
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        await ws.send_json({"code": 0, "voice_id": params["voice_id"]})
        await peers.put(ws)
        async for msg in ws:
            await packets.put(msg.data)
        return ws

    asr_url = await http_service([web.get("/asr/v2/123", serve)], signed=True)
    real_socket = websocket.WebSocketApp

    def local_socket(signed_url, *args, **kwargs):
        parts = urlsplit(signed_url)
        assert (parts.scheme, parts.netloc) == ("wss", "asr.cloud.tencent.com")
        return real_socket(
            asr_url.replace("http:", "ws:") + parts.path + "?" + parts.query,
            *args,
            **kwargs,
        )

    monkeypatch.setattr(websocket, "WebSocketApp", local_socket)
    monkeypatch.chdir(tmp_path)
    for key, value in {
        "TENCENT_APP_ID": "123",
        "TENCENT_SECRET_ID": "id",
        "TENCENT_SECRET_KEY": "key",
        "CHAT_BASE_URL": chat_service[0],
        "CHAT_MODEL": "llm",
    }.items():
        monkeypatch.setenv(key, value)

    @asynccontextmanager
    async def start(tts_handler=None, audio=True, *, timeout=8, playback=None,
                    wake_words=("护士", "護士", "nurse"), interrupt_mode="shadow"):
        async def serve_tts(request):
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            params = dict(request.query)
            signature = params.pop("Signature")
            query = "&".join(f"{key}={params[key]}" for key in sorted(params))
            signed = f"GETtts.cloud.tencent.com/stream_ws?{query}".encode()
            expected = hmac.digest(b"key", signed, "sha1")
            assert base64.b64decode(signature) == expected
            assert (params["Codec"], params["SampleRate"]) == ("pcm", "24000")
            await ws.send_json({"code": 0})
            await tts_handler(params, ws)
            if not ws.closed:
                await ws.send_json({"code": 0, "final": 1})
            return ws

        routes = [web.get("/stream_ws", serve_tts)] if tts_handler else []
        url = await http_service(routes, signed=True)

        def local_connect(signed_url, **kwargs):
            parts = urlsplit(signed_url)
            assert (parts.scheme, parts.netloc) == ("wss", "tts.cloud.tencent.com")
            return connect(url.replace("http:", "ws:") + parts.path + "?" + parts.query, **kwargs)

        monkeypatch.setattr("nurse_conversation.backends.tencent_tts.connect", local_connect)
        prior_timeout = websocket.getdefaulttimeout()
        backend = make_backend(load_config(["--backend", "pipeline"]))
        if playback is not None:
            backend.bind_playback(playback, list(wake_words), interrupt_mode)
        try:
            async with asyncio.timeout(timeout):
                from nurse_conversation.tools.registry import ToolRegistry
                schemas = ToolRegistry(["speak"]).schemas() if audio else []
                await backend.connect(ports.SessionConfig("", schemas, "", "", audio))
                yield backend, peers, packets, backend.events()
        finally:
            await backend.close()
            websocket.setdefaulttimeout(prior_timeout)

    return start
