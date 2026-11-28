import asyncio
import json

from aiohttp import web
from aiohttp.test_utils import TestServer
import pytest


@pytest.fixture
async def http_service():
    servers = []

    async def start(routes):
        app = web.Application()
        app.add_routes(routes)
        server = TestServer(app)
        await server.start_server()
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
