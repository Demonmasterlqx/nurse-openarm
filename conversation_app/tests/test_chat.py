import asyncio
import json
from contextlib import asynccontextmanager

from aiohttp import web
import pytest

from nurse_conversation import ports
from nurse_conversation.backends.chat import ChatBackend


@asynccontextmanager
async def connected(url, *, timeout=5):
    backend = ChatBackend(url, "test-key", "llm", 0.5)
    try:
        async with asyncio.timeout(timeout):
            await backend.connect(
                ports.SessionConfig(
                    "instructions", [{"type": "function", "name": "camera"}], "", "", False
                )
            )
            yield backend, backend.events()
    finally:
        await backend.close()


def tools(stream, arguments):
    return (
        stream(
            {
                "tool_calls": [
                    dict(index=i, id=str(i), function={"name": "camera", "arguments": arg[:1]})
                    for i, arg in enumerate(arguments)
                ]
            }
        )
        + stream(
            {
                "tool_calls": [
                    dict(index=i, function={"arguments": arg[1:]})
                    for i, arg in enumerate(arguments)
                ]
            },
            "tool_calls",
        )
        + b"data: [DONE]\n\n"
    )


async def test_round_images_and_coalesced_turns(chat_service, stream):
    url, requests, replies = chat_service
    async with connected(url) as (backend, events):
        await backend.inject("silent", False)
        assert requests.empty()
        await backend.send_text("look")
        first = await requests.get()
        assert first == {
            "model": "llm",
            "stream": True,
            "temperature": 0.5,
            "tools": [{"type": "function", "function": {"name": "camera"}}],
            "messages": [
                {"role": r, "content": c}
                for r, c in [("system", "instructions"), ("system", "silent"), ("user", "look")]
            ],
        }
        await replies.put(tools(stream, ['{"n":1}', "{}", "{bad"]))
        assert await anext(events) == ports.ToolCall("0", "camera", {"n": 1})
        assert await anext(events) == ports.ToolCall("1", "camera", {})
        assert await anext(events) == ports.ResponseDone()
        await backend.attach_image(b"abc", "note")
        await backend.send_tool_result("1", {"n": 2})
        await backend.send_text("and then?")
        await backend.inject("reply please", True)
        with pytest.raises(TimeoutError):
            await asyncio.wait_for(requests.get(), 0.05)
        await backend.send_tool_result("0", {"n": 1})
        messages = (await requests.get())["messages"][3:]
        assert [m["role"] for m in messages] == [
            "assistant",
            "tool",
            "tool",
            "tool",
            "user",
            "user",
            "system",
        ]
        assert {m["tool_call_id"]: json.loads(m["content"]) for m in messages[1:4]} == {
            "0": {"n": 1},
            "1": {"n": 2},
            "2": {"error": "invalid JSON arguments"},
        }
        assert messages[4]["content"] == [
            {"type": "text", "text": "note"},
            {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,YWJj"}},
        ]
        await replies.put(
            stream({"content": "你"}) + stream({"content": "好"}, "stop") + b"data: [DONE]\n\n"
        )
        a, b, final = [await anext(events) for _ in range(3)]
        assert (a.text, b.text, final.text) == ("你", "好", "你好") and final.final
        assert a.item_id == b.item_id == final.item_id and not (a.final or b.final)
        assert await anext(events) == ports.ResponseDone()
        with pytest.raises(TimeoutError):
            await asyncio.wait_for(requests.get(), 0.05)


async def test_reasoning_stays_in_history_across_tool_and_user_turns(chat_service, stream):
    url, requests, replies = chat_service
    async with connected(url) as (backend, events):
        await backend.send_text("look")
        await requests.get()
        await replies.put(
            stream({"reasoning_content": "check "})
            + stream({"reasoning_content": "camera"})
            + tools(stream, ["{}"])
        )
        assert await anext(events) == ports.ToolCall("0", "camera", {})
        assert await anext(events) == ports.ResponseDone()
        await backend.send_tool_result("0", {"ok": True})
        messages = (await requests.get())["messages"]
        assert messages[-2]["reasoning_content"] == "check camera"
        assert messages[-1]["tool_call_id"] == "0"
        await replies.put(stream({"reasoning_content": "checked", "content": "ok"}, "stop"))
        delta = await anext(events)
        assert delta.text == "ok" and not delta.final
        assert await anext(events) == ports.Transcript("assistant", delta.item_id, "ok", True)
        assert await anext(events) == ports.ResponseDone()
        await backend.send_text("again")
        messages = (await requests.get())["messages"]
        assert messages[-2] == {"role": "assistant", "content": "ok", "reasoning_content": "checked"}


@pytest.mark.parametrize("delta", [{}, {"reasoning_content": ""}])
async def test_empty_reply_keeps_next_request_valid(chat_service, stream, delta):
    url, requests, replies = chat_service
    async with connected(url) as (backend, events):
        await backend.send_text("first")
        await requests.get()
        await replies.put(stream(delta, "stop"))
        assert await anext(events) == ports.ResponseDone()
        await backend.send_text("again")
        assert (await requests.get())["messages"][-2] == {"role": "assistant", "content": "", **delta}


async def test_delayed_first_chat_chunk(chat_service, stream):
    url, _, replies = chat_service

    async def queued(request):
        response = web.StreamResponse(headers={"Content-Type": "text/event-stream"})
        await response.prepare(request)
        await asyncio.sleep(7)
        await response.write(stream({"content": "你好"}, "stop"))
        return response

    async with connected(url, timeout=15) as (backend, events):
        await replies.put(queued)
        await backend.send_text("打个招呼")
        delta = await anext(events)
        assert isinstance(delta, ports.Transcript) and delta.text == "你好" and not delta.final
        assert await anext(events) == ports.Transcript("assistant", delta.item_id, "你好", True)
        assert await anext(events) == ports.ResponseDone()


async def test_interrupt_discards_partial_reply(chat_service, stream):
    url, requests, replies = chat_service
    release = asyncio.Event()

    async def stalled(request):
        response = web.StreamResponse(headers={"Content-Type": "text/event-stream"})
        await response.prepare(request)
        await response.write(stream({"content": "半截"}))
        await release.wait()
        return response

    async with connected(url) as (backend, events):
        await replies.put(stalled)
        await backend.send_text("first")
        await requests.get()
        assert (await anext(events)).text == "半截"
        await backend.interrupt()
        release.set()
        assert await anext(events) == ports.ResponseDone()
        await backend.inject("new turn", True)
        assert [m["content"] for m in (await requests.get())["messages"]] == [
            "instructions",
            "first",
            "new turn",
        ]
        await replies.put(stream({"content": "ok"}, "stop"))
        assert (await anext(events)).text == "ok"


@pytest.mark.parametrize(
    "failure,fatal", [(500, False), (401, True), (b"data: invalid\n\n", False)]
)
async def test_response_errors(chat_service, stream, failure, fatal):
    url, requests, replies = chat_service
    async with connected(url) as (backend, events):
        await replies.put(failure)
        await backend.send_text("test")
        error = await anext(events)
        assert isinstance(error, ports.BackendError) and error.fatal == fatal
        assert await anext(events) == ports.ResponseDone()
        if not fatal:
            await replies.put(stream({"content": "recovered"}, "stop"))
            await backend.send_text("again")
            assert (await anext(events)).text == "recovered"


async def test_http_error_reports_provider_reason(chat_service):
    url, _, replies = chat_service

    async def rejected(request):
        return web.json_response({"error": {"message": "Missing reasoning_content"}}, status=400)

    async with connected(url) as (backend, events):
        await replies.put(rejected)
        await backend.send_text("test")
        assert await anext(events) == ports.BackendError("Chat HTTP 400: Missing reasoning_content")
        assert await anext(events) == ports.ResponseDone()


@pytest.mark.parametrize(
    "chunk",
    [
        {"choices": {}},
        {"choices": [{}]},
        {"choices": [{"delta": {"content": []}}]},
        {"choices": [{"delta": {"tool_calls": {}}}]},
        {"choices": [{"delta": {"tool_calls": [{"function": {}}]}}]},
        {"choices": [{"delta": {"tool_calls": [{"index": 0, "type": "custom"}]}}]},
        {"choices": [{"delta": {"tool_calls": [{"index": 0, "function": "camera"}]}}]},
        {"choices": [{"delta": {"tool_calls": [{"index": 0, "function": {"arguments": []}}]}}]},
    ],
)
async def test_malformed_chunk_keeps_session(chat_service, stream, chunk):
    url, _, replies = chat_service
    async with connected(url) as (backend, events):
        await replies.put(f"data: {json.dumps(chunk)}\n\n".encode())
        await backend.send_text("first")
        error = await anext(events)
        assert isinstance(error, ports.BackendError) and not error.fatal
        assert error.message.startswith("malformed chunk:")
        assert await anext(events) == ports.ResponseDone()
        await replies.put(stream({"content": "ok"}, "stop") + b'data: {"choices": []}\n\n')
        await backend.send_text("again")
        assert (await anext(events)).text == "ok"
        assert (await anext(events)).final and await anext(events) == ports.ResponseDone()
