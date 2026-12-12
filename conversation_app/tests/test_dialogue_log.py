import asyncio
from datetime import datetime, timedelta
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

from aiohttp.test_utils import TestClient, TestServer
import pytest

from nurse_conversation import events, main, ports
from nurse_conversation.config import load_config
from nurse_conversation.dialogue_log import DialogueLog, storage
from nurse_conversation.event_bus import EventBus
from nurse_conversation.ui.server import UiServer


@pytest.fixture
def config(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv("DIALOGUE_LOG_DIR", raising=False)
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    monkeypatch.setenv("MEMORY_PATH", str(tmp_path / "memory.json"))
    monkeypatch.setenv("CHAT_API_KEY", "configured-secret")
    monkeypatch.setenv("CAREGIVER_WEBHOOK_URL", "http://127.0.0.1:1")
    return load_config(["--backend", "scripted", "--profile", "nurse"])


def records(config):
    return [json.loads(line) for path in sorted(config.dialogue_log_dir.glob("dialogue-*.jsonl"))
            for line in path.read_text().splitlines()]


async def wait_for(condition):
    async with asyncio.timeout(5):
        while not condition():
            await asyncio.sleep(0.01)


async def child_session(directory):
    script = """
import asyncio, sys
from pathlib import Path
from nurse_conversation.dialogue_log.storage import Writer
writer = Writer(Path(sys.argv[1]), [])
writer.put('probe', {'text': '另一个进程☕'})
asyncio.run(writer.close())
print(writer.total)
"""
    process = await asyncio.create_subprocess_exec(sys.executable, "-c", script, str(directory),
                                                   stdout=asyncio.subprocess.PIPE)
    output, _ = await process.communicate()
    assert process.returncode == 0
    return int(output)


async def test_rotation_restart_concurrent_sessions_and_operator_websocket(config, monkeypatch):
    monkeypatch.setattr(storage, "ROTATE_BYTES", 550)
    monkeypatch.setattr(storage, "RESCAN_SECONDS", 0.1)
    directory = config.dialogue_log_dir
    assert directory == Path.cwd() / "nurse_conversation/dialogue"
    profile = main.enabled_profile(config)
    async with DialogueLog(config, profile) as first:
        for index in range(8):
            first(events.TranscriptDelta("user", str(index), "花茶☕", True))
    files = list(directory.glob("*.jsonl"))
    assert len(files) > 1 and all(path.stat().st_mode & 0o777 == 0o600 for path in files)
    assert len(records(config)) == 10
    prior = sum(path.stat().st_size for path in files)
    assert prior == first.writer.total
    for name in ("sdk.log", "codex.log", "ros.jsonl", "dialogue-other.jsonl"):
        (directory / name).write_text("unrelated")
    (directory / f"dialogue-{'a' * 32}-00001.jsonl").symlink_to(files[0])

    async with DialogueLog(config, profile) as second:
        await wait_for(lambda: second.writer.total and second.writer.total > prior)
        bus = EventBus()
        bus.add_listener(second)
        server = UiServer("127.0.0.1", 0, bus, None, SimpleNamespace(snapshot=list),
                          SimpleNamespace(latest=lambda: ports.RobotState("idle", "", "", 0)),
                          profile, "scripted", True, (), SimpleNamespace(facts=list), None, None,
                          log_stats=second.writer.snapshot)
        async with TestClient(TestServer(server.app)) as client:
            origin = str(client.make_url("/").origin())
            async with client.ws_connect("/ws", origin=origin) as socket:
                before = (await socket.receive_json())["dialogue_log"]["bytes"]
                assert before == storage.disk_bytes(directory) > prior
                bus.publish(events.TranscriptDelta("user", "id", "再来一杯☕", True))
                assert await child_session(directory) == storage.disk_bytes(directory)
                await wait_for(lambda: second.writer.total == storage.disk_bytes(directory))
                async with asyncio.timeout(3):
                    while True:
                        update = await socket.receive_json()
                        if update["type"] == "dialogue_log" and update["bytes"] == storage.disk_bytes(directory):
                            break
                    assert update["bytes"] > before
            async with client.ws_connect("/ws", origin=origin) as socket:
                assert (await socket.receive_json())["dialogue_log"]["bytes"] == update["bytes"]
    assert storage.disk_bytes(directory) == sum(path.stat().st_size for path in directory.glob(
        "dialogue-*-*.jsonl") if not path.is_symlink())
    closed = storage.disk_bytes(directory)
    assert await child_session(directory) == storage.disk_bytes(directory) > closed


async def test_io_retry_privacy_and_incomplete_calls(config):
    directory = config.dialogue_log_dir
    directory.parent.mkdir()
    directory.touch()
    async with DialogueLog(config, main.enabled_profile(config)) as log:
        await wait_for(lambda: log.writer.error)
        log(events.TranscriptDelta("assistant", "one", "partial-canary", False))
        log(events.TranscriptDelta("assistant", "one", "欢迎<think>hidden-canary</think>您", True))
        log(events.ToolCallRequested("first", "camera", {
            "source": "thermal", "question": "温度？ wss://host/?Signature=url-canary",
            "headers": {"Authorization": "Bearer header-canary"}, "secretId": "id-canary",
            "nested": [{"api_key": "api-canary", "reasoning_content": "reason-canary"}],
            "image": "photo-canary", "sample": b"bytes-canary",
        }))
        log(events.TranscriptDelta("user", "two", "configured-secret token=token-canary", True))
        log(events.ToolCallFinished("first", "camera", {
            "observation": "约 25℃ data:image/jpeg;base64,photo-canary",
            "message": "Authorization: Bearer auth-canary", "capture_id": "123",
        }))
        log(events.ResponseError('{"message":"provider-canary"}'))
        log(events.ToolCallRequested("unfinished", "wave", {}))
        directory.unlink()
        await wait_for(lambda: not log.writer.error)
    rows = records(config)
    text = json.dumps(rows, ensure_ascii=False)
    assert all(term not in text for term in ("canary", "configured-secret", "Bearer", "data:image"))
    assert "欢迎" in text and "温度？" in text and "约 25℃" in text
    assert all(datetime.fromisoformat(row["ts"]).utcoffset() == timedelta(0) for row in rows)
    completed, missing = [row for row in rows if row["event"] == "tool_result"]
    assert completed["turn"] == 0 and completed["result"]["capture_id"] == "123"
    assert missing["status"] == "incomplete" and "result" not in missing


async def test_classifier_and_vision_public_results(config, monkeypatch):
    import httpx
    from nurse_conversation.backends.chat import ChatSession
    from nurse_conversation.backends.vision import observe

    real_client = httpx.AsyncClient

    def provider(request):
        body = json.loads(request.content)
        result = "一只白色茶杯" if body["model"] == "qwen3-vl-plus" else "interrupt"
        return httpx.Response(200, json={"choices": [{"finish_reason": "stop", "message": {
            "content": result, "reasoning_content": "reason-canary"}}]})

    monkeypatch.setattr(httpx, "AsyncClient", lambda **kwargs: real_client(
        transport=httpx.MockTransport(provider), **kwargs))
    async with DialogueLog(config, main.enabled_profile(config)):
        chat = ChatSession("https://local.invalid", "configured-secret", "deepseek-test", None)
        try:
            assert await chat.classify_interruption(["护士"], "护士，稍等", "你好") == "interrupt"
            assert await observe(("local.invalid", "configured-secret"), b"photo-canary", "桌上是什么") == "一只白色茶杯"
        finally:
            await chat.close()
    rows = records(config)
    assert "canary" not in json.dumps(rows) and "configured-secret" not in json.dumps(rows)
    starts = {row["role"]: row for row in rows if row["event"] == "model_start"}
    ends = {row["role"]: row for row in rows if row["event"] == "model_result"}
    assert starts["interrupt_intent"]["arguments"]["transcript"] == "护士，稍等"
    assert ends["interrupt_intent"]["decision"] == "interrupt"
    assert starts["vision"]["question"] == "桌上是什么" and ends["vision"]["observation"] == "一只白色茶杯"
    assert all(starts[role]["model_id"] == row["model_id"] for role, row in ends.items())


async def test_full_queue_and_shutdown_on_disk_failure(config, monkeypatch):
    from queue import Queue

    monkeypatch.setattr(storage, "Queue", lambda _: Queue(2))
    directory = config.dialogue_log_dir
    directory.parent.mkdir()
    directory.touch()
    async with DialogueLog(config, main.enabled_profile(config)) as log:
        await wait_for(lambda: log.writer.error)
        for index in range(8):
            log(events.TranscriptDelta("user", str(index), "磁盘暂不可用", True))
        lost = log.writer.snapshot()["lost"]
        assert lost > 0
        directory.unlink()
        await wait_for(lambda: not log.writer.error)
    assert any(row.get("event") == "storage_loss" and row["lost"] >= lost for row in records(config))

    unwritable = next(directory.glob("dialogue-*.jsonl"))
    async with asyncio.timeout(2):
        broken = storage.Writer(unwritable / "logs", [])
        for index in range(4):
            broken.put("probe", {"turn": index})
        await wait_for(lambda: broken.error)
        await broken.close()
        assert not broken.thread.is_alive() and broken.error


async def test_realtime_wire_invalid_and_incomplete_results(config):
    from dataclasses import replace
    from test_realtime import call, done, receive, session

    config = replace(config, backend="realtime")
    async with DialogueLog(config, main.enabled_profile(config)), session() as (backend, socket, incoming):
        await backend.send_text("查询")
        await receive(socket)
        await receive(socket)
        await socket.send(json.dumps({"type": "response.created", "response": {"id": "primary"}}))
        await socket.send(json.dumps(done("primary", "completed", [call("wave", "bad", "{invalid-canary"),
                                         call("salute", "partial", '{"side":"left"}', "incomplete")])))
        assert isinstance(await incoming.get(), ports.ResponseDone)
        assert json.loads((await receive(socket))["item"]["output"])["error"]
        await receive(socket)
        await socket.send(json.dumps(done("followup", "failed")))
        assert isinstance(await incoming.get(), ports.ResponseDone)
    rows = records(config)
    assert "invalid-canary" not in json.dumps(rows)
    models = [row for row in rows if row["event"] == "model_result"]
    assert [row["status"] for row in models] == ["completed", "failed"]
    assert models[0]["tools"][1] == {"call_id": "partial", "name": "salute", "status": "incomplete",
                                     "arguments": {"side": "left"}}
    wire = next(row for row in rows if row["event"] == "provider_tool_result")
    assert wire["call_id"] == "bad" and wire["result"]["error"] and wire["model_id"] == models[0]["model_id"]
    assert not any(row["event"] == "tool_start" for row in rows)


async def test_speech_gesture_terminal_result(config):
    from time import monotonic
    from nurse_conversation.speech_gestures import SpeechGestures

    state = SimpleNamespace(latest=lambda: ports.RobotState("idle", "", "", 0))
    tasks = SimpleNamespace(bus=EventBus(), active={}, state=state, speed_scale=0.5)
    handle = Mock(result=AsyncMock(return_value=ports.MotionResult(False, "canceled", "stopped")))
    player = Mock(submit=AsyncMock(return_value=handle))
    async with DialogueLog(config, main.enabled_profile(config)):
        gestures = SpeechGestures(tasks, player, SimpleNamespace(last_output=monotonic()))
        gestures.request_id = "accent-1"
        await gestures.play(monotonic() + 3)
        await gestures.close()
    motion = next(row for row in records(config) if row["event"] == "motion_result")
    assert (motion["origin"], motion["task_id"], motion["status"], motion["message"]) == (
        "speech_gesture", "accent-1", "canceled", "stopped")


async def test_main_no_ui_chat_memory_camera_and_late_motion(config, monkeypatch, chat_service, stream):
    url, requests, replies = chat_service
    monkeypatch.setenv("CHAT_BASE_URL", url)
    monkeypatch.setenv("CHAT_MODEL", "deepseek-test")
    monkeypatch.setattr("nurse_conversation.robot.ros.RosBridge", Mock())
    camera = SimpleNamespace(capture_jpeg=AsyncMock(return_value=b"jpeg-canary"))
    monkeypatch.setattr("nurse_conversation.robot.camera_client.CameraClient", Mock(return_value=camera))
    monkeypatch.setattr("nurse_conversation.backends.chat.observe", AsyncMock(return_value="桌上有茶杯"))
    result = asyncio.get_running_loop().create_future()
    handle = SimpleNamespace(started=AsyncMock(return_value=None), result=lambda: result)
    care = SimpleNamespace(submit=AsyncMock(return_value=handle), close=AsyncMock())
    monkeypatch.setattr("nurse_conversation.robot.care_player.CarePlayer", Mock(return_value=care))
    ready = asyncio.get_running_loop().create_future()

    async def stdin(handler):
        ready.set_result(handler)
        await asyncio.Future()

    monkeypatch.setattr(main, "read_stdin", stdin)
    config = load_config(["--backend", "chat", "--profile", "nurse", "--text", "--no-ui"])
    runner = asyncio.create_task(main.run(config))
    try:
        async with asyncio.timeout(8):
            handler = await ready
            await requests.get()
            await replies.put(stream({"content": "你好"}, "stop"))
            await handler.send_text("我喜欢茶，看看桌子，挥挥手")
            await requests.get()
            calls = [("remember", '{"fact":"喜欢茶"}'), ("camera", '{"question":"桌上有什么"}'),
                     ("wave", "{}"), ("forget", "{malformed-canary")]
            await replies.put(stream({"reasoning_content": "thinking-canary", "tool_calls": [
                {"id": name, "index": index, "function": {"arguments": args, "name": name}}
                for index, (name, args) in enumerate(calls)
            ]}, "tool_calls"))
            await requests.get()
            await replies.put(stream({"content": "看见茶杯。"}, "stop"))
            await handler.send_text("第二轮")
            await requests.get()
            result.set_result(ports.MotionResult(False, "controller_failed", "未完成"))
            await replies.put(503)
            await requests.get()
            await replies.put(stream({"content": "没有终稿"}))
            await wait_for(lambda: not handler.backend.active)
            await handler.send_text("第三轮")
            await requests.get()
            await handler.backend.interrupt()
            await replies.put(200)
    finally:
        runner.cancel()
        with pytest.raises(asyncio.CancelledError):
            await runner
    rows = records(config)
    assert "canary" not in json.dumps(rows)
    assert [row["text"] for row in rows if row["event"] == "transcript" and row["role"] == "assistant"] == ["你好", "看见茶杯。"]
    tools = {row["name"]: row for row in rows if row["event"] == "tool_result"}
    assert tools["remember"]["result"]["fact_id"]
    assert tools["camera"]["result"]["observation"] == "桌上有茶杯"
    assert tools["camera"]["result"]["capture_id"] and tools["camera"]["duration_ms"] >= 0
    motion = next(row for row in rows if row["event"] == "motion_result")
    assert motion["task_id"] == tools["wave"]["result"]["task_id"]
    assert motion["turn"] == 1 and motion["call_id"] == "wave" and motion["status"] == "failed"
    assert any(row.get("name") == "forget" and "error" in row.get("result", {}) for row in rows)
    assert [row["status"] for row in rows if row["event"] == "model_result"] == [
        "completed", "completed", "completed", "failed", "incomplete", "interrupted"]


async def test_default_qwen_voice_main_without_ui(config, monkeypatch):
    from test_qwen import Media, Peer
    from websockets.asyncio.server import serve

    monkeypatch.delenv("NURSE_BACKEND", raising=False)
    monkeypatch.delenv("QWEN_API_KEY", raising=False)
    monkeypatch.delenv("DASHSCOPE_API_KEY", raising=False)
    monkeypatch.setenv("NURSE_PROFILE", "basic")
    monkeypatch.setattr("nurse_conversation.robot.ros.RosBridge", Mock())
    media = Media()
    monkeypatch.setattr("nurse_conversation.backends.qwen.QwenAudio", Mock(return_value=media))
    finished = asyncio.Event()

    async def provider(socket):
        peer = Peer(socket)
        await peer.send("session.created", session={})
        peer.session = json.loads(await socket.recv())["session"]
        await peer.send("session.updated", session=peer.session)
        await peer.input("voice1", "您好")
        await peer.response("response1")
        await peer.tool("response1", "wire", "get_robot_state")
        output = json.loads(await socket.recv())["item"]
        assert json.loads(output["output"])["state"] == "offline"
        await peer.send("response.text.done", response_id="response1", text="我在。")
        await peer.done("response1")
        assert json.loads(await socket.recv())["type"] == "response.create"
        await peer.response("old")
        await peer.input("voice2", "继续")
        await peer.tool("old", "stale", "wave")
        await peer.send("response.done", response={"id": "old", "status": "cancelled"})
        await peer.response("response2")
        await peer.send("response.done", response={"id": "response2", "status": "failed",
                        "status_details": {"error": {"code": "bad_input", "message": "dump-canary"}}})
        finished.set()
        await socket.wait_closed()

    async with serve(provider, "127.0.0.1", 0) as server, asyncio.timeout(6):
        port = server.sockets[0].getsockname()[1]
        monkeypatch.setenv("QWEN_WS_URL", f"ws://127.0.0.1:{port}")
        config = load_config(["--no-ui"])
        assert config.backend == "qwen" and not config.text_mode
        runner = asyncio.create_task(main.run(config))
        try:
            await finished.wait()
            await wait_for(lambda: any(row.get("error") == "bad_input" for row in records(config)))
        finally:
            runner.cancel()
            with pytest.raises(asyncio.CancelledError):
                await runner
    rows = records(config)
    assert "dump-canary" not in json.dumps(rows)
    assert [row["text"] for row in rows if row["event"] == "transcript"] == ["您好", "我在。", "继续"]
    assert {row["text"] for row in rows if row["event"] == "model_result" and row["role"] == "asr"} == {"您好", "继续"}
    wire = next(row for row in rows if row["event"] == "provider_tool_result")
    tool = next(row for row in rows if row["event"] == "tool_result")
    assert wire["execution_id"] == tool["call_id"] and wire["result"] == tool["result"]
    assert any(row["event"] == "late_response" and row["turn"] == 1 for row in rows)
    assert any(row["event"] == "provider_tool_ignored" and row["call_id"] == "stale" for row in rows)
