import asyncio
from ipaddress import ip_address
import json
import logging
import socket
from collections import deque
from collections.abc import Awaitable, Callable
from dataclasses import asdict
from html import escape
from pathlib import Path

from aiohttp import WSMsgType, web

from .. import events
from ..assistance import AssistanceDesk
from ..captures import CaptureLog
from ..conversation_handler import ConversationHandler
from ..event_bus import EventBus
from ..ports import MemoryPort, RobotStatePort, SensorFrame
from ..profile import Profile
from ..task_manager import TaskManager

MAX_CLIENT_EVENTS = 256
FRAME_TTL_MS = 2000
LOG = logging.getLogger(__name__)


def browser_urls(address):
    host, port = address[:2]
    ip = ip_address(host)
    hosts = [host]
    if ip.is_unspecified:
        ipv6 = ip.version == 6
        hosts = ["::1" if ipv6 else "127.0.0.1"]
        # A UDP route lookup selects the outbound interface without sending data.
        try:
            with socket.socket(socket.AF_INET6 if ipv6 else socket.AF_INET, socket.SOCK_DGRAM) as route:
                route.connect(("2001:db8::1" if ipv6 else "192.0.2.1", 9))
                lan = route.getsockname()[0]
                if not ip_address(lan).is_loopback:
                    hosts.append(lan)
        except OSError:
            pass  # Loopback still works on an isolated host.
    return "  ".join(f"http://{'[' + h + ']' if ':' in h else h}:{port}/" for h in hosts)


class UiServer:
    def __init__(
        self,
        host: str,
        port: int,
        bus: EventBus,
        handler: ConversationHandler,
        tasks: TaskManager,
        state: RobotStatePort,
        profile: Profile,
        backend_name: str,
        text_mode: bool,
        origins: tuple[str, ...],
        memory: MemoryPort,
        captures: CaptureLog,
        assistance: AssistanceDesk | None,
        *,
        drive=None,
        log_stats: Callable[[], dict] | None = None,
        sensor_frame: Callable[[str], tuple[SensorFrame, int] | None] | None = None,
        sensor_wait: Callable[[str, int | None], Awaitable[None]] | None = None,
        sensor_source_label: str = "",
    ) -> None:
        self.memory, self.captures, self.assistance = memory, captures, assistance
        self.drive = drive
        self.log_stats = log_stats
        self.host, self.port = host, port
        self.handler, self.tasks, self.state = handler, tasks, state
        self.profile, self.text_mode = profile, text_mode
        self.backend = dict(name=backend_name, connected=False, detail="")
        self.transcript = deque(maxlen=200)
        self.bus = bus
        self.clients = {}
        self.origins = origins
        self.speech = dict(user=False, assistant=False)
        static = Path(__file__).with_name("static")
        self.app = web.Application()
        assets = self.app.router.add_static("/static/", static, append_version=True)
        page = (static / "index.html").read_text(encoding="utf-8")
        for filename in ("style.css", "app.js", "sensors.js"):
            page = page.replace(f"/static/{filename}", str(assets.url_for(filename=filename)))
        page = page.replace("<!--sensor_source-->", escape(sensor_source_label))

        async def index(request):
            return web.Response(
                text=page, content_type="text/html", headers={"Cache-Control": "no-store"}
            )

        def read_sensor(name):
            latest = sensor_frame(name) if sensor_frame else None
            if latest is None:
                return None, 0, "missing"
            frame, age_ns = latest
            age_ms = age_ns // 1_000_000
            return frame, age_ms, "stale" if age_ms >= FRAME_TTL_MS else "live"

        async def sensor(request):
            name = request.match_info["name"]
            frame, age_ms, state = read_sensor(name)
            headers = {"Cache-Control": "no-store", "Cross-Origin-Resource-Policy": "same-origin"}
            if state != "live":
                return web.Response(status=204, headers={**headers, "X-Frame-State": state})
            headers["ETag"] = f'"{frame.received_ns}"'
            headers["X-Frame-Age-Ms"] = str(age_ms)
            headers["X-Frame-TTL-Ms"] = str(FRAME_TTL_MS - age_ms)
            if request.headers.get("If-None-Match") == headers["ETag"]:
                return web.Response(status=304, headers=headers)
            content_type = "image/jpeg"
            if name == "thermal":
                content_type = "application/octet-stream"
                headers["X-Frame-Width"] = str(frame.width)
                headers["X-Frame-Height"] = str(frame.height)
            return web.Response(body=frame.data, content_type=content_type, headers=headers)

        streams = set()

        async def close_streams(app):
            await asyncio.gather(*(ws.close(code=1001, drain=False) for ws in streams))

        async def stream(request):
            self._check_origin(request)
            name = request.match_info["name"]
            ws = web.WebSocketResponse(compress=False, heartbeat=10, max_msg_size=16)
            await ws.prepare(request)
            transport = request.transport
            acknowledged = asyncio.Event()

            async def forward():
                previous = None
                while not ws.closed:
                    frame, age_ms, state = read_sensor(name)
                    if state == "live":
                        acknowledged.clear()
                        async with asyncio.timeout(5):
                            await ws.send_json(dict(
                                stamp_ns=str(frame.stamp_ns), age_ms=age_ms,
                                ttl_ms=FRAME_TTL_MS - age_ms, width=frame.width, height=frame.height,
                            ))
                            await ws.send_bytes(frame.data)
                            await acknowledged.wait()
                    elif state != previous:
                        await ws.send_json({"state": state})
                    previous = state
                    if sensor_wait is None:
                        return
                    await sensor_wait(name, frame.received_ns if frame else None)

            streams.add(ws)
            try:
                async with asyncio.TaskGroup() as group:
                    writer = group.create_task(forward())
                    try:
                        async for message in ws:
                            if message.type != WSMsgType.TEXT or message.data != "ack":
                                await ws.close(code=1002)
                                break
                            acknowledged.set()
                    finally:
                        writer.cancel()
            except* (TimeoutError, ConnectionError):
                transport.abort()
            finally:
                streams.discard(ws)
            return ws

        async def camera(request):
            jpeg = self.captures.get(request.match_info["capture_id"])
            if jpeg is None:
                raise web.HTTPNotFound()
            return web.Response(
                body=jpeg, content_type="image/jpeg", headers={"Cache-Control": "no-store"}
            )

        self.app.router.add_get("/camera/{capture_id}.jpg", camera)
        self.app.router.add_get("/sensors/{name:thermal|rgb|faces}", sensor)
        self.app.router.add_get("/media/{name:thermal|rgb|faces}", stream)
        self.app.on_shutdown.append(close_streams)
        self.app.router.add_get("/", index)
        self.app.router.add_get("/ws", self.websocket)
        bus.add_listener(self.broadcast)

    def snapshot(self):
        return dict(
            type="snapshot",
            **({"dialogue_log": self.log_stats()} if self.log_stats else {}),
            profile=dict(
                name=self.profile.name,
                tools=self.profile.tools,
                speed_scale=self.profile.speed_scale,
            ),
            backend=self.backend,
            text_mode=self.text_mode,
            speech=self.speech.copy(),
            **({"drive": asdict(self.drive.latest)} if self.drive else {}),
            robot=asdict(self.state.latest()),
            tasks=self.tasks.snapshot(),
            transcript=list(self.transcript),
            memory=[asdict(fact) for fact in self.memory.facts()],
            caregiver_calls=self.assistance.open_calls() if self.assistance else [],
        )

    def _check_origin(self, request):
        origins = self.origins or (str(request.url.origin()),)
        if request.headers.get("Origin") not in origins:
            raise web.HTTPForbidden(text="UI origin not allowed")

    async def websocket(self, request):
        self._check_origin(request)
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        queue = asyncio.Queue(MAX_CLIENT_EVENTS)

        async def forward():
            while True:
                await ws.send_json({"type": "event", "event": events.to_json(await queue.get())})

        async def sizes(previous):
            while True:
                await asyncio.sleep(1)
                latest = self.log_stats()
                if latest != previous:
                    await ws.send_json({"type": "dialogue_log", **latest})
                    previous = latest

        async def cancel(task_id):
            result = await self.tasks.cancel_current(announce=True, task_id=task_id)
            await ws.send_json({"type": "cancel_result", "task_id": task_id, "result": result})

        self.clients[ws] = queue, request.transport
        try:
            snapshot = self.snapshot()
            await ws.send_json(snapshot)
            async with asyncio.TaskGroup() as group:
                writer = group.create_task(forward())
                meter = group.create_task(sizes(snapshot["dialogue_log"])) if self.log_stats else None
                try:
                    async for msg in ws:
                        if msg.type == WSMsgType.ERROR:
                            raise ws.exception()
                        try:
                            if msg.type != WSMsgType.TEXT:
                                raise ValueError("expected JSON text")
                            data = json.loads(msg.data)
                        except ValueError as exc:
                            await ws.send_json({"type": "error", "message": str(exc)})
                            continue
                        match data:
                            case {"type": "text", "text": str(text)} if text.strip():
                                await self.handler.send_text(text)
                            case {"type": "drive_power", "enable": bool(enable), "previous": str(previous)} if self.drive:
                                if not self.drive.request(enable, previous):
                                    await ws.send_json({"type": "error", "message": "双臂请求已变化，未发送使能"})
                            case {"type": "cancel_motion", "task_id": str(task_id)} if task_id:
                                group.create_task(cancel(task_id))
                            case {"type": "caregiver_ack", "call_id": str(call_id)} if call_id:
                                result = (
                                    await self.assistance.acknowledge(call_id)
                                    if self.assistance
                                    else {"status": "unknown"}
                                )
                                await ws.send_json(
                                    {
                                        "type": "caregiver_ack_result",
                                        "call_id": call_id,
                                        "result": result,
                                    }
                                )
                            case _:
                                await ws.send_json(
                                    {
                                        "type": "error",
                                        "message": "unknown or malformed client message",
                                    }
                                )
                finally:
                    writer.cancel()
                    if meter:
                        meter.cancel()
        finally:
            self.clients.pop(ws, None)
        return ws

    async def run(self) -> None:
        runner = web.AppRunner(self.app, access_log=None)
        await runner.setup()
        try:
            await web.TCPSite(runner, self.host, self.port).start()
            LOG.info("Web UI  %s", "  ".join(browser_urls(address) for address in runner.addresses))
            await asyncio.Future()
        finally:
            self.bus.remove_listener(self.broadcast)
            for ws in tuple(self.clients):
                await ws.close()
            await runner.cleanup()

    def broadcast(self, event):
        if isinstance(event, events.BackendStatus):
            self.backend.update(connected=event.connected, detail=event.detail)
        elif isinstance(event, events.TranscriptDelta) and event.final:
            self.transcript.append(asdict(event))
        elif isinstance(event, (events.UserSpeechStarted, events.UserSpeechEnded)):
            self.speech["user"] = isinstance(event, events.UserSpeechStarted)
        elif isinstance(event, (events.AssistantSpeechStarted, events.AssistantSpeechEnded)):
            self.speech["assistant"] = isinstance(event, events.AssistantSpeechStarted)
        elif isinstance(event, events.ToolCallFinished) and event.name == "speak":
            if status := event.result.get("status"):
                self.speech["playback"] = status
        for ws, (queue, transport) in tuple(self.clients.items()):
            if queue.full():
                del self.clients[ws]
                transport.abort()
            else:
                queue.put_nowait(event)
