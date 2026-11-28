import asyncio
import json
from collections import deque
from dataclasses import asdict
from pathlib import Path

from aiohttp import WSMsgType, web

from .. import events
from ..conversation_handler import ConversationHandler
from ..event_bus import EventBus
from ..ports import RobotStatePort
from ..profile import Profile
from ..task_manager import TaskManager


MAX_CLIENT_EVENTS = 256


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
    ) -> None:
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

        async def index(request):
            return web.FileResponse(static / "index.html")

        self.app.router.add_get("/", index)
        self.app.router.add_get("/ws", self.websocket)
        self.app.router.add_static("/static/", static)
        bus.add_listener(self.broadcast)

    def snapshot(self):
        return dict(
            type="snapshot",
            profile=dict(
                name=self.profile.name,
                tools=self.profile.tools,
                speed_scale=self.profile.speed_scale,
            ),
            backend=self.backend,
            text_mode=self.text_mode,
            speech=self.speech.copy(),
            robot=asdict(self.state.latest()),
            tasks=self.tasks.snapshot(),
            transcript=list(self.transcript),
        )

    async def websocket(self, request):
        origins = self.origins or (str(request.url.origin()),)
        if request.headers.get("Origin") not in origins:
            raise web.HTTPForbidden(text="UI origin not allowed")
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        queue = asyncio.Queue(MAX_CLIENT_EVENTS)

        async def forward():
            while True:
                await ws.send_json({"type": "event", "event": events.to_json(await queue.get())})

        self.clients[ws] = queue, request.transport
        try:
            await ws.send_json(self.snapshot())
            async with asyncio.TaskGroup() as group:
                writer = group.create_task(forward())
                try:
                    async for msg in ws:
                        if msg.type == WSMsgType.ERROR:
                            raise ws.exception()
                        try:
                            if msg.type != WSMsgType.TEXT:
                                raise ValueError("expected JSON text")
                            data = json.loads(msg.data)
                            match data:
                                case {"type": "text", "text": str(text)} if text.strip():
                                    action = self.handler.send_text(text)
                                case {"type": "cancel_motion", "task_id": str(task_id)} if task_id:
                                    action = self.tasks.cancel_current(
                                        announce=True, task_id=task_id
                                    )
                                case _:
                                    raise ValueError("unknown or malformed client message")
                        except ValueError as exc:
                            await ws.send_json({"type": "error", "message": str(exc)})
                        else:
                            result = await action
                            if data["type"] == "cancel_motion":
                                await ws.send_json(
                                    {"type": "cancel_result", "task_id": task_id, "result": result}
                                )
                finally:
                    writer.cancel()
        finally:
            self.clients.pop(ws, None)
        return ws

    async def run(self) -> None:
        runner = web.AppRunner(self.app)
        await runner.setup()
        try:
            await web.TCPSite(runner, self.host, self.port).start()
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
        for ws, (queue, transport) in tuple(self.clients.items()):
            if queue.full():
                del self.clients[ws]
                transport.abort()
            else:
                queue.put_nowait(event)
