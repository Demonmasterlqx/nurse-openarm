"""Web UI server.  Coupling: HTTP/WebSocket (aiohttp).

Backend half of the UI. The frontend in ui/static/ is written separately and
depends only on ui/PROTOCOL.md; do not edit files under static/.
"""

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


class UiServer:
    """Serves ui/static/ at `/` and the WebSocket at `/ws` (see PROTOCOL.md).

    On each WebSocket connection: send one `snapshot`, then forward every bus
    event as {"type": "event", "event": events.to_json(e)}. Handle client
    messages `text` -> handler.send_text(), `cancel_motion` ->
    tasks.cancel_current(announce=True). Keep the final transcript entries
    (up to 200) from bus events since startup for the snapshot. Unknown or malformed client messages get
    {"type": "error", "message": ...} and the connection stays open.
    """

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
    ) -> None:
        self.host, self.port = host, port
        self.handler, self.tasks, self.state = handler, tasks, state
        self.profile, self.text_mode = profile, text_mode
        self.backend = dict(name=backend_name, connected=False, detail="")
        self.transcript = deque(maxlen=200)
        self.bus = bus
        self.history = bus.subscribe()
        self.clients = {}
        static = Path(__file__).with_name("static")
        self.app = web.Application()

        async def index(request):
            return web.FileResponse(static / "index.html")

        self.app.router.add_get("/", index)
        self.app.router.add_get("/ws", self.websocket)
        self.app.router.add_static("/static/", static)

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
            robot=asdict(self.state.latest()),
            tasks=self.tasks.snapshot(),
            transcript=list(self.transcript),
        )

    async def websocket(self, request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        queue = asyncio.Queue()

        async def forward():
            while True:
                await ws.send_json({"type": "event", "event": events.to_json(await queue.get())})

        self.clients[ws] = queue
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
                                case {"type": "cancel_motion"}:
                                    action = self.tasks.cancel_current(announce=True)
                                case _:
                                    raise ValueError("unknown or malformed client message")
                        except ValueError as exc:
                            await ws.send_json({"type": "error", "message": str(exc)})
                        else:
                            await action
                finally:
                    writer.cancel()
        finally:
            del self.clients[ws]
        return ws

    async def run(self) -> None:
        runner = web.AppRunner(self.app)
        await runner.setup()
        try:
            await web.TCPSite(runner, self.host, self.port).start()
            while True:
                event = await self.history.get()
                if isinstance(event, events.BackendStatus):
                    self.backend.update(connected=event.connected, detail=event.detail)
                elif isinstance(event, events.TranscriptDelta) and event.final:
                    self.transcript.append(asdict(event))
                for queue in self.clients.values():
                    queue.put_nowait(event)
        finally:
            self.bus.unsubscribe(self.history)
            for ws in tuple(self.clients):
                await ws.close()
            await runner.cleanup()
