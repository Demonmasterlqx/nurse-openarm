"""Entry point. The only module that imports both the core and the adapters."""

import asyncio
import os
import stat
import sys
from contextlib import AsyncExitStack

from .config import Config, load_config
from .conversation_handler import ConversationHandler
from .event_bus import EventBus
from .events import ResponseError, RobotStateChanged, ToolCallFinished, TranscriptDelta
from .ports import ConversationBackend, SessionConfig
from .profile import load_profile
from .task_manager import TaskManager
from .tools.core import ToolContext
from .tools.registry import ToolRegistry


def make_backend(config: Config) -> ConversationBackend:
    if config.backend == "realtime":
        from .backends.realtime import RealtimeBackend

        return RealtimeBackend(
            config.realtime_ws_url, config.realtime_api_key, config.realtime_model
        )
    from .backends.scripted import ScriptedBackend

    return ScriptedBackend()


async def run(config: Config) -> None:
    from .robot.motion_client import MotionClient
    from .robot.ros import RosBridge
    from .robot.state_client import StateClient
    from .ui.server import UiServer

    async with AsyncExitStack() as resources:
        ros = RosBridge(asyncio.get_running_loop())
        resources.callback(ros.shutdown)
        motion, state = MotionClient(ros), StateClient(ros)
        profile = load_profile(config.profiles_dir, config.profile)
        registry = ToolRegistry(profile.tools)
        session = SessionConfig(
            profile.instructions, registry.schemas(), profile.voice, profile.greeting
        )
        bus = EventBus()
        state.on_change(
            lambda s: bus.publish(RobotStateChanged(s.state, s.motion, s.control_owner))
        )
        backend = make_backend(config)
        resources.push_async_callback(backend.close)
        tasks = TaskManager(motion, bus, profile.speed_scale, backend.inject)
        ctx = ToolContext(tasks, state)
        resources.push_async_callback(tasks.close)
        audio = None
        if not config.text_mode:
            from .audio.stream import AudioStream

            audio = AudioStream(
                config.audio_input_device,
                config.audio_output_device,
                bus,
                config.local_vad,
            )
            resources.push_async_callback(audio.close)
        handler = ConversationHandler(backend, audio, registry, ctx, bus, session)
        async with asyncio.TaskGroup() as group:
            workers = []
            if config.ui:
                ui = UiServer(
                    config.ui_host,
                    config.ui_port,
                    bus,
                    handler,
                    tasks,
                    state,
                    profile,
                    config.backend,
                    config.text_mode,
                    config.ui_origins,
                )
                workers.append(group.create_task(ui.run()))
            if config.text_mode:
                workers.append(group.create_task(read_stdin(handler)))
                workers.append(group.create_task(print_events(bus)))
            try:
                await handler.run()
            finally:
                for worker in workers:
                    worker.cancel()


async def read_stdin(handler):
    if not sys.stdin.isatty() and not stat.S_ISFIFO(os.fstat(sys.stdin.fileno()).st_mode):
        for line in sys.stdin:
            if text := line.strip():
                await handler.send_text(text)
        return
    loop = asyncio.get_running_loop()
    reader = asyncio.StreamReader()
    transport, _ = await loop.connect_read_pipe(
        lambda: asyncio.StreamReaderProtocol(reader), sys.stdin
    )
    try:
        while line := await reader.readline():
            if text := line.decode().strip():
                await handler.send_text(text)
    finally:
        transport.close()


async def print_events(bus):
    queue = bus.subscribe()
    try:
        while True:
            event = await queue.get()
            if isinstance(event, TranscriptDelta) and event.final and event.role != "user":
                print(event.text, flush=True)
            elif isinstance(event, ResponseError):
                print(event.message, file=sys.stderr, flush=True)
            elif isinstance(event, ToolCallFinished):
                print(f"{event.name}: {event.result}", flush=True)
    finally:
        bus.unsubscribe(queue)


def main() -> None:
    try:
        asyncio.run(run(load_config()))
    except KeyboardInterrupt:
        pass
