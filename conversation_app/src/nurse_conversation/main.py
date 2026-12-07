"""Entry point. The only module that imports both the core and the adapters."""

import asyncio
import logging
import os
import stat
import sys
from contextlib import AsyncExitStack
from dataclasses import replace
from typing import TYPE_CHECKING, cast

from .assistance import AssistanceDesk
from .captures import CaptureLog
from .config import Config, load_config
from .conversation_handler import ConversationHandler
from .event_bus import EventBus
from .events import ResponseError, RobotStateChanged, ToolCallFinished, TranscriptDelta
from .memory.json_store import JsonMemory, facts_section
from .ports import CARE_MOTIONS, SKILLS, ConversationBackend, SessionConfig
from .profile import load_profile
from .speech import SpeechPlayback
from .task_manager import TaskManager
from .tools.core import ToolContext
from .tools.registry import ToolRegistry


if TYPE_CHECKING:
    from .backends.pipeline import PipelineBackend


def make_backend(config: Config) -> ConversationBackend:
    if config.backend == "realtime":
        from .backends.realtime import RealtimeBackend

        return RealtimeBackend(
            config.realtime_ws_url, config.realtime_api_key, config.realtime_model
        )
    if config.backend in {"chat", "pipeline"}:
        from .backends.chat import ChatBackend, ChatSession

        chat_args = (
            config.chat_base_url,
            config.chat_api_key,
            config.chat_model,
            config.chat_temperature,
        )
        if config.backend == "chat":
            return ChatBackend(*chat_args)
        from .backends.pipeline import PipelineBackend
        from .backends.tencent_asr import TencentAsrStream

        credentials = (config.tencent_app_id, config.tencent_secret_id, config.tencent_secret_key)
        return PipelineBackend(
            TencentAsrStream(*credentials), ChatSession(*chat_args)
        )
    from .backends.scripted import ScriptedBackend

    return ScriptedBackend()


async def run(config: Config) -> None:
    profile = load_profile(config.profiles_dir, config.profile)
    if config.backend != "pipeline" or config.text_mode:
        profile = replace(profile, tools=[name for name in profile.tools if name != "speak"])
    for tool, value, key in (
        ("camera", config.camera_device, "CAMERA_DEVICE"),
        ("call_caregiver", config.caregiver_webhook_url, "CAREGIVER_WEBHOOK_URL"),
    ):
        if tool in profile.tools and not value:
            raise ValueError(f"profile {profile.name}: {tool} requires {key}")
    memory = JsonMemory(config.memory_path)
    from .camera.v4l2 import V4l2Camera
    from .caregiver.webhook import WebhookCaregiver
    from .robot.care_player import CarePlayer
    from .robot.motion_client import SKILL_ACTION, MotionClient
    from .robot.ros import RosBridge
    from .robot.state_client import StateClient
    from .ui.server import UiServer

    async with AsyncExitStack() as resources:
        ros = RosBridge(asyncio.get_running_loop())
        resources.callback(ros.shutdown)
        enable_skills = bool({"move_arm", "gripper"}.intersection(profile.tools))
        state = StateClient(ros, enable_skills)
        care = CarePlayer(state)
        resources.push_async_callback(care.close)
        motion_ports = dict.fromkeys(CARE_MOTIONS, care)
        if enable_skills:
            motion_ports.update(dict.fromkeys(SKILLS, MotionClient(ros, *SKILL_ACTION)))
        registry = ToolRegistry(profile.tools)
        session = SessionConfig(
            "\n\n".join(filter(None, (profile.instructions, facts_section(memory.facts())))),
            registry.schemas(),
            profile.voice,
            profile.greeting,
            audio=not config.text_mode,
        )
        bus = EventBus()
        state.on_change(
            lambda s: bus.publish(RobotStateChanged(s.state, s.motion))
        )
        backend = make_backend(config)
        resources.push_async_callback(backend.close)
        tasks = TaskManager(motion_ports, bus, profile.speed_scale, backend.inject)
        captures = CaptureLog()
        camera = (
            V4l2Camera(config.camera_device, *config.camera_size) if config.camera_device else None
        )
        assistance = None
        if config.caregiver_webhook_url:
            caregiver = WebhookCaregiver(
                config.caregiver_webhook_url, config.caregiver_webhook_token, config.robot_name
            )
            resources.push_async_callback(caregiver.close)
            assistance = AssistanceDesk(caregiver, bus, backend.inject)
        ctx = ToolContext(
            tasks, state, bus, camera, captures, backend.attach_image, memory, assistance
        )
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
        if "speak" in profile.tools:
            from .backends.tencent_tts import TencentTts

            tts = TencentTts(config.tencent_app_id, config.tencent_secret_id, config.tencent_secret_key)
            ctx.speech = SpeechPlayback(tts.speak, audio, bus)
            cast("PipelineBackend", backend).bind_playback(
                ctx.speech, profile.wake_words, config.interrupt_mode
            )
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
                    memory,
                    captures,
                    assistance,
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
    logging.basicConfig()
    logging.getLogger("nurse_conversation.interruption").setLevel(logging.INFO)
    try:
        asyncio.run(run(load_config()))
    except KeyboardInterrupt:
        pass
