"""Entry point. The only module that imports both the core and the adapters."""

import asyncio
import logging
import os
import stat
import sys
from contextlib import AsyncExitStack
from dataclasses import replace

from . import speech_gestures
from .assistance import AssistanceDesk
from .captures import CaptureLog
from .config import QWEN_GESTURES, Config, load_config
from .conversation_handler import ConversationHandler
from .diagnostics import OperatorLog
from .dialogue_log import DialogueLog
from .event_bus import EventBus
from .events import RobotStateChanged
from .memory.json_store import JsonMemory, facts_section
from .ports import CARE_MOTIONS, DANCES, SKILLS, TAIJI_NUMBER, ConversationBackend
from .profile import load_profile, make_session
from .task_manager import TaskManager
from .tools.core import ToolContext
from .tools.registry import ToolRegistry


def make_backend(config: Config) -> ConversationBackend:
    if config.backend == "qwen":
        from .backends.qwen import QwenBackend

        return QwenBackend(config.qwen, config.audio_input_device, config.audio_output_device)
    if config.backend == "realtime":
        from .backends.realtime import RealtimeBackend

        return RealtimeBackend(
            config.realtime_ws_url, config.realtime_api_key, config.realtime_model
        )
    if config.backend in {"chat", "pipeline"}:
        from .backends.chat import ChatBackend, ChatSession

        chat = (config.chat_base_url, config.chat_api_key, config.chat_model, config.chat_temperature)
        if config.backend == "pipeline":
            from .backends.pipeline import PipelineBackend

            asr = None
            if not config.text_mode:
                from .backends.tencent_asr import TencentAsrStream

                asr = TencentAsrStream(
                    config.tencent_app_id, config.tencent_secret_id, config.tencent_secret_key,
                    config.tencent_asr_engine,
                )
            backend = PipelineBackend(asr, ChatSession(*chat))
        else:
            backend = ChatBackend(*chat)
        backend.vision_workspace = config.vision_workspace
        return backend
    from .backends.scripted import ScriptedBackend

    return ScriptedBackend()


def enabled_profile(config: Config):
    profile = load_profile(config.profiles_dir, config.profile)
    tools = [name for name in profile.tools if name != "speak"]
    if config.backend == "pipeline" and not config.text_mode:
        tools.append("speak")
    if config.qwen:
        unavailable = QWEN_GESTURES - config.qwen.gestures
        if not config.qwen.vision:
            unavailable.add("camera")
        tools = [name for name in tools if name not in unavailable]
    for tool, value, key in (
        ("camera", config.camera_topic, "CAMERA_TOPIC"),
        ("call_caregiver", config.caregiver_webhook_url, "CAREGIVER_WEBHOOK_URL"),
    ):
        if tool in tools and not value:
            raise ValueError(f"profile {profile.name}: {tool} requires {key}")
    return replace(profile, tools=tools)


async def run(config: Config) -> None:
    profile = enabled_profile(config)
    memory = JsonMemory(config.memory_path)
    from .caregiver.webhook import WebhookCaregiver
    from .robot.camera_client import CameraClient
    from .robot.care_player import CarePlayer
    from .robot.face_client import FaceClient
    from .robot.motion_client import SKILL_ACTION, MotionClient
    from .robot.ros import RosBridge
    from .robot.state_client import StateClient
    from .ui.server import UiServer

    async with AsyncExitStack() as resources:
        dialogue = await resources.enter_async_context(DialogueLog(config, profile))
        ros = RosBridge(asyncio.get_running_loop())
        resources.callback(ros.shutdown)
        enable_skills = "move_arm" in profile.tools
        state = StateClient(ros, enable_skills)
        care = CarePlayer(state)
        resources.push_async_callback(care.close)
        motion_ports = dict.fromkeys(CARE_MOTIONS, care)
        if "dance" in profile.tools:
            motion_ports.update({f"dance_{number}": care for number in DANCES})
        elif "perform_taiji" in profile.tools:
            motion_ports[f"dance_{TAIJI_NUMBER}"] = care
        if enable_skills:
            skills = MotionClient(ros, *SKILL_ACTION, required=profile.name != "pipeline")
            motion_ports.update(dict.fromkeys(SKILLS, skills))
        registry = ToolRegistry(profile.tools)
        session = make_session(profile, registry.schemas(), facts_section(memory.facts()), not config.text_mode)
        bus = EventBus()
        bus.add_listener(OperatorLog(config))
        bus.add_listener(dialogue)
        state.on_change(
            lambda s: bus.publish(RobotStateChanged(s.state, s.motion))
        )
        backend = make_backend(config)
        resources.push_async_callback(backend.close)
        tasks = TaskManager(motion_ports, bus, profile.speed_scale, backend.inject, state)
        captures = CaptureLog()
        enable_camera = "camera" in profile.tools
        camera = None
        if config.ui or enable_camera:
            camera = CameraClient(ros, config.camera_topic, overview=True)
        face = FaceClient(ros) if "set_face_expression" in profile.tools else None
        assistance = None
        if config.caregiver_webhook_url:
            caregiver = WebhookCaregiver(
                config.caregiver_webhook_url, config.caregiver_webhook_token, config.robot_name
            )
            resources.push_async_callback(caregiver.close)
            assistance = AssistanceDesk(caregiver, bus, backend.inject)
        audio = speech = None
        if "speak" in profile.tools:
            from .audio.stream import AudioStream
            from .backends.tencent_tts import TencentTts
            from .speech import SpeechPlayback

            audio = AudioStream(config.audio_input_device, config.audio_output_device, bus, local_vad=True)
            resources.push_async_callback(audio.close)
            tts = TencentTts(config.tencent_app_id, config.tencent_secret_id, config.tencent_secret_key)
            speech = SpeechPlayback(tts.speak, audio, bus)
            backend.bind_playback(speech, ["护士", "护理助手", "助手", "机器人", "nurse", "assistant"], config.interrupt_mode)
        ctx = ToolContext(
            tasks, state, bus, camera if enable_camera else None,
            captures, backend.attach_image, memory, assistance,
            face=face, speech=speech,
        )
        if speech_gestures.enabled(config):
            tasks.gestures = speech_gestures.SpeechGestures(tasks, care, audio or backend)
            care.watch_speech(ros, tasks.gestures.interrupt, profile.speed_scale)
        resources.push_async_callback(tasks.close)
        handler = ConversationHandler(backend, registry, ctx, bus, session, audio)
        async with asyncio.TaskGroup() as group:
            workers = []
            if config.ui:
                from .robot.drive import DriveControl

                drive = DriveControl(ros, bus)
                resources.push_async_callback(drive.close)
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
                    drive=drive,
                    log_stats=dialogue.writer.snapshot,
                    sensor_frame=camera.frame,
                    sensor_wait=camera.wait_for_frame,
                    sensor_source_label=config.ui_sensor_source_label,
                )
                workers.append(group.create_task(ui.run()))
            if config.text_mode:
                workers.append(group.create_task(read_stdin(handler)))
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


def main() -> None:
    logging.basicConfig(format="%(message)s")
    logging.getLogger("nurse_conversation").setLevel(logging.INFO)
    logging.getLogger("nurse_conversation.backends.tencent_sdk").setLevel(logging.WARNING)
    try:
        asyncio.run(run(load_config()))
    except KeyboardInterrupt:
        pass
