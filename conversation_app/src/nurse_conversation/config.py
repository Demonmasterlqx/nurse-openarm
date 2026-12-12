"""Process configuration from .env and the command line."""

import argparse
import os
import socket
from dataclasses import dataclass, field
from pathlib import Path
from urllib.parse import parse_qs, urlencode, urlsplit

from dotenv import dotenv_values

QWEN_GESTURES = {"wave", "salute", "hug", "move_arm", "dance", "perform_taiji"}


def workspace_endpoint(env):
    key = env("QWEN_API_KEY") or env("DASHSCOPE_API_KEY", "")
    url = env("QWEN_WS_URL")
    model = env("QWEN_MODEL") or "qwen-audio-3.1-realtime-flash"
    if not url:
        workspace = env("QWEN_WORKSPACE_ID") or env("DASHSCOPE_WORKSPACE_ID", "")
        region = env("QWEN_REGION") or "cn-beijing"
        if not workspace or not workspace.isascii() or not all(
            char.isalnum() or char == "-" for char in workspace
        ):
            raise ValueError("qwen requires QWEN_WORKSPACE_ID or QWEN_WS_URL")
        if region not in {"cn-beijing", "ap-southeast-1"}:
            raise ValueError("unsupported QWEN_REGION")
        query = urlencode({"model": model})
        url = f"wss://{workspace}.{region}.maas.aliyuncs.com/api-ws/v1/realtime?{query}"
    parts = urlsplit(url)
    loopback = parts.hostname in {"localhost", "127.0.0.1", "::1"} and not key
    secure = parts.scheme == "wss" and (parts.hostname or "").endswith(".maas.aliyuncs.com")
    if parts.username is not None or parts.fragment or not (secure or loopback and parts.scheme == "ws"):
        raise ValueError("invalid QWEN_WS_URL: expected a secure workspace endpoint")
    if not loopback and not key:
        raise ValueError("qwen requires QWEN_API_KEY or DASHSCOPE_API_KEY")
    return url, key, model


@dataclass(frozen=True)
class QwenSettings:
    url: str = field(repr=False)
    key: str = field(repr=False)
    omni: bool
    voice: str
    vad: str
    reconnects: int
    transport: str
    gestures: frozenset[str]
    explicit_fallback: bool
    vision: bool

    @classmethod
    def load(cls, env):
        url, key, model = workspace_endpoint(env)
        parts = urlsplit(url)
        model = parse_qs(parts.query).get("model", [model])[0]
        omni = "omni" in model.lower()
        vad = env("QWEN_VAD") or ("semantic_vad_ec" if omni else "server_vad")
        transport = env("QWEN_AUDIO_TRANSPORT") or "portaudio"
        modes = (
            {"semantic_vad_ec", "semantic_vad", "server_vad"}
            if omni else {"server_vad", "smart_turn_v2"}
        )
        if vad not in modes:
            raise ValueError("unsupported QWEN_VAD for the selected Qwen model")
        if transport not in {"pulse_native", "portaudio"}:
            raise ValueError("unsupported QWEN_AUDIO_TRANSPORT")
        gestures = QWEN_GESTURES.copy() if env("QWEN_ACTIONS_ENABLED", "1") == "1" else set()
        if names := env("QWEN_ACTION_ALLOWLIST", "").strip():
            gestures.intersection_update(name.strip() for name in names.split(","))
        return cls(
            url=url,
            key=key,
            omni=omni,
            voice=env("QWEN_VOICE") or ("Tina" if omni else "longanlingxin_v3.1"),
            vad=vad,
            reconnects=min(5, max(0, int(env("QWEN_RECONNECTS") or "3"))),
            transport=transport,
            gestures=frozenset(gestures),
            explicit_fallback=env("QWEN_EXPLICIT_COMMANDS_ENABLED", "1") == "1",
            vision=env("QWEN_VISION_ENABLED", "1") == "1",
        )


@dataclass(frozen=True)
class Config:
    backend: str
    qwen: QwenSettings | None
    realtime_ws_url: str = field(repr=False)
    realtime_api_key: str = field(repr=False)
    realtime_model: str
    chat_base_url: str = field(repr=False)
    chat_api_key: str = field(repr=False)
    chat_model: str
    chat_temperature: float | None
    tencent_app_id: str = field(repr=False)
    tencent_secret_id: str = field(repr=False)
    tencent_secret_key: str = field(repr=False)
    tencent_asr_engine: str
    interrupt_mode: str
    vision_workspace: tuple[str, str] | None = field(repr=False)
    camera_topic: str
    memory_path: Path
    dialogue_log_dir: Path
    caregiver_webhook_url: str = field(repr=False)
    caregiver_webhook_token: str = field(repr=False)
    robot_name: str
    profiles_dir: Path
    profile: str
    text_mode: bool  # stdin instead of microphone/speaker
    audio_input_device: str
    audio_output_device: str
    ui: bool
    ui_host: str
    ui_port: int
    ui_origins: tuple[str, ...]
    ui_sensor_source_label: str


def load_config(argv: list[str] | None = None) -> Config:
    """Read process configuration before opening ROS, audio or network resources."""
    parser = argparse.ArgumentParser(description="OpenArm nursing assistant")
    backends = ("qwen", "pipeline", "realtime", "chat", "scripted")
    parser.add_argument(
        "--backend", choices=backends,
        help="Qwen (default) or DeepSeek/Tencent pipeline, chat or realtime with --text, or scripted text commands",
    )
    parser.add_argument("--profile", help="assistant profile (pipeline has its own default)")
    parser.add_argument("--text", action="store_true", help="use stdin and Web UI without audio")
    parser.add_argument("--no-ui", action="store_true", help="disable the Web UI")
    parser.add_argument("--ui-port", type=int, help="Web UI port (default: 7860)")
    args = parser.parse_args(argv)
    settings = dotenv_values(Path.cwd() / ".env")

    def env(name, default=None):
        return os.environ.get(name, settings.get(name, default))

    backend = args.backend or env("NURSE_BACKEND", "qwen")
    if backend not in backends:
        raise ValueError(f"unknown backend {backend}")
    if backend in {"chat", "realtime"} and not args.text:
        raise ValueError(f"{backend} requires --text")
    qwen = QwenSettings.load(env) if backend == "qwen" else None
    pipeline = backend == "pipeline"
    profile = (env("PIPELINE_PROFILE") or "pipeline") if pipeline else env("NURSE_PROFILE", "nurse")
    workspace = None
    if backend in {"pipeline", "chat"} and env("QWEN_VISION_ENABLED", "1") == "1":
        try:
            url, key, _ = workspace_endpoint(env)
        except ValueError:
            pass  # Vision is optional. Speech and text need no workspace credentials.
        else:
            if key:
                workspace = (urlsplit(url).hostname, key)
    pulse = qwen and qwen.transport == "pulse_native"
    config = Config(
        backend=backend,
        qwen=qwen,
        realtime_ws_url=env("REALTIME_WS_URL", ""),
        realtime_api_key=env("REALTIME_API_KEY", ""),
        realtime_model=env("REALTIME_MODEL", ""),
        chat_base_url=env("CHAT_BASE_URL", ""),
        chat_api_key=env("CHAT_API_KEY", ""),
        chat_model=env("CHAT_MODEL", ""),
        chat_temperature=float(value) if (value := env("CHAT_TEMPERATURE")) else None,
        tencent_app_id=env("TENCENT_APP_ID", ""),
        tencent_secret_id=env("TENCENT_SECRET_ID", ""),
        tencent_secret_key=env("TENCENT_SECRET_KEY", ""),
        tencent_asr_engine=env("TENCENT_ASR_ENGINE") or "16k_zh_en_2.0",
        interrupt_mode=env("INTERRUPT_MODE") or "shadow",
        vision_workspace=workspace,
        camera_topic=env("CAMERA_TOPIC", "/head_camera/color/image_raw/compressed"),
        memory_path=Path(
            env("MEMORY_PATH") or "~/.local/share/nurse_conversation/memory.json"
        ).expanduser(),
        dialogue_log_dir=Path(env("DIALOGUE_LOG_DIR") or (
            Path(env("XDG_STATE_HOME") or "~/.local/state") / "nurse_conversation" / "dialogue"
        )).expanduser(),
        caregiver_webhook_url=env("CAREGIVER_WEBHOOK_URL", ""),
        caregiver_webhook_token=env("CAREGIVER_WEBHOOK_TOKEN", ""),
        robot_name=env("ROBOT_NAME") or socket.gethostname(),
        profiles_dir=Path(__file__).with_name("profiles"),
        profile=args.profile or profile,
        text_mode=args.text or backend == "scripted",
        audio_input_device=env("AUDIO_INPUT_DEVICE") or (env("QWEN_INPUT_SOURCE", "") if pulse else ""),
        audio_output_device=env("AUDIO_OUTPUT_DEVICE") or (env("QWEN_OUTPUT_SINK", "") if pulse else ""),
        ui=not args.no_ui,
        ui_host=env("UI_HOST", "0.0.0.0"),
        ui_port=args.ui_port if args.ui_port is not None else int(env("UI_PORT", "7860")),
        ui_origins=tuple(o.strip() for o in env("UI_ALLOWED_ORIGINS", "").split(",") if o.strip()),
        ui_sensor_source_label=(env("UI_SENSOR_SOURCE_LABEL") or "").strip(),
    )
    for origin in config.ui_origins:
        parts = urlsplit(origin)
        if (
            parts.scheme not in {"http", "https"}
            or not parts.hostname
            or origin != f"{parts.scheme}://{parts.netloc}"
            or parts.username is not None
        ):
            raise ValueError("UI_ALLOWED_ORIGINS requires HTTP(S) origins without a path")
    required = {
        "realtime": ("REALTIME_WS_URL",),
        "chat": ("CHAT_BASE_URL", "CHAT_MODEL"),
        "qwen": (),
        "scripted": (),
    }
    required["pipeline"] = required["chat"]
    if pipeline and not args.text:
        required["pipeline"] += ("TENCENT_APP_ID", "TENCENT_SECRET_ID", "TENCENT_SECRET_KEY")
        if config.interrupt_mode not in {"rules", "shadow", "active"}:
            raise ValueError("invalid INTERRUPT_MODE")
        if config.tencent_asr_engine not in {"16k_zh_en_2.0", "16k_yue", "16k_en", "16k_zh"}:
            raise ValueError("unsupported TENCENT_ASR_ENGINE")
    for key in required[config.backend]:
        if not getattr(config, key.lower()):
            raise ValueError(f"{config.backend} requires {key}")
    for name, url, secret, scheme in (
        ("REALTIME_WS_URL", config.realtime_ws_url, config.realtime_api_key, "wss"),
        ("CHAT_BASE_URL", config.chat_base_url, config.chat_api_key, "https"),
        (
            "CAREGIVER_WEBHOOK_URL",
            config.caregiver_webhook_url,
            config.caregiver_webhook_token,
            "https",
        ),
    ):
        if secret and url:
            endpoint = urlsplit(url)
            if endpoint.scheme != scheme and endpoint.hostname not in {
                "localhost",
                "127.0.0.1",
                "::1",
            }:
                raise ValueError(f"remote {name} with credentials requires {scheme}://")
    return config
