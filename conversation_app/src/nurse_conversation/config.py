"""Process configuration from .env and the command line."""

import argparse
import os
import re
import socket
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import urlsplit

from dotenv import load_dotenv


@dataclass(frozen=True)
class Config:
    backend: str
    realtime_ws_url: str
    realtime_api_key: str
    realtime_model: str
    chat_base_url: str
    chat_api_key: str
    chat_model: str
    chat_temperature: float | None
    asr_ws_url: str
    tts_base_url: str
    tts_api_key: str
    tts_model: str
    tts_voice: str
    tts_sample_rate: int
    camera_device: str
    camera_size: tuple[int, int]
    memory_path: Path
    caregiver_webhook_url: str
    caregiver_webhook_token: str
    robot_name: str
    profiles_dir: Path
    profile: str
    text_mode: bool  # stdin instead of microphone/speaker
    audio_input_device: str
    audio_output_device: str
    local_vad: bool
    ui: bool
    ui_host: str
    ui_port: int
    ui_origins: tuple[str, ...]


def load_config(argv: list[str] | None = None) -> Config:
    """Read process configuration before opening ROS, audio or network resources."""
    load_dotenv(Path.cwd() / ".env")
    env = os.environ.get
    parser = argparse.ArgumentParser()
    backends = ("realtime", "chat", "pipeline", "scripted")
    parser.add_argument("--backend", choices=backends, default=env("NURSE_BACKEND", "scripted"))
    parser.add_argument("--profile", default=env("NURSE_PROFILE", "nurse"))
    parser.add_argument("--text", action="store_true")
    parser.add_argument("--no-ui", action="store_true")
    parser.add_argument("--ui-port", type=int, default=env("UI_PORT", "7860"))
    args = parser.parse_args(argv)
    if args.backend not in backends:
        raise ValueError(f"unknown backend {args.backend}")
    if args.backend == "chat" and not args.text:
        raise ValueError("chat requires --text")
    size = re.fullmatch(r"([1-9][0-9]*)x([1-9][0-9]*)", env("CAMERA_SIZE", "1280x720"))
    if not size:
        raise ValueError("CAMERA_SIZE requires WIDTHxHEIGHT")
    rate = env("TTS_SAMPLE_RATE", "24000")
    if not rate.isascii() or not rate.isdecimal() or int(rate) < 1:
        raise ValueError("TTS_SAMPLE_RATE must be a positive integer")
    config = Config(
        backend=args.backend,
        realtime_ws_url=env("REALTIME_WS_URL", ""),
        realtime_api_key=env("REALTIME_API_KEY", ""),
        realtime_model=env("REALTIME_MODEL", ""),
        chat_base_url=env("CHAT_BASE_URL", ""),
        chat_api_key=env("CHAT_API_KEY", ""),
        chat_model=env("CHAT_MODEL", ""),
        chat_temperature=float(value) if (value := env("CHAT_TEMPERATURE")) else None,
        asr_ws_url=env("ASR_WS_URL", ""),
        tts_base_url=env("TTS_BASE_URL", ""),
        tts_api_key=env("TTS_API_KEY", ""),
        tts_model=env("TTS_MODEL", ""),
        tts_voice=env("TTS_VOICE", ""),
        tts_sample_rate=int(rate),
        camera_device=env("CAMERA_DEVICE", ""),
        camera_size=tuple(map(int, size.groups())),
        memory_path=Path(
            env("MEMORY_PATH") or "~/.local/share/nurse_conversation/memory.json"
        ).expanduser(),
        caregiver_webhook_url=env("CAREGIVER_WEBHOOK_URL", ""),
        caregiver_webhook_token=env("CAREGIVER_WEBHOOK_TOKEN", ""),
        robot_name=env("ROBOT_NAME") or socket.gethostname(),
        profiles_dir=Path(__file__).with_name("profiles"),
        profile=args.profile,
        text_mode=args.text,
        audio_input_device=env("AUDIO_INPUT_DEVICE", ""),
        audio_output_device=env("AUDIO_OUTPUT_DEVICE", ""),
        local_vad=env("LOCAL_VAD_ENABLED", "true").lower() == "true",
        ui=not args.no_ui,
        ui_host=env("UI_HOST", "0.0.0.0"),
        ui_port=args.ui_port,
        ui_origins=tuple(o.strip() for o in env("UI_ALLOWED_ORIGINS", "").split(",") if o.strip()),
    )
    if config.backend == "pipeline" and not config.text_mode and not config.local_vad:
        raise ValueError("pipeline audio requires LOCAL_VAD_ENABLED=true")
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
        "pipeline": ("CHAT_BASE_URL", "CHAT_MODEL", "ASR_WS_URL", "TTS_BASE_URL", "TTS_MODEL"),
        "scripted": (),
    }
    for key in required[config.backend]:
        if not getattr(config, key.lower()):
            raise ValueError(f"{config.backend} requires {key}")
    for name, url, secret, scheme in (
        ("REALTIME_WS_URL", config.realtime_ws_url, config.realtime_api_key, "wss"),
        ("CHAT_BASE_URL", config.chat_base_url, config.chat_api_key, "https"),
        ("TTS_BASE_URL", config.tts_base_url, config.tts_api_key, "https"),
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
