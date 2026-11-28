"""Process configuration from .env and the command line."""

import argparse
import os
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import urlsplit

from dotenv import load_dotenv


@dataclass(frozen=True)
class Config:
    backend: str  # realtime | scripted
    realtime_ws_url: str
    realtime_api_key: str
    realtime_model: str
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
    backends = ("realtime", "pipeline", "scripted")
    parser.add_argument("--backend", choices=backends, default=env("NURSE_BACKEND", "scripted"))
    parser.add_argument("--profile", default=env("NURSE_PROFILE", "nurse"))
    parser.add_argument("--text", action="store_true")
    parser.add_argument("--no-ui", action="store_true")
    parser.add_argument("--ui-port", type=int, default=env("UI_PORT", "7860"))
    args = parser.parse_args(argv)
    if args.backend not in backends:
        raise ValueError(f"unknown backend {args.backend}")
    if args.backend == "pipeline":
        raise ValueError("pipeline 尚未实现")
    config = Config(
        backend=args.backend,
        realtime_ws_url=env("REALTIME_WS_URL", ""),
        realtime_api_key=env("REALTIME_API_KEY", ""),
        realtime_model=env("REALTIME_MODEL", ""),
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
    for origin in config.ui_origins:
        parts = urlsplit(origin)
        if (
            parts.scheme not in {"http", "https"}
            or not parts.hostname
            or origin != f"{parts.scheme}://{parts.netloc}"
            or parts.username is not None
        ):
            raise ValueError("UI_ALLOWED_ORIGINS requires HTTP(S) origins without a path")
    if args.backend == "realtime" and not config.realtime_ws_url:
        raise ValueError("REALTIME_WS_URL is required")
    if args.backend == "realtime" and config.realtime_api_key:
        endpoint = urlsplit(config.realtime_ws_url)
        if endpoint.scheme != "wss" and endpoint.hostname not in {"localhost", "127.0.0.1", "::1"}:
            raise ValueError("remote REALTIME_WS_URL with an API key requires wss://")
    return config
