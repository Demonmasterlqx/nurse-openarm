"""Process configuration from .env and the command line."""

import argparse
import os
from dataclasses import dataclass
from pathlib import Path

from dotenv import load_dotenv


@dataclass(frozen=True)
class Config:
    backend: str  # "realtime" | "pipeline" | "scripted"
    realtime_ws_url: str
    realtime_api_key: str
    realtime_model: str
    pipeline_asr_url: str
    pipeline_llm_url: str
    pipeline_tts_url: str
    profiles_dir: Path
    profile: str
    text_mode: bool  # stdin instead of microphone/speaker
    audio_input_device: str
    audio_output_device: str
    local_vad: bool
    camera: bool
    ui: bool
    ui_host: str
    ui_port: int


def load_config(argv: list[str] | None = None) -> Config:
    """Load `.env` from the current directory (python-dotenv), then apply CLI flags.

    Environment variables (see .env.example):
      NURSE_BACKEND, REALTIME_WS_URL, REALTIME_API_KEY, REALTIME_MODEL,
      PIPELINE_ASR_URL, PIPELINE_LLM_URL, PIPELINE_TTS_URL,
      NURSE_PROFILE, AUDIO_INPUT_DEVICE, AUDIO_OUTPUT_DEVICE,
      LOCAL_VAD_ENABLED, CAMERA_ENABLED, UI_HOST, UI_PORT
    CLI flags override them:
      --backend {realtime,pipeline,scripted}  --profile NAME  --text
      --no-ui  --ui-port N
    profiles_dir is `<conversation_app>/profiles`. Raise ValueError when the
    chosen backend is missing its URLs.
    """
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
    config = Config(
        backend=args.backend,
        realtime_ws_url=env("REALTIME_WS_URL", ""),
        realtime_api_key=env("REALTIME_API_KEY", ""),
        realtime_model=env("REALTIME_MODEL", ""),
        pipeline_asr_url=env("PIPELINE_ASR_URL", ""),
        pipeline_llm_url=env("PIPELINE_LLM_URL", ""),
        pipeline_tts_url=env("PIPELINE_TTS_URL", ""),
        profiles_dir=Path(__file__).resolve().parents[2] / "profiles",
        profile=args.profile,
        text_mode=args.text,
        audio_input_device=env("AUDIO_INPUT_DEVICE", ""),
        audio_output_device=env("AUDIO_OUTPUT_DEVICE", ""),
        local_vad=env("LOCAL_VAD_ENABLED", "true").lower() == "true",
        camera=env("CAMERA_ENABLED", "false").lower() == "true",
        ui=not args.no_ui,
        ui_host=env("UI_HOST", "0.0.0.0"),
        ui_port=args.ui_port,
    )
    if args.backend == "realtime" and not config.realtime_ws_url:
        raise ValueError("REALTIME_WS_URL is required")
    if args.backend == "pipeline" and not all(
        (config.pipeline_asr_url, config.pipeline_llm_url, config.pipeline_tts_url)
    ):
        raise ValueError("pipeline requires ASR, LLM and TTS URLs")
    return config
