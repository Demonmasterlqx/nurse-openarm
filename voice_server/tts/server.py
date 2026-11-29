import json
import logging
import os
import re
from contextlib import asynccontextmanager
from itertools import chain
from pathlib import Path
from typing import Literal

import anyio
import numpy as np
import openvino as ov
from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import StreamingResponse
from misaki.zh import ZHG2P
from pydantic import BaseModel


class Speech(BaseModel):
    model: Literal["kokoro"]
    voice: Literal["zf_xiaobei"]
    input: str
    response_format: Literal["pcm"]


def load_model(release: Path, device: str):
    if device == "CPU":
        filename = "model.onnx"
        options = {
            "INFERENCE_NUM_THREADS": int(os.environ["OMP_NUM_THREADS"]),
            "ENABLE_CPU_PINNING": False,
        }
    elif device == "GPU":
        filename = "model-gpu.onnx"
        options = {
            "COMPILATION_NUM_THREADS": 2,
            "CACHE_DIR": str(release / "cache/ov2026"),
        }
    else:
        raise ValueError(f"unknown TTS_DEVICE {device}")

    core = ov.Core()
    model = core.compile_model(
        core.read_model(release / filename),
        device,
        {
            "NUM_STREAMS": "1",
            "INFERENCE_PRECISION_HINT": ov.Type.f32,
            **options,
        },
    )
    logging.getLogger("uvicorn.error").info(
        "%s using OpenVINO %s", filename, model.get_property("EXECUTION_DEVICES")
    )
    return model


def create_app() -> FastAPI:
    release = (Path.home() / "voice_data/tts/current").resolve(strict=True)
    device = os.environ["TTS_DEVICE"]
    infer = load_model(release, device)
    vocab = json.loads((release / "tokenizer.json").read_text())["model"]["vocab"]
    styles = np.fromfile(release / "zf_xiaobei.bin", dtype="<f4").reshape(-1, 1, 256)
    g2p = ZHG2P()

    @asynccontextmanager
    async def lifespan(app):
        # SpeechSynth can submit several sentences while the first one is playing.
        anyio.to_thread.current_default_thread_limiter().total_tokens = 1
        yield

    app = FastAPI(lifespan=lifespan)

    @app.get("/v1/audio/voices")
    def voices():
        return {"voices": [{"id": "zf_xiaobei", "name": "zf_xiaobei"}]}

    def pcm(tokens):
        audio = infer(
            {
                "input_ids": np.array([[0, *tokens, 0]], dtype=np.int64),
                "style": styles[len(tokens) - 1],
                "speed": np.ones(1, dtype=np.float32),
            }
        )[0]
        return (audio.clip(-1, 1) * 32767).round().astype("<i2").tobytes()

    def token_chunks(text):
        for clause in re.finditer(r"[^，。！？；、!?;\n]+[，。！？；、!?;]*", text):
            phonemes, _ = g2p(clause[0])
            tokens = [vocab[ch] for ch in phonemes if ch in vocab]
            for i in range(0, len(tokens), 510):
                yield tokens[i : i + 510]

    if device == "CPU":
        # Initialize jieba and the first infer request before accepting traffic.
        pcm(next(token_chunks("请，")))

    @app.post("/v1/audio/speech")
    def speech(body: Speech, request: Request):
        chunks = token_chunks(body.input)
        first = next(chunks, None)
        if first is None:
            raise HTTPException(422, "input contains no pronounceable text")

        def stream():
            for tokens in chain((first,), chunks):
                # This iterator holds the sole worker token, including during G2P.
                if anyio.from_thread.run(request.is_disconnected):
                    return
                yield pcm(tokens)

        return StreamingResponse(stream(), media_type="audio/pcm")

    return app
