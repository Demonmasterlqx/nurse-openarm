"""Local FunASR 2pass server for the App's 16 kHz PCM stream."""

import argparse
import asyncio
from copy import copy
from functools import partial
import json
from pathlib import Path

from funasr_onnx import paraformer_bin, paraformer_online_bin, punc_bin, vad_bin
from funasr_onnx.utils.frontend import load_bytes
from funasr_onnx.utils.utils import OrtInferSession
import onnxruntime as ort
from websockets.asyncio.server import serve

STORE = Path.home() / "voice_data/stt"
NETWORKS = {
    "online": (paraformer_online_bin, paraformer_online_bin.Paraformer),
    "offline": (paraformer_bin, paraformer_bin.Paraformer),
    "vad": (vad_bin, vad_bin.Fsmn_vad_online),
    "punc": (punc_bin, punc_bin.CT_Transformer_VadRealtime),
}
BYTES_PER_MS = 32
VAD_BLOCK = 100 * BYTES_PER_MS


class Inference(OrtInferSession):
    """funasr_onnx's session interface with an explicit ORT execution provider."""

    def __init__(self, model_file, device_id, intra_op_num_threads):
        options = ort.SessionOptions()
        options.intra_op_num_threads = intra_op_num_threads
        options.inter_op_num_threads = 1
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        providers = ["CPUExecutionProvider"]
        if device_id == "GPU":
            options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_DISABLE_ALL
            providers.insert(0, ("OpenVINOExecutionProvider", {
                "device_type": "GPU", "cache_dir": str(STORE / "ov-cache"),
                "load_config": '{"GPU":{"NUM_STREAMS":"1","COMPILATION_NUM_THREADS":"1","INFERENCE_PRECISION_HINT":"f32"}}',
            }))
        self.session = ort.InferenceSession(model_file, options, providers=providers)
        if device_id == "GPU" and self.session.get_providers()[0] != "OpenVINOExecutionProvider":
            raise RuntimeError(f"OpenVINO GPU unavailable for {model_file}")
        self.session.disable_fallback()


def load_models(gpu):
    models = {}
    for name, (module, constructor) in NETWORKS.items():
        # The pinned FunASR constructors import this factory locally and expose only CPU/CUDA.
        module.OrtInferSession = Inference
        device = "GPU" if name in gpu else "CPU"
        print(f"Loading {name} on {device}", flush=True)
        models[name] = constructor(STORE / "models" / name, quantize=True, device_id=device,
                                   intra_op_num_threads=2)
    return models


async def recognize(ws, models):
    hello = json.loads(await ws.recv())
    if (hello["mode"], hello["audio_fs"], hello["wav_format"], hello["chunk_size"]) != (
        "2pass", 16000, "pcm", [5, 10, 5]
    ):
        await ws.close(1003, "expected 2pass, 16 kHz PCM16 and chunk_size [5,10,5]")
        return
    name = hello["wav_name"]
    chunk_bytes = hello["chunk_size"][1] * 60 * BYTES_PER_MS
    online = copy(models["online"])
    online.frontend = copy(online.frontend)
    online_cache, vad_cache = {}, {}
    waiting = bytearray()
    audio = bytearray()
    elapsed = 0
    cursor = None

    async def emit(mode, text):
        await ws.send(json.dumps({"mode": mode, "wav_name": name, "text": text}, ensure_ascii=False))

    async def finish(pcm):
        result = models["offline"](load_bytes(pcm))
        if result:
            text, _ = result[0]["preds"]
            if text:
                text, _, _ = models["punc"](text, {"cache": []})
                await emit("2pass-offline", text)

    async for packet in ws:
        if isinstance(packet, str):
            control = json.loads(packet)
            if control["is_speaking"]:
                name = control["wav_name"]
            else:
                if cursor is not None:
                    await finish(audio + waiting)
                waiting.clear()
                audio.clear()
                vad_cache.clear()
                elapsed, cursor = 0, None
            continue

        waiting.extend(packet)
        while len(waiting) >= VAD_BLOCK:
            block = waiting[:VAD_BLOCK]
            del waiting[:VAD_BLOCK]
            audio.extend(block)
            elapsed += len(block)
            for events in models["vad"](load_bytes(block), param_dict=vad_cache):
                for start, end in events:
                    if start >= 0:
                        del audio[:max(0, len(audio) - elapsed + start * BYTES_PER_MS)]
                        online_cache.clear()
                        online.frontend.cache_reset()
                        cursor = 0
                    if end >= 0 and cursor is not None:
                        await finish(audio[:len(audio) - elapsed + end * BYTES_PER_MS])
                        cursor = None
            if cursor is None:
                # FSMN reports the beginning retrospectively; keep the preceding second.
                del audio[:-1000 * BYTES_PER_MS]
            while cursor is not None and len(audio) - cursor >= chunk_bytes:
                chunk = load_bytes(audio[cursor:cursor + chunk_bytes])
                for result in online(chunk, param_dict={"cache": online_cache}):
                    text, _ = result["preds"]
                    if text:
                        await emit("2pass-online", text)
                cursor += chunk_bytes


async def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--gpu", nargs="*", choices=NETWORKS, default=[])
    args = parser.parse_args()
    models = load_models(args.gpu)
    async with serve(partial(recognize, models=models), "127.0.0.1", 10095) as server:
        print("Listening on ws://127.0.0.1:10095", flush=True)
        await server.serve_forever()


if __name__ == "__main__":
    asyncio.run(main())
