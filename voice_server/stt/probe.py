# /// script
# requires-python = ">=3.12"
# dependencies = ["websockets==17.4"]
# ///
"""Replay one tightly cropped utterance on the same socket, including an App flush."""

import argparse
import asyncio
import json
from time import monotonic
from uuid import uuid4
import wave

from websockets.asyncio.client import connect

FRAME = 640  # 20 ms of mono PCM16 at 16 kHz


def read_wav(path):
    with wave.open(str(path)) as wav:
        if (wav.getframerate(), wav.getnchannels(), wav.getsampwidth()) != (16000, 1, 2):
            raise ValueError("expected 16 kHz mono PCM16 WAV")
        pcm = wav.readframes(wav.getnframes())
    if not pcm:
        raise ValueError("empty WAV")
    return pcm + bytes(-len(pcm) % FRAME)


async def play(ws, pcm):
    start = monotonic()
    for offset in range(0, len(pcm), FRAME):
        await ws.send(pcm[offset:offset + FRAME])
        await asyncio.sleep(start + (offset + FRAME) / 32000 - monotonic())


async def probe(url, pcm, sentences):
    name = "openarm"
    finals = []
    dropped = False
    discard_unnamed = False

    async def receive(ws):
        nonlocal discard_unnamed, dropped
        while True:
            data = json.loads(await ws.recv())
            arrived = monotonic()
            tag, mode, text = data.get("wav_name"), data["mode"], data["text"].strip()
            stale = tag != name if tag is not None else discard_unnamed
            if tag == name or (tag is None and mode == "2pass-offline"):
                discard_unnamed = False
            if not text:
                continue
            if stale:
                if mode == "2pass-offline" and name != "openarm" and tag in (None, "openarm"):
                    dropped = True
                    print(f"discarded {mode} {text}", flush=True)
            elif mode == "2pass-offline":
                finals.append(arrived)
                print(f"{mode} {text}", flush=True)
            elif mode == "2pass-online":
                print(f"{mode} {text}", flush=True)

    async with connect(url) as ws, asyncio.TaskGroup() as tasks:
        await ws.send(json.dumps(dict(mode="2pass", chunk_size=[5, 10, 5], chunk_interval=10,
                                      wav_name=name, is_speaking=True, wav_format="pcm",
                                      audio_fs=16000, itn=True)))
        reader = tasks.create_task(receive(ws))
        for index in range(sentences):
            if index == sentences - 1:
                await play(ws, pcm)
                discard_unnamed = True
                await ws.send(json.dumps({"is_speaking": False}))
                name = uuid4().hex
                await ws.send(json.dumps({"is_speaking": True, "wav_name": name}))
            await play(ws, pcm)
            stopped = monotonic()
            while monotonic() - stopped < 15:
                await play(ws, bytes(FRAME * 10))
                if len(finals) > index and monotonic() - finals[index] >= 0.4:
                    break
            if len(finals) != index + 1 or finals[index] < stopped:
                raise RuntimeError(f"sentence {index + 1}: expected one final after speech; got {len(finals) - index}")
            print(f"sentence={index + 1} latency_ms={(finals[index] - stopped) * 1000:.1f}", flush=True)
        if not dropped:
            raise RuntimeError("no non-empty final discarded after end_segment")
        reader.cancel()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("wav")
    parser.add_argument("--url", default="ws://127.0.0.1:10095")
    parser.add_argument("--sentences", type=int, default=3)
    args = parser.parse_args()
    if args.sentences < 3:
        parser.error("--sentences must be at least 3")
    asyncio.run(probe(args.url, read_wav(args.wav), args.sentences))
