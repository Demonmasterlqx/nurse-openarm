# /// script
# requires-python = ">=3.10"
# dependencies = []
# ///

import argparse
import json
from pathlib import Path
from time import perf_counter
from urllib.request import Request, urlopen

VOICE = "zf_xiaobei"


def check_voice(base_url: str) -> None:
    with urlopen(base_url.rstrip("/") + "/audio/voices", timeout=120) as response:
        voices = json.load(response)["voices"]
    if not any(voice["id"] == VOICE for voice in voices):
        raise SystemExit(f"音色列表缺少 {VOICE}")


def synthesize(base_url: str, sentence: str) -> tuple[bytes, float, float]:
    body = {
        "model": "kokoro",
        "voice": VOICE,
        "input": sentence,
        "response_format": "pcm",
    }
    request = Request(
        base_url.rstrip("/") + "/audio/speech",
        data=json.dumps(body, ensure_ascii=False).encode(),
        headers={"Content-Type": "application/json"},
    )
    start = perf_counter()
    with urlopen(request, timeout=120) as response:
        first = response.read(1)
        first_byte = perf_counter() - start
        if not first:
            raise SystemExit("PCM 响应为空")
        pcm = first + response.read()
        total = perf_counter() - start

    if len(pcm) % 2:
        raise SystemExit(f"PCM16 字节数为奇数（{len(pcm)}）")
    duration = len(pcm) / (24_000 * 2)
    if not 0.1 <= duration <= 60:
        raise SystemExit(f"短句时长超出 0.1–60 秒（{duration:.3f} 秒）")
    return pcm, first_byte, total


def main() -> None:
    parser = argparse.ArgumentParser(
        description="探测 Kokoro 普通话音色和 24 kHz PCM16 输出"
    )
    parser.add_argument("sentence", nargs="?", default="您好，请问有什么可以帮您？")
    parser.add_argument("--base-url", default="http://127.0.0.1:8880/v1")
    parser.add_argument(
        "-o", "--output", type=Path, default=Path("/tmp/openarm-voice.pcm")
    )
    args = parser.parse_args()
    check_voice(args.base_url)
    pcm, first_byte, total = synthesize(args.base_url, args.sentence)
    args.output.write_bytes(pcm)
    print(
        f"first_byte_ms={first_byte * 1000:.1f} total_ms={total * 1000:.1f} "
        f"duration_s={len(pcm) / 48_000:.3f} bytes={len(pcm)} pcm={args.output}"
    )


if __name__ == "__main__":
    main()
