# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import asyncio
import hashlib
import os
import time
from pathlib import Path

import dora
import pyarrow as pa
from dora_openarm_webxr import video


def main():
    expected = Path(os.environ["JPEG_FILE"]).read_bytes()
    node = dora.Node()
    sequence = 0
    timestamp = 0
    for event in node:
        if event["type"] != "INPUT":
            break
        assert event["metadata"]["encoding"] == "jpeg"
        assert event["metadata"]["keyframe"] == 1
        value = event["value"]
        assert isinstance(value, pa.UInt8Array)
        assert value.to_numpy(zero_copy_only=False).tobytes() == expected
        assert timestamp < event["metadata"]["timestamp"] <= time.time_ns()
        timestamp = event["metadata"]["timestamp"]
        assert video.handle_event(event)
        jpeg, sequence = asyncio.run(video.wait_next("right", sequence))
        assert jpeg == expected
        if sequence == 10:
            print(
                f"{sequence} UInt8Array frames, {len(jpeg)} bytes each, timestamp {timestamp}"
            )
            print(f"Matching WebXR JPEG SHA-256 {hashlib.sha256(jpeg).hexdigest()}")
            node.send_output("quit", pa.array(["quit"]))
            return
    raise RuntimeError(f"Source closed after {sequence} frames")


if __name__ == "__main__":
    main()
