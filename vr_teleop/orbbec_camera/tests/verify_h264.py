# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import asyncio
import os
import re
import time

import av
import dora
import pyarrow as pa
from dora_openarm_webxr import video, webrtc


async def main():
    with av.open(os.environ["JPEG_FILE"]) as source:
        expected = source.streams.video[0]
        size = expected.width, expected.height
    node = dora.Node()
    track = webrtc._EyeVideoTrack("right", webrtc._SharedClock())
    decoder = av.CodecContext.create("h264", "r")
    timestamp = 0
    count = 0
    for event in node:
        if event["type"] != "INPUT":
            break
        metadata = event["metadata"]
        assert isinstance(event["value"], pa.UInt8Array)
        assert metadata["encoding"] == "h264"
        assert metadata["frame_index"] == count
        assert timestamp < metadata["timestamp"] <= time.time_ns()
        timestamp = metadata["timestamp"]
        assert video.handle_event(event)
        packet = await track.recv()
        assert bytes(packet) == event["value"].to_numpy().tobytes()
        nals = re.split(b"\x00\x00(?:\x00)?\x01", bytes(packet))
        assert nals.pop(0) == b""
        types = [nal[0] & 31 for nal in nals]
        assert (
            (5 in types)
            == packet.is_keyframe
            == metadata["keyframe"]
            == (count % 30 == 0)
        )
        if packet.is_keyframe:
            assert types.index(7) < types.index(8) < types.index(5)
            profile, constraints, level = nals[types.index(7)][1:4]
            assert (profile, constraints & 0x4F, level) == (0x42, 0x40, 31)
        (frame,) = decoder.decode(packet)
        assert (frame.width, frame.height) == size
        assert frame.pict_type in (
            av.video.frame.PictureType.I,
            av.video.frame.PictureType.P,
        )
        count += 1
        if count == 61:
            print(
                f"{count} decoded {size[0]}x{size[1]} frames, IDR + SPS/PPS at 0, 30, 60"
            )
            node.send_output("quit", pa.array(["quit"]))
            return
    raise RuntimeError(f"Source closed after {count} frames")


if __name__ == "__main__":
    asyncio.run(main())
