# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
import time

import dora
import numpy as np
import pyarrow as pa
from dora_openarm_webxr.frames import build_pose_output
from openarm_control import Kinematics, register_common_args, setup_from_args

from .mapping import SIDES

RADIUS = 0.008  # metres
PERIOD = 6.0  # seconds


def circle(start, elapsed):
    phase = elapsed * (2 * np.pi / PERIOD)
    # Horizontal motion also exercises a hanging arm near full extension.
    return start + RADIUS * np.array([np.sin(phase), 1 - np.cos(phase), 0])


def main():
    parser = argparse.ArgumentParser()
    register_common_args(parser)
    kin = Kinematics(setup_from_args(parser.parse_args()))
    node = dora.Node()
    node.send_output("status", pa.array(["ready"]))
    starts = None
    for event in node:
        if event["type"] in ("STOP", "INPUT_CLOSED"):
            break
        if event["type"] != "INPUT":
            continue
        if event["id"] == "position" and starts is None:
            q = np.asarray(event["value"]).reshape(2, 8)
            starts = kin.fk_bimanual(*q)
            endpoints = np.array(
                [
                    max(
                        kin.setup.model.joint(f"openarm_{side}_finger_joint1").range,
                        key=abs,
                    )
                    for side in SIDES
                ]
            )
            finger_phases = np.arccos(1 - 2 * np.clip(q[:, 7] / endpoints, 0, 1))
            start_time = None
        elif event["id"] == "tick" and starts is not None:
            now = time.monotonic()
            if start_time is None:
                start_time = now
                print(
                    f"Circle start unix_ns={time.time_ns()} poses={[p.tolist() for p in starts]}",
                    flush=True,
                )
            elapsed = now - start_time
            fingers = (
                endpoints
                * (1 - np.cos(finger_phases + elapsed * 2 * np.pi / PERIOD))
                / 2
            )
            for side, start, finger in zip(SIDES, starts, fingers):
                target = np.r_[circle(start[:3], elapsed), start[3:], finger]
                node.send_output(f"pose_{side}", build_pose_output(target))
