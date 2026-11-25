# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from dataclasses import dataclass

import numpy as np

SIDES = ("right", "left")
JOINTS = {
    side: [f"openarm_{side}_joint{i}" for i in range(1, 8)]
    + [f"openarm_{side}_finger_joint1"]
    for side in SIDES
}


@dataclass(frozen=True)
class Gripper:
    """Signed fully open endpoints. Both models close at zero."""

    ik_open: float
    ros_open: float

    def to_ros(self, angle):
        return self.ros_open * np.clip(angle / self.ik_open, 0, 1)

    def to_ik(self, position):
        return self.ik_open * np.clip(position / self.ros_open, 0, 1)


def limit_reference(previous, target, elapsed, limits):
    """Limit the position step too, including across a pause in IK output."""
    step = limits * min(elapsed, 0.01)
    delta = np.clip(target - previous, -step, step)
    return previous + delta, delta / elapsed
