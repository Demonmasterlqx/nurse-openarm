# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from dataclasses import dataclass

import numpy as np
from geometry_msgs.msg import Point, Pose, Quaternion
from openarm_control_msgs.msg import EndEffectorTarget
from std_msgs.msg import Header

SIDES = ("right", "left")
JOINTS = {
    side: [f"openarm_{side}_joint{i}" for i in range(1, 8)]
    + [f"openarm_{side}_finger_joint1"]
    for side in SIDES
}


@dataclass(frozen=True)
class Gripper:
    """Active finger travel in the IK and ROS descriptions, in metres."""

    ik_open: float
    ros_open: float

    def to_ros(self, angle):
        return self.ros_open * np.clip(angle / self.ik_open, 0, 1)

    def to_ik(self, position):
        return self.ik_open * np.clip(position / self.ros_open, 0, 1)


def limit_reference(previous, target, elapsed, limits, horizon):
    """Limit the position step too, including across a pause in IK output."""
    step = limits * min(elapsed, horizon, 0.01)
    delta = np.clip(target - previous, -step, step)
    return previous + delta


def target_message(pose, gripper, stamp):
    """Map an IK pose [x, y, z, qw, qx, qy, qz] to the VR target topic."""
    x, y, z, w, qx, qy, qz = map(float, pose)
    return EndEffectorTarget(
        header=Header(stamp=stamp, frame_id="vr_arm_origin"),
        pose=Pose(
            position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=w)
        ),
        gripper=float(gripper),
    )
