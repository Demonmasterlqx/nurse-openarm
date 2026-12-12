# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0


import numpy as np
from geometry_msgs.msg import Point, Pose, Quaternion
from openarm_control_msgs.msg import EndEffectorTarget
from std_msgs.msg import Header

SIDES = ("right", "left")
JOINTS = {
    side: [f"openarm_{side}_joint{i}" for i in range(1, 8)]
    for side in SIDES
}


def limit_reference(previous, target, elapsed, limits, horizon):
    """Limit the position step too, including across a pause in IK output."""
    step = limits * min(elapsed, horizon, 0.01)
    delta = np.clip(target - previous, -step, step)
    return previous + delta


def target_message(pose, stamp):
    """Map an IK pose [x, y, z, qw, qx, qy, qz] to the VR target topic."""
    x, y, z, w, qx, qy, qz = map(float, pose)
    return EndEffectorTarget(
        header=Header(stamp=stamp, frame_id="vr_arm_origin"),
        pose=Pose(
            position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=w)
        ),
    )
