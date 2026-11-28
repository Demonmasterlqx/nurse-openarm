#!/usr/bin/python3
"""Observe both simulated JTCs during a motion-manager action."""

import json

from control_msgs.msg import JointTrajectoryControllerState
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from openarm_mit_bringup.robot_model import positions
from openarm_care_motions.player import arguments, play
from openarm_care_motions.trajectory import SIDES
from openarm_mit_bringup.smoke_common import require_fake_hardware


def main():
    args = arguments()
    rclpy.init()
    node = rclpy.create_node("care_motion_smoke")
    measured = []
    errors = {s: [] for s in SIDES}
    try:
        require_fake_hardware(node)
        node.create_subscription(
            JointState,
            "/joint_states",
            lambda m: measured.append(positions(m)),
            qos_profile_sensor_data,
        )
        for side in SIDES:
            node.create_subscription(
                JointTrajectoryControllerState,
                f"/{side}_joint_trajectory_controller/controller_state",
                lambda m, s=side: errors[s].append(m.error.positions),
                1,
            )
        play(node, args.motion, args.speed_scale, args.side)
        if not measured or not all(errors.values()) or np.ptp(measured, axis=0)[:14].max() < 0.01:
            raise RuntimeError("missing joint motion or JTC tracking feedback")
        print(
            json.dumps(
                dict(
                    motion=args.motion,
                    observations=len(measured),
                    max_arm_error={
                        s: np.max(np.abs(e), axis=0).tolist() for s, e in errors.items()
                    },
                )
            )
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
