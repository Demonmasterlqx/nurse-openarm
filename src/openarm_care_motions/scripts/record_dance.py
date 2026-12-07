#!/usr/bin/python3
"""Save timestamped /joint_states independently of the player, until SIGINT or SIGTERM."""

import argparse
import json
from pathlib import Path
import signal

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory

from openarm_mit_bringup.robot_model import FINGERS, JOINTS, SIDES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("dance_feedback_recorder")
    stamps, q, v = [], [], []
    recording = True

    def finish(*_):
        nonlocal recording
        recording = False

    def observe(msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamps and stamp < stamps[-1] + 10_000_000:
            return
        ix = [msg.name.index(n) for n in JOINTS + FINGERS]
        q.append([msg.position[i] for i in ix])
        v.append([msg.velocity[i] for i in ix[:14]])
        stamps.append(stamp)
        if len(stamps) == 1:
            print("Recording /joint_states", flush=True)

    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, finish)
    node.create_subscription(JointState, "/joint_states", observe, qos_profile_sensor_data)
    commands = []

    def record_arm(side):
        def receive(msg, info):
            commands.append(
                dict(
                    side=side,
                    source_ns=info["source_timestamp"],
                    header_ns=Time.from_msg(msg.header.stamp).nanoseconds,
                    count=len(msg.points),
                    target=list(msg.points[-1].positions),
                )
            )

        return receive

    fingers = []

    def record_finger(side):
        def receive(msg, info):
            fingers.append(dict(side=side, source_ns=info["source_timestamp"], position=msg.data))

        return receive

    for side in SIDES:
        node.create_subscription(
            Float64, f"/{side}_gripper_controller/reference", record_finger(side), 10
        )
        node.create_subscription(
            JointTrajectory,
            f"/{side}_joint_trajectory_controller/joint_trajectory",
            record_arm(side),
            10,
        )
    try:
        while recording:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        args.output.with_suffix(".fingers.json").write_text(json.dumps(fingers))
        args.output.with_suffix(".commands.json").write_text(json.dumps(commands, indent=2))
        np.savez_compressed(args.output, stamp_ns=stamps, q=q, v=v, names=JOINTS + FINGERS)
        print(f"Saved {len(stamps)} samples to {args.output}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
