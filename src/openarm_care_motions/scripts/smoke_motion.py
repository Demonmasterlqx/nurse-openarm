#!/usr/bin/python3
"""Measure one fake-hardware playback against the same stamped spline sent to the JTCs."""

import json

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState

from openarm_care_motions.player import arguments, play, positions
from openarm_care_motions.trajectory import SIDES


def main():
    options = arguments()
    name, speed = options.pop("motion"), options.pop("speed_scale")
    rclpy.init()
    node = rclpy.create_node("care_motion_smoke")
    stamps, measured = [], []

    def record(msg):
        stamps.append(Time.from_msg(msg.header.stamp).nanoseconds)
        measured.append(positions(msg))

    node.create_subscription(JointState, "/joint_states", record, qos_profile_sensor_data)
    try:
        start, path, results = play(node, name, speed, "mock", options)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    times = (np.array(stamps) - start.nanoseconds) * 1e-9
    moving = (times >= 0) & (times <= path.times[-1])
    samples = times[moving]
    if not len(samples) or samples[0] > 0.05 or path.times[-1] - samples[-1] > 0.05:
        raise RuntimeError("joint states did not cover the commanded trajectory")
    error = abs(np.array(measured)[moving] - path.spline(samples))
    print(
        json.dumps(
            dict(
                motion=name,
                arms={s: [r.status, r.result.error_code] for s, r in zip(SIDES, results)},
                observations=len(samples),
                entry_s=path.times[1],
                total_s=path.times[-1],
                start_ns=start.nanoseconds,
                max_error=error.max(axis=0).tolist(),
            )
        )
    )


if __name__ == "__main__":
    main()
