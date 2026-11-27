# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Run the scripted dataflow against an already active fake bringup."""

import argparse
import ast
import re
import signal
import subprocess
from pathlib import Path

import numpy as np
import rclpy
from controller_manager_msgs.srv import ListHardwareComponents, ListControllers
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

from openarm_webxr_teleop.mapping import JOINTS, SIDES
from openarm_webxr_teleop.scripted_target import circle, PERIOD
from test_model_consistency import UrdfArm, load_urdf


def query(node, service, name):
    client = node.create_client(service, f"/controller_manager/{name}")
    assert client.wait_for_service(timeout_sec=5), name
    future = client.call_async(service.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=5)
    return future.result()


def check(node, logfile, arm_type):
    components = query(
        node, ListHardwareComponents, "list_hardware_components"
    ).component
    assert len(components) == 2 and all(
        c.plugin_name == "mock_components/GenericSystem" for c in components
    ), components
    urdf = load_urdf(arm_type)
    samples = []

    def sample(msg):
        feedback = dict(zip(msg.name, msg.position))
        q = [[feedback[n] for n in JOINTS[s]] for s in SIDES]
        stamp = msg.header.stamp
        samples.append((stamp.sec + stamp.nanosec * 1e-9, q))

    node.create_subscription(
        JointState, "/joint_states", sample, qos_profile_sensor_data
    )
    flow_name = (
        "scripted_teleop.yaml" if arm_type == "v1.0" else "scripted_teleop_v2.yaml"
    )
    flow = Path(__file__).resolve().parents[1] / "dataflows" / flow_name
    with logfile.open("w") as log:
        proc = subprocess.Popen(
            ["dora", "run", str(flow), "--stop-after", "28s"],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            while proc.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=15)
        assert proc.returncode == 0, logfile
    controllers = {
        c.name: c for c in query(node, ListControllers, "list_controllers").controller
    }
    for side in SIDES:
        assert controllers[f"{side}_mit_controller"].is_chained
        assert controllers[f"{side}_joint_trajectory_controller"].state == "active"
        assert controllers[f"{side}_gripper_controller"].state == "active"
    log = logfile.read_text()
    match = re.search(r"Circle start unix_ns=(\d+) poses=(\[.*\])", log)
    start = int(match[1]) * 1e-9
    poses = np.asarray(ast.literal_eval(match[2]))
    # Measure two entire cycles after one second of startup; include DDS/control latency.
    window = [(t - start, q) for t, q in samples if 1 <= t - start < 1 + 2 * PERIOD]
    assert window and window[-1][0] - window[0][0] > 2 * PERIOD - 0.1
    for i, side in enumerate(SIDES):
        arm = UrdfArm(urdf, side, "hand" if arm_type == "v1.0" else "ee_base_link")
        errors, angles, positions, fingers = [], [], [], []
        for t, q in window:
            actual = arm.fk(q[i])
            target = circle(poses[i, :3], t)
            positions.append(actual[:3])
            errors.append(np.linalg.norm(actual[:3] - target) * 1000)
            rotations = Rotation.from_quat(
                np.stack([actual[3:], poses[i, 3:]])[:, [1, 2, 3, 0]]
            )
            angles.append(np.rad2deg((rotations[0].inv() * rotations[1]).magnitude()))
            fingers.append(q[i][7])
        unit = "m" if arm_type == "v1.0" else "rad"
        span = np.ptp(positions, axis=0) * 1000
        print(
            f"{side} n={len(window)} XYZ span mm={span.round(3)}, error mm rms={np.sqrt(np.mean(np.square(errors))):.3f} p95={np.percentile(errors, 95):.3f} max={max(errors):.3f}; angle max deg={max(angles):.3f}; finger {unit} min/max={min(fingers):.4f}/{max(fingers):.4f}"
        )
        assert min(span[:2]) > 10 and np.percentile(errors, 95) < 5
        assert max(angles) < 0.5
        lower, upper = arm.limits[-1]
        assert np.ptp(fingers) > (upper - lower) / 2
        assert lower - 1e-6 <= min(fingers) <= max(fingers) <= upper + 1e-6
    print("Both MIT chains and trajectory controllers restored.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataflow_log", type=Path)
    parser.add_argument("--arm-type", choices=["v1.0", "v2.0"], default="v1.0")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("verify_scripted_teleop")
    try:
        check(node, args.dataflow_log, args.arm_type)
    finally:
        node.destroy_node()
        rclpy.shutdown()
