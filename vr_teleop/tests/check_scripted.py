# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Verify scripted IK, timeout and a subsequent JTC action on an active fake bringup."""

import argparse
import os
import signal
import subprocess
import sys
import time
from collections import deque
from functools import partial
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_path
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
from controller_manager_msgs.msg import ControllerManagerActivity
from openarm_control_msgs.msg import EndEffectorTarget
from openarm_vr_ik.mapping import JOINTS, SIDES
from openarm_vr_ik.scripted_target import PERIOD
from openarm_vr_ik.qos import LATEST
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from test_model_consistency import UrdfArm, load_urdf

sys.path.insert(0, str(get_package_share_path("openarm_mit_bringup") / "test"))
from smoke_common import result, until, wait_for_chain


def check_circle(samples, targets, start):
    urdf = load_urdf()
    window = [(t, q) for t, q in samples if start <= t < start + 2 * PERIOD]
    assert window[-1][0] - window[0][0] > 2 * PERIOD - 0.1
    for i, side in enumerate(SIDES):
        arm = UrdfArm(urdf, side)
        actual = np.array([arm.fk(q[i]) for _, q in window])
        ts, poses = zip(*targets[side])
        indices = np.searchsorted(ts, [t for t, _ in window], side="right") - 1
        assert min(indices) >= 0
        desired = np.asarray(poses)[indices]
        xy = desired[:, :2]
        centered = xy - (xy.max(axis=0) + xy.min(axis=0)) / 2
        np.testing.assert_allclose(np.linalg.norm(centered, axis=1), 0.008, atol=1e-5)
        phase = np.unwrap(np.arctan2(centered[:, 1], centered[:, 0]))
        assert abs(phase[-1] - phase[0] - 4 * np.pi) < 0.1
        errors = np.linalg.norm(actual[:, :3] - desired[:, :3], axis=1) * 1000
        rotations = Rotation.from_quat(actual[:, [4, 5, 6, 3]])
        goals = Rotation.from_quat(desired[:, [4, 5, 6, 3]])
        angles = np.rad2deg((rotations.inv() * goals).magnitude())
        span = np.ptp(actual[:, :3], axis=0) * 1000
        fingers = [q[i][7] for _, q in window]
        print(
            f"{side} n={len(window)} XYZ span mm={span.round(3)}, error mm p95={np.percentile(errors, 95):.3f}, "
            f"angle max deg={max(angles):.3f}, finger min/max={min(fingers):.4f}/{max(fingers):.4f}"
        )
        assert min(span[:2]) > 10 and np.percentile(errors, 95) < 5
        assert max(angles) < 0.5
        lower, upper = arm.limits[-1]
        assert np.ptp(fingers) > (upper - lower) / 2
        assert lower - 1e-6 <= min(fingers) <= max(fingers) <= upper + 1e-6


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def adopted_hold(after, arms, fingers, jtc_states, gripper_states):
    if len(arms) < 2 or not fingers:
        return None
    t, q = arms[-1]
    tf, opening = fingers[-1]
    if min(t, tf) < after or q != arms[-2][1]:
        return None
    arm = next(
        (
            ts
            for ts, position, speed in jtc_states
            if ts >= t
            and speed <= 1e-6
            and np.allclose(position, q, rtol=0, atol=1e-6)
        ),
        None,
    )
    finger = next(
        (
            ts
            for ts, goal, target in gripper_states
            if ts >= tf and abs(goal - opening) < 1e-6 and abs(target - goal) < 1e-6
        ),
        None,
    )
    if arm is not None and finger is not None:
        return max(arm, finger)
    return None


def check_tracking(transitions, references, start, end):
    assert [active for t, active in transitions if t <= start][-1], (
        "IK idle at start of circle"
    )
    dropouts = [
        t - start for t, active in transitions if start < t <= end and not active
    ]
    assert not dropouts, f"IK left tracking during circle at {np.round(dropouts, 3)} s"
    for side, stamps in references.items():
        gaps = np.diff([start, *(t for t in stamps if start < t < end), end])
        print(
            f"{side} IK reference gaps, p95={np.percentile(gaps, 95) * 1000:.2f} ms, max={gaps.max() * 1000:.2f} ms"
        )
        assert gaps.max() <= 0.1, (
            f"{side} reference gap {gaps.max():.3f} s during circle"
        )


def check_loss_delay(last_target, hold, target_timeout):
    # Allow up to 100 ms for host scheduling and DDS delivery after expiry.
    delay = hold - last_target
    assert 0 <= delay <= target_timeout + 0.1, f"lost source to hold {delay:.3f} s"


def check_action(node, samples):
    side = "right"
    client = ActionClient(
        node,
        FollowJointTrajectory,
        f"/{side}_joint_trajectory_controller/follow_joint_trajectory",
    )
    assert client.wait_for_server(timeout_sec=5)
    target = list(samples[-1][1][0][:7])
    target[3] += 0.02
    point = JointTrajectoryPoint(
        positions=target, velocities=[0.0] * 7, time_from_start=Duration(sec=1)
    )
    goal = FollowJointTrajectory.Goal(
        trajectory=JointTrajectory(joint_names=JOINTS[side][:7], points=[point])
    )
    handle = result(node, client.send_goal_async(goal))
    assert handle.accepted
    action = result(node, handle.get_result_async())
    assert (
        action.status == GoalStatus.STATUS_SUCCEEDED and action.result.error_code == 0
    ), action.result
    until(
        node,
        "measured action goal",
        lambda: np.allclose(samples[-1][1][0][:7], target, atol=1e-5, rtol=0),
    )
    print(
        f"FollowJointTrajectory SUCCEEDED, measured right joint4={samples[-1][1][0][3]:.6f} rad"
    )


def check(node, logfile):
    wait_for_chain(node)
    samples, activities, transitions = [], [], []
    reference_times = {side: [] for side in SIDES}
    enable = node.create_publisher(Bool, "/vr/enable_request", 1)
    targets = {side: [] for side in SIDES}
    arms = {s: [] for s in SIDES}
    fingers = {s: [] for s in SIDES}
    jtc_states = {s: deque(maxlen=1000) for s in SIDES}
    gripper_states = {s: deque(maxlen=1000) for s in SIDES}

    def sample(msg):
        feedback = dict(zip(msg.name, msg.position))
        q = [[feedback[n] for n in JOINTS[s]] for s in SIDES]
        stamp = msg.header.stamp
        samples.append((stamp.sec + stamp.nanosec * 1e-9, q))

    def target(side, msg):
        stamp, p, r = msg.header.stamp, msg.pose.position, msg.pose.orientation
        targets[side].append(
            (stamp.sec + stamp.nanosec * 1e-9, (p.x, p.y, p.z, r.w, r.x, r.y, r.z))
        )

    def reference(side, msg, info):
        stamp = info['source_timestamp'] * 1e-9
        (point,) = msg.points
        arms[side].append((stamp, point.positions))
        reference_times[side].append(stamp)

    def opening(side, msg, info):
        fingers[side].append((info['source_timestamp'] * 1e-9, msg.data))

    def jtc(side, msg):
        ref = msg.reference
        if len(ref.positions) == 7 and len(ref.velocities) == 7:
            jtc_states[side].append(
                (
                    seconds(msg.header.stamp),
                    ref.positions,
                    max(map(abs, ref.velocities)),
                )
            )

    def gripper(side, msg):
        fields = msg.interface_values[0]
        state = dict(zip(fields.interface_names, fields.values))
        gripper_states[side].append(
            (seconds(msg.header.stamp), state["goal"], state["target"])
        )

    def held(side, after):
        return adopted_hold(after, arms[side], fingers[side], jtc_states[side], gripper_states[side])

    def engagement(msg, info):
        transitions.append((info["source_timestamp"] * 1e-9, msg.data))

    node.create_subscription(
        Bool,
        "/vr/active",
        engagement,
        QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(
        JointState, "/joint_states", sample, qos_profile_sensor_data
    )
    node.create_subscription(
        ControllerManagerActivity,
        "/controller_manager/activity",
        activities.append,
        QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    for side in SIDES:
        node.create_subscription(
            EndEffectorTarget,
            f"/vr/scripted/{side}/target",
            partial(target, side),
            qos_profile_sensor_data,
        )
        arm_topic = f"/{side}_joint_trajectory_controller/joint_trajectory"
        finger_topic = f"/{side}_gripper_controller/reference"
        for topic in (arm_topic, finger_topic):
            until(node, f"IK as sole publisher on {topic}", lambda: [
                endpoint.node_name for endpoint in node.get_publishers_info_by_topic(topic)
            ] == ["openarm_vr_ik"])
        node.create_subscription(JointTrajectory, arm_topic, partial(reference, side), 100)
        node.create_subscription(Float64, finger_topic, partial(opening, side), 100)
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    until(
        node, "initial active controller snapshot", lambda: bool(activities and samples)
    )
    assert all(c.state.label == "active" for c in activities[-1].controllers)
    activities.clear()

    until(node, "bringup IK", lambda: node.get_node_names().count("openarm_vr_ik") == 1)
    until(node, "IK enable subscriber", lambda: enable.get_subscription_count() == 1)
    params = node.create_client(GetParameters, "/openarm_vr_ik/get_parameters")
    assert params.wait_for_service(timeout_sec=5)
    reply = result(node, params.call_async(GetParameters.Request(names=["target_timeout"])))
    target_timeout = reply.values[0].double_value
    enable.publish(Bool(data=True))
    with logfile.open("w") as log:
        launch = subprocess.Popen(
            [
                "ros2",
                "launch",
                "openarm_vr_ik",
                "vr_ik.launch.py",
                "ik:=false",
                "scripted:=true",
            ],
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            until(
                node,
                "targets and JTC references on both arms",
                lambda: transitions
                and transitions[-1][1]
                and all(targets.values())
                and all(reference_times.values()),
                timeout=90,
            )
            start = time.time() + 1.0
            while time.time() < start + 2 * PERIOD:
                executor.spin_once(timeout_sec=0.05)
            # These four 1 kHz state streams are needed for the stop measurements.
            for side in SIDES:
                node.create_subscription(
                    JointTrajectoryControllerState,
                    f"/{side}_joint_trajectory_controller/controller_state",
                    partial(jtc, side),
                    LATEST,
                )
                node.create_subscription(
                    DynamicJointState,
                    f"/{side}_gripper_controller/controller_state",
                    partial(gripper, side),
                    LATEST,
                )
            until(
                node,
                "live controller references before source loss",
                lambda: all(jtc_states.values())
                and all(gripper_states.values())
                and transitions[-1][1],
            )
            # This launch owns only the target. Signal it directly to time the disable.
            children = Path(f"/proc/{launch.pid}/task/{launch.pid}/children")
            (pid,) = map(int, children.read_text().split())
            assert Path(f"/proc/{pid}/comm").read_text().strip() == "scripted_target"
            os.kill(pid, signal.SIGSTOP)
            try:
                deadline = time.monotonic() + target_timeout + 0.2
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.05)
                assert transitions and not transitions[-1][1], (
                    f"IK still active after source loss: {transitions[-6:]}"
                )
                lost = min(targets[s][-1][0] for s in SIDES)
                until(
                    node,
                    "controller references adopted lost-source holds",
                    lambda: all(held(s, lost) for s in SIDES),
                )
                paused = {s: held(s, lost) for s in SIDES}
                for side, stamp in paused.items():
                    last_target = targets[side][-1][0]
                    check_loss_delay(last_target, stamp, target_timeout)
                    print(
                        f"{side} lost-source timeout, last target to zero endpoint={(stamp - last_target) * 1000:.2f} ms"
                    )
            finally:
                os.kill(pid, signal.SIGCONT)
            until(
                node,
                "tracking resumed on both arms",
                lambda: all(
                    arms[s][-1][0] > paused[s]
                    and arms[s][-1][1] != arms[s][-2][1]
                    for s in SIDES
                ),
            )
            stopped = time.time()
            os.kill(pid, signal.SIGINT)
            until(node, "scripted process exit", lambda: launch.poll() is not None)
            assert launch.returncode == 0
            until(
                node,
                "controller references adopted SIGINT holds",
                lambda: all(held(s, stopped) for s in SIDES),
            )
            for side in SIDES:
                adopted = held(side, stopped)
                print(
                    f"{side} normal stop, SIGINT to zero endpoint={(adopted - stopped) * 1000:.2f} ms"
                )
                assert 0 <= adopted - stopped <= 0.1
            counts = {s: len(reference_times[s]) for s in SIDES}
            check_action(node, samples)
            assert all(len(reference_times[s]) == counts[s] for s in SIDES), (
                "IK published in IDLE"
            )
            assert node.get_node_names().count("openarm_vr_ik") == 1
            assert not activities, (
                "controller manager reported a state transition during VR or action"
            )
            wait_for_chain(node)
        finally:
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()
    check_tracking(transitions, reference_times, start, start + 2 * PERIOD)
    check_circle(samples, targets, start)
    print(
        "JTCs stayed active and both MIT controllers chained through streaming, timeout and action."
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("launch_log", type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("verify_scripted_teleop")
    try:
        check(node, args.launch_log)
    finally:
        node.destroy_node()
        rclpy.shutdown()
