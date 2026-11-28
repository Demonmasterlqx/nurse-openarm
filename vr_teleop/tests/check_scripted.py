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
from ament_index_python.packages import get_package_prefix, get_package_share_path
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
from controller_manager_msgs.msg import ControllerManagerActivity
from openarm_control_msgs.msg import ControlOwner, EndEffectorTarget
from openarm_control_msgs.srv import AcquireControl, ReleaseControl
from openarm_vr_ik.mapping import JOINTS, SIDES
from openarm_vr_ik.scripted_target import PERIOD
from openarm_vr_ik.qos import LATCHED, LATEST
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from test_model_consistency import UrdfArm, load_urdf

sys.path.insert(0, str(get_package_share_path("openarm_mit_bringup") / "test"))
from smoke_common import result, until, wait_for_chain


def check_circle(samples, targets, start, arm_type):
    urdf = load_urdf(arm_type)
    window = [(t, q) for t, q in samples if start <= t < start + 2 * PERIOD]
    assert window[-1][0] - window[0][0] > 2 * PERIOD - 0.1
    for i, side in enumerate(SIDES):
        arm = UrdfArm(urdf, side, "hand" if arm_type == "v1.0" else "ee_base_link")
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


def adopted_hold(
    after, arms, fingers, jtc_states, gripper_states, writers=("ik", "gateway")
):
    """First controller samples that reached one writer's arm and gripper endpoints."""
    adopted = []
    for writer in writers:
        if not arms[writer] or not fingers[writer]:
            continue
        t, q = arms[writer][-1]
        tf, opening = fingers[writer][-1]
        if min(t, tf) < after:
            continue
        if writer == "ik" and (len(arms[writer]) < 2 or q != arms[writer][-2][1]):
            continue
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
            adopted.append(max(arm, finger))
    return min(adopted, default=None)


def check_tracking(transitions, references, cancellations, start, end):
    assert [active for t, active in transitions if t <= start][-1], (
        "IK idle at start of circle"
    )
    dropouts = [
        t - start for t, active in transitions if start < t <= end and not active
    ]
    assert not dropouts, f"IK left tracking during circle at {np.round(dropouts, 3)} s"
    assert not any(start <= t <= end for t in cancellations), (
        "gateway hold or JTC cancel during circle"
    )
    for side, stamps in references.items():
        gaps = np.diff([start, *(t for t in stamps if start < t < end), end])
        print(
            f"{side} IK reference gaps, p95={np.percentile(gaps, 95) * 1000:.2f} ms, max={gaps.max() * 1000:.2f} ms"
        )
        assert gaps.max() <= 0.1, (
            f"{side} reference gap {gaps.max():.3f} s during circle"
        )


def check_loss_delay(last_target, hold):
    # 100 ms target expiry plus up to 100 ms for host scheduling and DDS delivery.
    delay = hold - last_target
    assert 0 <= delay <= 0.2, f"lost source to hold {delay:.3f} s"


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
    acquire = node.create_client(AcquireControl, "/openarm/control/acquire")
    release = node.create_client(ReleaseControl, "/openarm/control/release")
    lease_s = 5.0
    expires = time.monotonic() + lease_s
    grant = result(
        node,
        acquire.call_async(AcquireControl.Request(owner="moveit", lease_s=lease_s)),
    )
    assert grant.granted, grant
    if time.monotonic() >= expires:
        raise TimeoutError("moveit lease expired before goal submission")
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
    assert result(
        node,
        release.call_async(ReleaseControl.Request(owner="moveit", token=grant.token)),
    ).released
    print(
        f"FollowJointTrajectory SUCCEEDED, measured right joint4={samples[-1][1][0][3]:.6f} rad"
    )


def check(node, logfile, arm_type):
    wait_for_chain(node)
    executable = (
        Path(get_package_prefix("openarm_vr_ik")) / "lib/openarm_vr_ik/observe_commands"
    )
    observer = subprocess.Popen([executable])
    try:
        check_stream(node, logfile, arm_type)
    finally:
        observer.send_signal(signal.SIGINT)
        observer.wait(timeout=5)


def check_stream(node, logfile, arm_type):
    samples, activities, transitions = [], [], []
    reference_times = {side: [] for side in SIDES}
    gateway_events, owners = [], []
    cancels = {s: [] for s in SIDES}
    enable = node.create_publisher(Bool, "/vr/enable_request", 1)
    targets = {side: [] for side in SIDES}
    arms = {s: {w: [] for w in ("ik", "gateway")} for s in SIDES}
    fingers = {s: {w: [] for w in ("ik", "gateway")} for s in SIDES}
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

    def reference(side, writer, msg):
        stamp = seconds(
            msg.header.stamp
        )  # DDS source time captured by observe_commands.
        (point,) = msg.points
        arms[side][writer].append((stamp, point.positions))
        if writer == "ik":
            reference_times[side].append(stamp)
        else:
            gateway_events.append(stamp)

    def opening(side, writer, msg):
        fingers[side][writer].append((seconds(msg.header.stamp), msg.position[0]))

    def cancel(side, msg):
        cancels[side].append(seconds(msg))
        gateway_events.append(seconds(msg))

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

    def held(side, after, writers=("ik", "gateway")):
        return adopted_hold(
            after,
            arms[side],
            fingers[side],
            jtc_states[side],
            gripper_states[side],
            writers,
        )

    def wait_parked(after):
        until(
            node,
            "both gateway holds, cancel-all and idle after parking",
            lambda: all(
                cancels[s]
                and cancels[s][-1] >= after
                and held(s, after, writers=("gateway",))
                for s in SIDES
            )
            and any(ts >= after and parking for ts, _, parking in owners)
            and owners[-1][0] >= after
            and owners[-1][1:] == ("", False),
        )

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
    node.create_subscription(
        ControlOwner,
        "/openarm/control/owner",
        lambda msg: owners.append((seconds(msg.header.stamp), msg.owner, msg.parking)),
        LATCHED,
    )
    for side in SIDES:
        node.create_subscription(
            EndEffectorTarget,
            f"/vr/scripted/{side}/target",
            partial(target, side),
            qos_profile_sensor_data,
        )
        base = f"/vr_command_observer/{side}"
        for writer in ("ik", "gateway"):
            node.create_subscription(
                JointTrajectory,
                f"{base}/{writer}",
                partial(reference, side, writer),
                100,
            )
            node.create_subscription(
                JointState,
                f"{base}/{writer}_finger",
                partial(opening, side, writer),
                100,
            )
        node.create_subscription(Time, f"{base}/cancel", partial(cancel, side), 10)
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    until(
        node, "initial active controller snapshot", lambda: bool(activities and samples)
    )
    assert all(c.state.label == "active" for c in activities[-1].controllers)
    activities.clear()

    until(node, "bringup IK", lambda: node.get_node_names().count("openarm_vr_ik") == 1)
    until(node, "IK enable subscriber", lambda: enable.get_subscription_count() == 1)
    enable.publish(Bool(data=True))
    with logfile.open("w") as log:
        launch = subprocess.Popen(
            [
                "ros2",
                "launch",
                "openarm_vr_ik",
                "vr_ik.launch.py",
                f"arm:={arm_type.split('.')[0]}",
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
                deadline = time.monotonic() + 0.3
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.05)
                check_tracking(
                    transitions,
                    reference_times,
                    gateway_events,
                    start,
                    start + 2 * PERIOD,
                )
                assert transitions and not transitions[-1][1], (
                    f"IK still active after source loss: {transitions[-6:]}"
                )
                assert all(
                    owner == "vr" and not parking
                    for ts, owner, parking in owners
                    if start <= ts <= start + 2 * PERIOD
                ), "VR lease changed during circle"
                lost = min(targets[s][-1][0] for s in SIDES)
                until(
                    node,
                    "controller references adopted lost-source holds",
                    lambda: all(held(s, lost) for s in SIDES),
                )
                paused = {s: held(s, lost) for s in SIDES}
                for side, stamp in paused.items():
                    last_target = targets[side][-1][0]
                    check_loss_delay(last_target, stamp)
                    print(
                        f"{side} lost-source timeout, last target to zero endpoint={(stamp - last_target) * 1000:.2f} ms"
                    )
                wait_parked(lost)
            finally:
                os.kill(pid, signal.SIGCONT)
            until(
                node,
                "tracking resumed on both arms",
                lambda: all(
                    arms[s]["ik"][-1][0] > paused[s]
                    and arms[s]["ik"][-1][1] != arms[s]["ik"][-2][1]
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
            wait_parked(stopped)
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
    check_circle(samples, targets, start, arm_type)
    print(
        "JTCs stayed active and both MIT controllers chained through streaming, timeout and action."
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("launch_log", type=Path)
    parser.add_argument("--arm-type", choices=["v1.0", "v2.0"], default="v1.0")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("verify_scripted_teleop")
    try:
        check(node, args.launch_log, args.arm_type)
    finally:
        node.destroy_node()
        rclpy.shutdown()
