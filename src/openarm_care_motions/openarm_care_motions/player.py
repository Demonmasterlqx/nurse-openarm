"""Play one checked v1 gesture on the fake bimanual trajectory chain."""

import argparse
import json
import time
from xml.etree import ElementTree as ET

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, GripperCommand
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from .design import AMPLITUDE, CYCLES, HEIGHT, REACH
from .model import Model
from .motions import NAMES, load
from .safety import SafetyCheck
from .trajectory import FINGERS, JOINTS, SIDES, generate


def wait(node, future, timeout=5.0):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError("action or service did not respond")
    return future.result()


def listing(node, service, name):
    client = node.create_client(service, "/controller_manager/" + name)
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f"controller manager service unavailable: {name}")
    return wait(node, client.call_async(service.Request()))


def require_fake_trajectory(node, model):
    hardware = listing(node, ListHardwareComponents, "list_hardware_components").component
    if len(hardware) != 2 or any(
        h.plugin_name != "mock_components/GenericSystem" or h.state.label != "active"
        for h in hardware
    ):
        raise RuntimeError("both active hardware components must be GenericSystem mocks")
    controllers = listing(node, ListControllers, "list_controllers").controller
    active = {c.name for c in controllers if c.state == "active"}
    if not all(
        f"{s}_{suffix}" in active
        for s in SIDES
        for suffix in ("joint_trajectory_controller", "gripper_controller", "mit_controller")
    ):
        raise RuntimeError("both arms must be in trajectory mode")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    ok, msg = wait_for_message(
        String, node, "/robot_description", qos_profile=qos, time_to_wait=5.0
    )
    if not ok:
        raise TimeoutError("missing /robot_description")

    def joints(root):
        return {
            j.get("name"): ET.canonicalize(ET.tostring(j), strip_text=True)
            for j in root.findall("joint")
        }

    if joints(ET.fromstring(msg.data)) != joints(model.root):
        raise RuntimeError("robot_description differs from the v1/default_bimanual kinematics")


def client(node, action, path):
    result = ActionClient(node, action, path)
    if not result.wait_for_server(timeout_sec=5.0):
        raise RuntimeError(f"action server unavailable: {path}")
    return result


def arm_goals(trajectory):
    q, v, a = trajectory.sample(trajectory.times)
    goals = []
    for k in (0, 7):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS[k : k + 7]
        for i, t in enumerate(trajectory.times):
            goal.trajectory.points.append(
                JointTrajectoryPoint(
                    positions=q[i, k : k + 7].tolist(),
                    velocities=v[i, k : k + 7].tolist(),
                    accelerations=a[i, k : k + 7].tolist(),
                    time_from_start=Duration(seconds=t).to_msg(),
                )
            )
        goals.append(goal)
    return goals


def finger_events(trajectory):
    """Include exact endpoints and sample each moving finger at 10 Hz."""
    values = trajectory.spline(trajectory.times)[:, 14:]
    yield 0.0, list(enumerate(values[0]))
    for k, dt in enumerate(np.diff(trajectory.times)):
        moving = np.flatnonzero(abs(values[k + 1] - values[k]) > 1e-12)
        if len(moving):
            steps = int(np.ceil(dt / 0.1))
            for step in range(1, steps + 1):
                t = trajectory.times[k + 1] - dt * ((steps - step) / steps)
                q = trajectory.spline(t)
                yield t, [(i, q[14 + i]) for i in moving]


def positions(msg):
    fields = dict(zip(msg.name, msg.position))
    return np.array([fields[n] for n in JOINTS + FINGERS])


def play(node, name, speed, options):
    model = Model()
    require_fake_trajectory(node, model)
    frames = load(name, model, **options)
    checker = SafetyCheck(model)
    arms = [
        client(
            node, FollowJointTrajectory, f"/{s}_joint_trajectory_controller/follow_joint_trajectory"
        )
        for s in SIDES
    ]
    fingers = [client(node, GripperCommand, f"/{s}_gripper_controller/gripper_cmd") for s in SIDES]
    ok, msg = wait_for_message(
        JointState, node, "/joint_states", qos_profile=qos_profile_sensor_data, time_to_wait=5.0
    )
    if not ok:
        raise TimeoutError("missing /joint_states")
    nominal = generate(frames, current=positions(msg))
    path = nominal.slowed(speed)
    checker.validate(nominal, name, entry=True)
    goals = arm_goals(path)
    start = node.get_clock().now() + Duration(seconds=0.75)
    peak = np.zeros(16)
    observations = 0

    def observe(state):
        nonlocal observations
        t = (Time.from_msg(state.header.stamp).nanoseconds - start.nanoseconds) * 1e-9
        if 0 <= t <= path.times[-1]:
            np.maximum(peak, abs(positions(state) - path.spline(t)), out=peak)
            observations += 1

    node.create_subscription(JointState, "/joint_states", observe, qos_profile_sensor_data)
    for g in goals:
        g.trajectory.header.stamp = start.to_msg()
    requests = [arm.send_goal_async(g) for arm, g in zip(arms, goals)]
    handles = [wait(node, req) for req in requests]
    results = [h.get_result_async() if h.accepted else None for h in handles]
    events = iter(finger_events(path))
    event = next(events, None)
    grip_results = []
    completed = [False, False]
    statuses = {}
    deadline = time.monotonic() + path.times[-1] + 7.0
    try:
        if not all(h.accepted for h in handles):
            raise RuntimeError(f"arm goal rejected: {[h.accepted for h in handles]}")
        while event or grip_results or not all(completed):
            if time.monotonic() > deadline:
                raise TimeoutError("motion completion timed out")
            for i, future in enumerate(results):
                if not completed[i] and future.done():
                    response = future.result()
                    statuses[SIDES[i]] = [response.status, response.result.error_code]
                    if statuses[SIDES[i]] != [
                        GoalStatus.STATUS_SUCCEEDED,
                        FollowJointTrajectory.Result.SUCCESSFUL,
                    ]:
                        raise RuntimeError(
                            f"{SIDES[i]} trajectory failed: {statuses[SIDES[i]]} {response.result.error_string}"
                        )
                    completed[i] = True
            for future in grip_results.copy():
                if future.done():
                    response = future.result()
                    if (
                        response.status != GoalStatus.STATUS_SUCCEEDED
                        or not response.result.reached_goal
                    ):
                        raise RuntimeError(f"finger command failed: {response.result}")
                    grip_results.remove(future)
            if event and (node.get_clock().now() - start).nanoseconds * 1e-9 >= event[0]:
                for i, target in event[1]:
                    goal = GripperCommand.Goal()
                    goal.command.position = target
                    handle = wait(node, fingers[i].send_goal_async(goal))
                    if not handle.accepted:
                        raise RuntimeError(f"{SIDES[i]} finger command rejected")
                    grip_results.append(handle.get_result_async())
                event = next(events, None)
            rclpy.spin_once(node, timeout_sec=0.01)
    finally:
        for handle, future in zip(handles, results):
            if future is not None and not future.done():
                wait(node, handle.cancel_goal_async())
                wait(node, future)
    print(
        json.dumps(
            dict(
                motion=name,
                arms=statuses,
                samples=observations,
                max_error=peak.tolist(),
                entry_s=path.times[1],
                total_s=path.times[-1],
            )
        )
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motion", choices=NAMES)
    parser.add_argument("--speed-scale", type=float, default=1.0)
    parser.add_argument("--side", choices=SIDES, default="right")
    parser.add_argument("--reach", type=float, default=REACH, help="handover TCP x in world metres")
    parser.add_argument(
        "--height", type=float, default=HEIGHT, help="handover TCP z in world metres"
    )
    parser.add_argument(
        "--amplitude", type=float, default=AMPLITUDE, help="wave wrist half-amplitude in rad"
    )
    parser.add_argument("--cycles", type=int, default=CYCLES)
    args = vars(parser.parse_args())
    rclpy.init()
    node = rclpy.create_node("care_motion_player")
    try:
        play(node, args.pop("motion"), args.pop("speed_scale"), args)
    finally:
        node.destroy_node()
        rclpy.shutdown()
