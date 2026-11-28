#!/usr/bin/python3
"""Return both arms and grippers to zero under the bringup lease."""

import argparse
import numpy as np
from threading import Thread
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from openarm_command_gateway.gateway import fresh, measured_holds
from openarm_mit_bringup.robot_model import (
    CollisionCheck,
    FINGERS,
    POSE_TOLERANCE,
    joint_values,
    online_model,
    resting_positions,
)
from std_msgs.msg import Float64
from openarm_mit_bringup.motion_clients import (
    ActionClients,
    ControlLease,
    SIDES,
    common_start,
    wait,
)
from openarm_mit_bringup.openarm_mode import switch_mode


def home_goals(holds):
    # A rest-to-rest quintic peaks at 1.875 times its mean velocity.
    distance = max(abs(q) for hold in holds.values() for q in hold.points[0].positions)
    duration = max(2.0, 1.875 * distance / 0.35)
    goals = []
    for side in SIDES:
        trajectory = holds[side]
        trajectory.points.append(
            JointTrajectoryPoint(
                positions=[0.0] * 7,
                velocities=[0.0] * 7,
                accelerations=[0.0] * 7,
                time_from_start=Duration(seconds=duration).to_msg(),
            )
        )
        goals.append(
            FollowJointTrajectory.Goal(
                trajectory=trajectory,
                path_tolerance=[
                    JointTolerance(name=n, position=0.05) for n in trajectory.joint_names
                ],
                goal_tolerance=[
                    JointTolerance(name=n, position=0.01) for n in trajectory.joint_names
                ],
            )
        )
    return goals, duration


def joint_sample(node):
    ok, msg = wait_for_message(
        JointState, node, "/joint_states", qos_profile=qos_profile_sensor_data, time_to_wait=2.0
    )
    if not ok or not fresh(msg, node.get_clock().now()):
        raise TimeoutError("Homing requires fresh /joint_states")
    return msg


def check_home_path(checker, q, duration):
    # Fingers keep their measured openings while the arms return together. Then
    # close one finger at a time, so their progress is independent of motor speed.
    t = np.linspace(0.0, duration, int(np.ceil(duration / 0.02)) + 1)
    u = t / duration
    path = np.broadcast_to(q, (len(t), len(q))).copy()
    path[:, :14] *= (1 - 10 * u**3 + 15 * u**4 - 6 * u**5)[:, None]
    checker.check_collisions(path, t)
    at_rest = path[-1].copy()
    for i in (14, 15):
        finger = np.tile(at_rest, (101, 1))
        finger[:, i] = np.linspace(at_rest[i], 0.0, len(finger))
        checker.check_collisions(finger, np.arange(len(finger)) / 100.0)
        at_rest[i] = 0.0


def await_goals(tickets, lease, timeout, kind):
    pending = dict(tickets)
    deadline = time.monotonic() + timeout
    while pending:
        if not lease.owns_control():
            raise RuntimeError("Homing lease lost")
        if time.monotonic() >= deadline:
            raise TimeoutError(f"Homing {kind} did not finish in time")
        for side, ticket in list(pending.items()):
            reply = ticket.poll()
            if reply is None:
                continue
            reached = (
                reply.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
                if kind == "arm"
                else reply.result.reached_goal
            )
            if reply.status != GoalStatus.STATUS_SUCCEEDED or not reached:
                raise RuntimeError(f"{side} {kind} homing failed: {reply.result}")
            del pending[side]
        if pending:
            time.sleep(0.01)


def watch_start(node, start, verify, owns_control):
    # The actions have been accepted, but the common trajectory stamp is still in the future.
    last = time.monotonic()
    seen = False

    def observe(msg):
        nonlocal last, seen
        verify(msg)
        last, seen = time.monotonic(), True

    sub = node.create_subscription(JointState, "/joint_states", observe, qos_profile_sensor_data)
    try:
        while node.get_clock().now() < start:
            if not owns_control():
                raise RuntimeError("Homing lease lost before start")
            if time.monotonic() - last > 0.12:
                raise TimeoutError("Homing feedback lost before start")
            rclpy.spin_once(node, timeout_sec=0.01)
        if not seen:
            raise TimeoutError("No homing feedback between acceptance and start")
    finally:
        node.destroy_subscription(sub)


def move_home(node, actions, lease, checker):
    publishers = [
        node.create_publisher(Float64, f"/{s}_gripper_controller/reference", 1) for s in SIDES
    ]
    msg = joint_sample(node)
    now = node.get_clock().now()
    # Both grippers must remain at their checked openings during the arm segment.
    finger_speed = 0.0005 if "openarm_left_hand_tcp" in checker.model.chains else 0.005
    q = resting_positions(msg, now, finger_speed)
    goals, duration = home_goals(measured_holds(msg, now))
    check_home_path(checker, q, duration)

    def verify_start(sample):
        measured = resting_positions(sample, node.get_clock().now(), finger_speed)
        if (
            max(abs(measured[:14] - q[:14])) > POSE_TOLERANCE
            or max(abs(measured[14:] - q[14:])) > 0.003
        ):
            raise ValueError("Homing start pose changed after collision check")
        if not lease.owns_control():
            raise RuntimeError("Homing lease lost")

    verify_start(joint_sample(node))
    switch_mode(node, "impedance", lease)
    verify_start(joint_sample(node))
    node.get_logger().info(f"Homing both arms in {duration:.2f} s, then closing grippers")
    start = common_start(node.get_clock())
    arms = actions.send_arm_goals(goals, start, lease.owns_control)
    watch_start(node, start, verify_start, lease.owns_control)
    await_goals(zip(SIDES, arms), lease, duration + 6.0, "arm")
    for i, side in enumerate(SIDES):
        if not lease.owns_control():
            raise RuntimeError("Homing lease lost")
        ticket = actions.finger(i, 0.0)
        try:
            await_goals([(side, ticket)], lease, 6.0, "gripper")
        except (RuntimeError, TimeoutError):
            if lease.owns_control():
                try:
                    sample = joint_sample(node)
                    opening = joint_values(sample.name, sample.position, [FINGERS[i]])[0]
                    if lease.owns_control():
                        publishers[i].publish(Float64(data=opening))
                except (ValueError, TimeoutError) as exc:
                    node.get_logger().error(f"Gripper hold unavailable: {exc}")
            raise


def home(node, final_mode):
    manager = node.create_client(ListControllers, "/controller_manager/list_controllers")
    if not manager.wait_for_service(timeout_sec=5.0):
        raise RuntimeError("Controller manager unavailable")
    listing = wait(manager.call_async(ListControllers.Request()))
    active = {c.name for c in listing.controller if c.state == "active"}
    required = {
        "joint_state_broadcaster",
        *(
            s + k
            for s in SIDES
            for k in (
                "_mit_controller",
                "_joint_trajectory_controller",
                "_gripper_controller",
            )
        ),
    }
    if required - active:
        raise RuntimeError(f"Homing requires active controllers: {sorted(required - active)}")
    actions = ActionClients(node)
    lease = ControlLease(node, "bringup")
    if not lease.acquire_client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError("Control gateway unavailable")
    # Building the mesh trees can outlast a lease on this host. Only measured
    # path validation and execution require ownership.
    mode_node = rclpy.create_node("openarm_home_mode")
    try:
        checker = CollisionCheck(online_model(mode_node))
        reply = lease.acquire_after_parking()
        if not reply.granted:
            raise RuntimeError(f"Homing refused: control held by {reply.current_owner}")
        try:
            move_home(mode_node, actions, lease, checker)
            if final_mode == "gravity":
                if not lease.owns_control():
                    raise RuntimeError("Homing lease lost before restoring gravity")
                switch_mode(mode_node, "gravity", lease)
        except (ValueError, RuntimeError, TimeoutError, KeyboardInterrupt):
            try:
                if not actions.finish(lease):
                    node.get_logger().error("Homing cleanup or release unconfirmed")
            except (TimeoutError, RuntimeError) as exc:
                node.get_logger().error(f"Homing release unconfirmed: {exc}")
            raise
        if not actions.finish(lease):
            raise RuntimeError("Homing cleanup or release unconfirmed")
    finally:
        mode_node.destroy_node()
    node.get_logger().info("Startup homing complete")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--control-mode", choices=("impedance", "gravity"), default="impedance")
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("openarm_home")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = Thread(target=executor.spin)
    worker.start()
    try:
        home(node, args.control_mode)
    except (ValueError, RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        raise SystemExit(1) from None
    finally:
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
