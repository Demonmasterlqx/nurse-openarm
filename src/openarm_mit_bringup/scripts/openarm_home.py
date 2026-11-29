#!/usr/bin/python3
"""Return both arms and grippers to zero under the bringup lease."""

import argparse
from threading import Thread
import time

from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from openarm_command_gateway.gateway import measured_holds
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
        goals.append(FollowJointTrajectory.Goal(trajectory=trajectory))
    return goals, duration


def await_goals(tickets, lease, timeout):
    deadline = time.monotonic() + timeout
    while tickets:
        if not lease.owns_control():
            raise RuntimeError("Homing lease lost")
        if time.monotonic() >= deadline:
            raise TimeoutError("Homing action result timed out")
        tickets = [ticket for ticket in tickets if ticket.poll() is None]
        if tickets:
            time.sleep(0.01)


def move_home(node, actions, lease):
    switch_mode(node, "impedance", lease)
    ok, msg = wait_for_message(
        JointState, node, "/joint_states", qos_profile=qos_profile_sensor_data, time_to_wait=2.0
    )
    if not ok:
        raise TimeoutError("Missing /joint_states for homing")
    holds = measured_holds(msg, node.get_clock().now())
    if holds is None:
        raise ValueError("Homing requires fresh, complete arm positions")
    goals, duration = home_goals(holds)
    node.get_logger().info(f"Homing both arms in {duration:.2f} s, then closing grippers")
    start = common_start(node.get_clock())
    arms = actions.send_arm_goals(goals, start, lease.owns_control)
    await_goals(arms, lease, duration + 6.0)
    for i in range(len(SIDES)):
        if not lease.owns_control():
            raise RuntimeError("Homing lease lost")
        ticket = actions.finger(i, 0.0)
        await_goals([ticket], lease, 6.0)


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
    mode_node = rclpy.create_node("openarm_home_mode")
    try:
        reply = lease.acquire_after_parking()
        if not reply.granted:
            raise RuntimeError(f"Homing refused: control held by {reply.current_owner}")
        try:
            move_home(mode_node, actions, lease)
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
