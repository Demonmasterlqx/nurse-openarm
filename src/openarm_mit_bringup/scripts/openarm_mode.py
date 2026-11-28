#!/usr/bin/python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
from contextlib import ExitStack
import time

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager.controller_manager_services import service_caller
from controller_manager_msgs.srv import ListControllers, SwitchController
from openarm_command_gateway.gateway import SIDES, measured_holds
from openarm_control_msgs.srv import SetControlMode
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def spin_until(node, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    return condition()


def align_references(node, chain, resources):
    pubs, direct, references = {}, {}, {}
    for side in SIDES:
        jtc = f"/{side}_joint_trajectory_controller"
        if chain[side + "_mit_controller"].is_chained:
            pubs[side] = node.create_publisher(JointTrajectory, jtc + "/joint_trajectory", 1)
            resources.callback(node.destroy_publisher, pubs[side])
            sub = node.create_subscription(
                JointTrajectoryControllerState,
                jtc + "/controller_state",
                lambda msg, s=side: references.update({s: msg}),
                1,
            )
            resources.callback(node.destroy_subscription, sub)
        else:
            direct[side] = node.create_publisher(
                JointTrajectoryPoint, f"/{side}_mit_controller/reference", 1
            )
            resources.callback(node.destroy_publisher, direct[side])
    if not spin_until(
        node, lambda: all(p.get_subscription_count() for p in [*pubs.values(), *direct.values()])
    ):
        raise TimeoutError("Reference subscribers unavailable")
    ok, msg = wait_for_message(
        JointState, node, "/joint_states", qos_profile=qos_profile_sensor_data, time_to_wait=2.0
    )
    if not ok:
        raise TimeoutError("Missing /joint_states")
    holds = measured_holds(msg, node.get_clock().now())
    if holds is None:
        raise RuntimeError("Cannot align references without fresh, complete joint positions")
    sent = node.get_clock().now()
    for side, hold in holds.items():
        if side in direct:
            direct[side].publish(hold.points[0])
        else:
            pubs[side].publish(hold)

    def aligned():
        return all(
            s in references
            and Time.from_msg(references[s].header.stamp, sent.clock_type) >= sent
            and references[s].reference.positions == holds[s].points[0].positions
            for s in SIDES
            if s not in direct
        )

    if not spin_until(node, aligned):
        raise TimeoutError("JTC did not confirm measured hold reference")
    for pub in direct.values():
        if not pub.wait_for_all_acked(Duration(seconds=1)):
            raise TimeoutError("MIT did not receive measured reference")


def set_control_law(node, mode, chain, resources):
    clients, actual = {}, {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for side in SIDES:
        clients[side] = node.create_client(
            SetControlMode, f"/{side}_mit_controller/set_control_mode"
        )
        resources.callback(node.destroy_client, clients[side])
        sub = node.create_subscription(
            String,
            f"/{side}_mit_controller/control_mode",
            lambda msg, s=side: actual.update({s: msg.data}),
            qos,
        )
        resources.callback(node.destroy_subscription, sub)
    missing = [
        s
        for s, c in clients.items()
        if not c.wait_for_service(timeout_sec=5.0) or chain[s + "_mit_controller"].state != "active"
    ]
    if missing:
        raise RuntimeError(f"Unavailable MIT controllers: {', '.join(missing)}")
    if not spin_until(node, lambda: len(actual) == 2):
        raise TimeoutError(f"Missing MIT mode feedback: {actual}")
    if all(v == mode for v in actual.values()):
        node.get_logger().info(f"left={mode}, right={mode}")
        return
    if mode == "impedance":
        align_references(node, chain, resources)
    replies = {s: c.call_async(SetControlMode.Request(mode=mode)) for s, c in clients.items()}
    spin_until(
        node,
        lambda: all(
            f.done() and (not f.result().success or actual[s] == mode) for s, f in replies.items()
        ),
    )
    outcomes = {
        s: ("timeout" if not f.done() else f.result().message) + f" (actual={actual[s]})"
        for s, f in replies.items()
    }
    if any(not f.done() or not f.result().success or actual[s] != mode for s, f in replies.items()):
        raise RuntimeError(str(outcomes))
    node.get_logger().info(str(outcomes))


def switch_mode(node, mode):
    listing = service_caller(
        node,
        "/controller_manager/list_controllers",
        ListControllers,
        ListControllers.Request(),
        service_timeout=5.0,
        call_timeout=5.0,
        max_attempts=1,
    )
    chain = {c.name: c for c in listing.controller}
    if mode in ("gravity", "impedance"):
        with ExitStack() as resources:
            set_control_law(node, mode, chain, resources)
        return
    names = [s + "_joint_trajectory_controller" for s in SIDES]
    states = [chain[n].state for n in names]
    if states[0] != states[1] or states[0] not in ("inactive", "active"):
        raise RuntimeError(f"JTC states: {dict(zip(SIDES, states))}")
    activate = mode == "trajectory"
    if (states[0] == "active") == activate:
        node.get_logger().info(f"Both arms already in {mode}")
        return
    request = SwitchController.Request(
        activate_controllers=names if activate else [],
        deactivate_controllers=[] if activate else names,
        strictness=SwitchController.Request.STRICT,
        activate_asap=True,
        timeout=Duration(seconds=3).to_msg(),
    )
    response = service_caller(
        node,
        "/controller_manager/switch_controller",
        SwitchController,
        request,
        service_timeout=5.0,
        call_timeout=5.0,
        max_attempts=1,
    )
    if not response.ok:
        raise RuntimeError(response.message)
    node.get_logger().info(f"Switched to {mode}")


def main():
    parser = argparse.ArgumentParser(description="Switch both OpenArm controllers together")
    parser.add_argument("mode", choices=["trajectory", "teleop", "gravity", "impedance"])
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("openarm_mode")
    try:
        switch_mode(node, args.mode)
    except (RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        raise SystemExit(1) from None
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
