#!/usr/bin/python3
"""Activate the configured OpenArm hardware before starting controllers."""

import argparse
import time

import rclpy
from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import SetHardwareComponentState
from lifecycle_msgs.msg import State
from rclpy.qos import DurabilityPolicy, QoSProfile


def activate(node, components):
    states = {}

    def activity(msg):
        states.clear()
        states.update((hw.name, hw.state.id) for hw in msg.hardware_components)

    node.create_subscription(ControllerManagerActivity, "/controller_manager/activity", activity,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = node.create_client(SetHardwareComponentState, "/controller_manager/set_hardware_component_state")
    discovery = time.monotonic() + 10.0
    while not all(states.get(name) == State.PRIMARY_STATE_INACTIVE for name in components):
        if time.monotonic() >= discovery:
            raise TimeoutError(f"Hardware did not start INACTIVE: {states}")
        rclpy.spin_once(node, timeout_sec=0.05)
    if not client.wait_for_service(timeout_sec=max(0., discovery - time.monotonic())):
        raise TimeoutError("Hardware activation service unavailable")

    pending = list(components)
    deadline = time.monotonic() + 2.0
    while pending:
        # Allow INACTIVE read cycles to collect feedback before the first attempt and each retry.
        time.sleep(min(0.05, max(0., deadline - time.monotonic())))
        if time.monotonic() >= deadline:
            break
        replies = {name: client.call_async(SetHardwareComponentState.Request(
            name=name, target_state=State(id=State.PRIMARY_STATE_ACTIVE))) for name in pending}
        for name, future in replies.items():
            rclpy.spin_until_future_complete(node, future, timeout_sec=max(0., deadline - time.monotonic()))
            if future.done():
                reply = future.result()
                if reply.ok and reply.state.id == State.PRIMARY_STATE_ACTIVE:
                    pending.remove(name)
    if pending:
        raise TimeoutError(f"Hardware activation timed out: {', '.join(pending)}. "
                           "See OpenArmHW 'missing fresh/ready feedback' for joint names.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('components', nargs='+')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node("openarm_hardware_activation")
    try:
        activate(node, args.components)
    except TimeoutError as exc:
        node.get_logger().error(str(exc))
        raise SystemExit(1) from None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
