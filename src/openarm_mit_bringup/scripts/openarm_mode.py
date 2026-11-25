#!/usr/bin/python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse

import rclpy
from controller_manager.controller_manager_services import service_caller
from controller_manager_msgs.srv import SwitchController
from rclpy.duration import Duration

CONTROLLERS = {
    "trajectory": [
        f"{side}_{kind}_controller"
        for side in ("left", "right")
        for kind in ("joint_trajectory", "gripper")
    ],
    "teleop": [f"{side}_gripper_forward_controller" for side in ("left", "right")],
}


def switch_mode(node, mode):
    previous = "trajectory" if mode == "teleop" else "teleop"
    request = SwitchController.Request(
        activate_controllers=CONTROLLERS[mode],
        deactivate_controllers=CONTROLLERS[previous],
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
    parser = argparse.ArgumentParser(
        description="Switch both OpenArm controllers together"
    )
    parser.add_argument("mode", choices=CONTROLLERS)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("openarm_mode")
    try:
        switch_mode(node, args.mode)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
