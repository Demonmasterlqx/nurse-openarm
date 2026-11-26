#!/usr/bin/python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse

import rclpy
from controller_manager.controller_manager_services import service_caller
from controller_manager_msgs.srv import SwitchController
from openarm_control_msgs.srv import SetControlMode
from rclpy.duration import Duration

CONTROLLERS = {
    "trajectory": [f"{side}_joint_trajectory_controller" for side in ("left", "right")],
    "teleop": [],
}


def switch_mode(node, mode):
    if mode in ("gravity", "impedance"):
        for side in ("left", "right"):
            response = service_caller(
                node, f"/{side}_mit_controller/set_control_mode", SetControlMode,
                SetControlMode.Request(mode=mode), service_timeout=5.0,
                call_timeout=5.0, max_attempts=1,
            )
            if not response.success:
                raise RuntimeError(f"{side}: {response.message}")
        node.get_logger().info(f"Both arms accepted {mode}")
        return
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
    parser.add_argument("mode", choices=[*CONTROLLERS, "gravity", "impedance"])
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
