# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
import os
import signal
import subprocess
import time

from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
import rclpy


def result(node, future, timeout=10):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError('ROS request timed out')
    return future.result()


def until(node, description, condition, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        rclpy.spin_once(node, timeout_sec=0.05)
    raise AssertionError(description)


def service(node, service_type, name):
    client = node.create_client(service_type, name)
    assert client.wait_for_service(timeout_sec=30), name
    return client


def controllers(node, listing):
    response = result(node, listing.call_async(ListControllers.Request()))
    return {c.name: c for c in response.controller}


def wait_for_chain(node):
    listing = service(node, ListControllers, '/controller_manager/list_controllers')
    expected = {'joint_state_broadcaster', *(side + suffix for side in ('left', 'right')
                for suffix in ('_mit_controller', '_joint_trajectory_controller', '_gripper_controller'))}
    until(node, 'waiting for seven active controllers',
          lambda: {n for n, c in controllers(node, listing).items() if c.state == 'active'} == expected, 35)
    hardware = service(node, ListHardwareComponents, '/controller_manager/list_hardware_components')
    components = result(node, hardware.call_async(ListHardwareComponents.Request())).component
    assert len(components) == 2 and all(h.plugin_name == 'mock_components/GenericSystem' and
                                        h.state.label == 'active' for h in components), components
    chain = controllers(node, listing)
    for side in ('left', 'right'):
        mit = side + '_mit_controller'
        jtc = chain[side + '_joint_trajectory_controller']
        refs = {f'{mit}/openarm_{side}_joint{i}/{kind}' for i in range(1, 8)
                for kind in ('position', 'velocity', 'acceleration')}
        assert chain[mit].is_chained and set(jtc.claimed_interfaces) == refs, jtc
        assert len(chain[mit].claimed_interfaces) == 35
        gripper = chain[side + '_gripper_controller']
        assert gripper.type == 'openarm_gripper_controller/GripperController'
        assert set(gripper.claimed_interfaces) == {
            f'openarm_{side}_finger_joint1/{kind}' for kind in ('position', 'kp', 'kd', 'effort')}
    assert set(chain) == expected
    print('Both GenericSystems and all seven controllers active; each JTC claims 21 MIT references.')
    return listing


def run_smoke(launch_file, domain, description, check, control_mode="impedance"):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--arm-type', choices=['v1.0', 'v2.0'], default='v1.0')
    parser.add_argument('--domain', type=int, default=domain)
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    launch = subprocess.Popen(['ros2', 'launch', 'openarm_mit_bringup', launch_file, 'rviz:=false',
                               'use_fake_hardware:=true', 'control_mode:=' + control_mode,
                               'arm_type:=' + args.arm_type], start_new_session=True)
    try:
        rclpy.init()
        node = rclpy.create_node('mit_smoke_test')
        try:
            check(node, args.arm_type)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    finally:
        launch.send_signal(signal.SIGINT)
        try:
            launch.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
            launch.wait()
        subprocess.run(['ros2', 'daemon', 'stop'], timeout=10, check=True)
