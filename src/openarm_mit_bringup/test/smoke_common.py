# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
import os
import re
import tempfile
import signal
import subprocess
import time

from openarm_control_msgs.msg import ControlOwner
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile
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


def wait_for_idle(node):
    after = node.get_clock().now()
    owners = []
    sub = node.create_subscription(ControlOwner, '/openarm/control/owner', owners.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        until(node, 'mode switch release completed parking', lambda: owners and not owners[-1].owner
              and not owners[-1].parking and Time.from_msg(owners[-1].header.stamp, after.clock_type) >= after)
    finally:
        node.destroy_subscription(sub)


def service(node, service_type, name, timeout=30):
    client = node.create_client(service_type, name)
    if not client.wait_for_service(timeout_sec=timeout):
        raise TimeoutError(name)
    return client


def controllers(node, listing):
    response = result(node, listing.call_async(ListControllers.Request()))
    return {c.name: c for c in response.controller}


def require_fake_hardware(node):
    hardware = service(node, ListHardwareComponents, '/controller_manager/list_hardware_components')
    components = result(node, hardware.call_async(ListHardwareComponents.Request())).component
    if len(components) != 2 or any(h.plugin_name != 'mock_components/GenericSystem' or
                                   h.state.label != 'active' for h in components):
        raise RuntimeError(f'Expected two active GenericSystem components: {components}')


def wait_for_chain(node):
    # Generating the v2 description precedes creation of the manager.
    listing = service(node, ListControllers, '/controller_manager/list_controllers', timeout=120)
    expected = {'joint_state_broadcaster', *(side + suffix for side in ('left', 'right')
                for suffix in ('_mit_controller', '_joint_trajectory_controller', '_gripper_controller'))}
    until(node, 'waiting for seven active controllers',
          lambda: {n for n, c in controllers(node, listing).items() if c.state == 'active'} == expected, 35)
    require_fake_hardware(node)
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


def require_empty_domain(node):
    deadline = time.monotonic() + 2.
    while time.monotonic() < deadline:
        if any(name == "controller_manager" for name, _ in node.get_node_names_and_namespaces()):
            raise RuntimeError("Controller manager already present in smoke domain")
        for name, types in node.get_service_names_and_types():
            if 'controller_manager_msgs/srv/ListControllers' in types:
                raise RuntimeError(f'Controller manager already present: {name}')
        rclpy.spin_once(node, timeout_sec=0.05)


def check_exits(text, shutdown_offset, returncode):
    started, exits, unexpected = set(), {}, []
    for match in re.finditer(r'\[(?:INFO|ERROR)\] \[([^]]+)\]: process (.*)', text):
        name, event = match.groups()
        if event.startswith('started with pid'):
            started.add(name)
        elif event.startswith('has finished cleanly'):
            exits[name] = 0
        elif event.startswith('has died'):
            code = int(re.search(r'exit code (-?\d+)', event)[1])
            exits[name] = code
            if name.startswith('move_group-') and code == -11 and match.start() >= shutdown_offset:
                print(f'KNOWN FAILURE {name}: SIGSEGV during shutdown')
            else:
                unexpected.append((name, code))
    print(f'launch exit={returncode}, child exits={exits}', flush=True)
    missing = started - exits.keys()
    if returncode != 0 or unexpected or missing:
        raise AssertionError(f'launch={returncode}, abnormal exits={unexpected}, missing exits={missing}')


def run_smoke(launch_file, domain, description, check, control_mode="impedance", launch_args=()):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--arm-type', choices=['v1.0', 'v2.0'], default='v1.0')
    parser.add_argument('--domain', type=int, default=domain)
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    rclpy.init()
    node = rclpy.create_node('mit_smoke_test')
    try:
        require_empty_domain(node)
        with tempfile.TemporaryFile(mode='w+b') as output:
            launch = subprocess.Popen(['ros2', 'launch', 'openarm_mit_bringup', launch_file, 'rviz:=false',
                'use_fake_hardware:=true', 'control_mode:=' + control_mode, 'arm_type:=' + args.arm_type,
                *launch_args], start_new_session=True, stdout=output, stderr=subprocess.STDOUT,
                env={**os.environ, 'RCUTILS_COLORIZED_OUTPUT': '0'})
            try:
                if 'home:=false' not in launch_args:
                    owners = []
                    sub = node.create_subscription(ControlOwner, '/openarm/control/owner',
                        owners.append, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                    def homed():
                        if launch.poll() is not None:
                            raise RuntimeError(f'launch exited during startup: {launch.returncode}')
                        return (any(m.owner == 'bringup' for m in owners) and not owners[-1].owner
                                and not owners[-1].parking)

                    until(node, 'startup homing lease and completed parking', homed, timeout=150)
                    node.destroy_subscription(sub)
                check(node, args.arm_type)
            finally:
                shutdown_offset = os.fstat(output.fileno()).st_size
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()
                output.seek(0)
                data = output.read()
                text = data.decode(errors='replace')
                print(text, flush=True)
                check_exits(text, len(data[:shutdown_offset].decode(errors='replace')), launch.returncode)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        subprocess.run(['ros2', 'daemon', 'stop'], timeout=30, check=True)
