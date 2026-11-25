# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Launch and exercise both arms on GenericSystem in a private ROS domain."""

import argparse
import os
import signal
import subprocess
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


MIT = 'left_mit_controller'
JTC = 'left_joint_trajectory_controller'
JOINTS = [f'openarm_left_joint{i}' for i in range(1, 8)]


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


def check(node):
    def manager(service, name):
        client = node.create_client(service, '/controller_manager/' + name)
        assert client.wait_for_service(timeout_sec=30), name
        return client

    hardware = manager(ListHardwareComponents, 'list_hardware_components')
    listing = manager(ListControllers, 'list_controllers')
    switching = manager(SwitchController, 'switch_controller')

    def controllers():
        response = result(node, listing.call_async(ListControllers.Request()))
        return {c.name: c for c in response.controller}

    def switch(start=(), stop=()):
        request = SwitchController.Request(activate_controllers=list(start),
                                           deactivate_controllers=list(stop),
                                           strictness=SwitchController.Request.STRICT)
        response = result(node, switching.call_async(request))
        assert response.ok, response.message

    expected = {'joint_state_broadcaster', *(side + suffix for side in ('left', 'right')
                for suffix in ('_mit_controller', '_joint_trajectory_controller', '_gripper_controller'))}
    until(node, 'waiting for seven active controllers',
          lambda: {n for n, c in controllers().items() if c.state == 'active'} == expected, 35)
    components = result(node, hardware.call_async(ListHardwareComponents.Request())).component
    assert len(components) == 2 and all(h.plugin_name == 'mock_components/GenericSystem' and
                                        h.state.label == 'active' for h in components), components
    chain = controllers()
    for side in ('left', 'right'):
        mit = side + '_mit_controller'
        jtc = chain[side + '_joint_trajectory_controller']
        refs = {f'{mit}/openarm_{side}_joint{i}/{kind}' for i in range(1, 8)
                for kind in ('position', 'velocity', 'acceleration')}
        assert chain[mit].is_chained and set(jtc.claimed_interfaces) == refs, jtc
        assert len(chain[mit].claimed_interfaces) == 35
    print('Both GenericSystems and all seven controllers active; each JTC claims 21 MIT references.')
    subprocess.run(['ros2', 'control', 'list_controllers', '--chained-interfaces'], check=True, timeout=15)

    state = {}
    measured = {}
    stamp = 0

    def read_state(msg):
        nonlocal stamp
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        state.update({name: dict(zip(joint.interface_names, joint.values))
                      for name, joint in zip(msg.joint_names, msg.interface_values)})

    node.create_subscription(DynamicJointState, f'/{MIT}/controller_state', read_state, 1)
    node.create_subscription(JointState, '/joint_states',
                             lambda msg: measured.update(zip(msg.name, msg.position)), qos_profile_sensor_data)

    def field(key):
        return [state[j][key] for j in JOINTS]

    def param(name, value):
        subprocess.run(['ros2', 'param', 'set', '--timeout', '10', f'/{MIT}', name, str(value)],
                       check=True, timeout=15)

    until(node, 'initial MIT telemetry', lambda: len(state) == 7 and JOINTS[3] in measured)
    # Isolate gravity from the constant friction bias at zero measured speed.
    param('friction_scale', 0.0)
    param('gravity_scale', 0.0)
    until(node, 'all feedforward scales disabled', lambda: max(map(abs, field('effort'))) < 1e-8)
    param('gravity_scale', 1.0)
    until(node, 'gravity at rest', lambda: max(map(abs, field('effort'))) > 1e-3)
    initial_gravity = field('effort')

    target = [0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0]
    client = ActionClient(node, FollowJointTrajectory, f'/{JTC}/follow_joint_trajectory')
    assert client.wait_for_server(timeout_sec=5)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = JOINTS
    goal.trajectory.points = [JointTrajectoryPoint(positions=target, velocities=[0.0] * 7,
                                                   accelerations=[0.0] * 7, time_from_start=Duration(sec=2))]
    handle = result(node, client.send_goal_async(goal))
    assert handle.accepted
    action = result(node, handle.get_result_async())
    assert action.status == GoalStatus.STATUS_SUCCEEDED and action.result.error_code == 0, action.result
    until(node, 'trajectory feedback at goal', lambda: all(abs(measured[j] - q) < 1e-5
          for j, q in zip(JOINTS, target)) and abs(field('feedback/position')[3] - 0.5) < 1e-5)
    final_gravity = field('effort')
    assert max(abs(b - a) for a, b in zip(initial_gravity, final_gravity)) > 0.05
    print(f'Action SUCCEEDED, joint4={measured[JOINTS[3]]:.6f} rad; gravity [Nm] at both poses:')
    print(initial_gravity, final_gravity, sep='\n')

    switch(stop=[JTC])
    assert controllers()[MIT].state == 'active' and not controllers()[MIT].is_chained
    direct = node.create_publisher(JointTrajectoryPoint, f'/{MIT}/reference', 1)
    until(node, 'direct reference subscription', lambda: direct.get_subscription_count() == 1)
    target[3] = 0.25
    direct.publish(JointTrajectoryPoint(positions=target))
    until(node, 'direct position command', lambda: abs(measured[JOINTS[3]] - 0.25) < 1e-5
          and field('reference/position') == target)
    assert field('reference/velocity') == field('reference/acceleration') == [0.0] * 7
    gains = [65.0, 64.0, 63.0, 55.0, 9.0, 8.0, 7.0]
    param('stiffness', gains)
    until(node, 'seven updated kp commands', lambda: field('kp') == gains)
    print(f'Direct reference joint4={measured[JOINTS[3]]:.6f} rad; kp={field("kp")}')

    # Inactive input must not replay when the controller resumes holding position.
    switch(stop=[MIT])
    direct.publish(JointTrajectoryPoint(positions=[0.0] * 7))
    activation_time = node.get_clock().now().nanoseconds
    switch(start=[MIT])
    until(node, 'fresh state after reactivation', lambda: stamp >= activation_time)
    assert field('reference/position') == target
    print('PASS: reactivation holds the measured pose and discards the inactive reference.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm-type', choices=['v1.0', 'v2.0'], default='v2.0')
    parser.add_argument('--domain', type=int, default=188)
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    launch = subprocess.Popen(['ros2', 'launch', 'openarm_mit_controller', 'openarm_mit.bimanual.launch.py',
                               'use_fake_hardware:=true', 'arm_type:=' + args.arm_type], start_new_session=True)
    try:
        rclpy.init()
        node = rclpy.create_node('mit_smoke_test')
        try:
            check(node)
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


if __name__ == '__main__':
    main()
