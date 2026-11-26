# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Launch and exercise both arms on GenericSystem in a private ROS domain."""

import subprocess

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import SwitchController
from openarm_mit_bringup.openarm_mode import switch_mode
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectoryPoint

from smoke_common import controllers, result, run_smoke, service, until, wait_for_chain


MIT = 'left_mit_controller'
JTC = 'left_joint_trajectory_controller'
JOINTS = [f'openarm_left_joint{i}' for i in range(1, 8)]


def check(node, arm_type):
    listing = wait_for_chain(node)
    switching = service(node, SwitchController, '/controller_manager/switch_controller')

    def switch(start=(), stop=()):
        request = SwitchController.Request(activate_controllers=list(start),
                                           deactivate_controllers=list(stop),
                                           strictness=SwitchController.Request.STRICT)
        response = result(node, switching.call_async(request))
        assert response.ok, response.message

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

    switch_mode(node, 'teleop')
    teleop = controllers(node, listing)
    for side in ('left', 'right'):
        mit = teleop[side + '_mit_controller']
        assert mit.state == 'active' and not mit.is_chained
        assert teleop[side + '_joint_trajectory_controller'].state == 'inactive'
        assert teleop[side + '_gripper_controller'].state == 'active'
    gripper = '/right_gripper_controller'
    state_fields = {}
    node.create_subscription(DynamicJointState, gripper + '/controller_state',
                             lambda msg: state_fields.update(zip(msg.interface_values[0].interface_names,
                                                                 msg.interface_values[0].values)), 1)
    finger_ref = node.create_publisher(Float64, gripper + '/reference', 1)
    until(node, 'gripper reference subscription', lambda: finger_ref.get_subscription_count() == 1)
    endpoint, error = (0.044, 0.011) if arm_type == 'v1.0' else (-0.7854, 0.19635)
    finger_ref.publish(Float64(data=2 * endpoint))
    until(node, 'gripper reaches its URDF limit', lambda: state_fields.get('goal') == endpoint
          and state_fields['allowed_error'] == error and abs(state_fields['feedback/position'] - endpoint) < 1e-6)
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
    switch_mode(node, 'trajectory')
    wait_for_chain(node)
    print('PASS: reactivation holds the measured pose and discards the inactive reference.')


if __name__ == '__main__':
    run_smoke('openarm_mit.bimanual.launch.py', 188, __doc__, check)
