# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Plan and execute arm and gripper goals through move_group on fake hardware."""

from math import acos, dist

from action_msgs.msg import GoalStatus, GoalStatusArray
from builtin_interfaces.msg import Duration
from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_action_status_default
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

from openarm_mit_bringup.openarm_mode import switch_mode
from smoke_common import result, run_smoke, service, until, wait_for_chain


LEFT = [f'openarm_left_joint{i}' for i in range(1, 8)]
RIGHT = [f'openarm_right_joint{i}' for i in range(1, 8)]


def joint_goal(joints, positions):
    return Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=value, tolerance_above=0.0001,
                        tolerance_below=0.0001, weight=1.0) for name, value in zip(joints, positions)])


def pose_goal(link, stamped):
    region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])],
                            primitive_poses=[stamped.pose])
    return Constraints(position_constraints=[PositionConstraint(
        header=stamped.header, link_name=link, constraint_region=region, weight=1.0)],
        orientation_constraints=[OrientationConstraint(
            header=stamped.header, link_name=link, orientation=stamped.pose.orientation,
            absolute_x_axis_tolerance=0.005, absolute_y_axis_tolerance=0.005,
            absolute_z_axis_tolerance=0.005, weight=1.0)])


def check(node):
    wait_for_chain(node)
    move = ActionClient(node, MoveGroup, '/move_action')
    assert move.wait_for_server(timeout_sec=30), '/move_action'
    descriptions = []
    for name in ('/robot_state_publisher', '/controller_manager', '/move_group'):
        client = AsyncParameterClient(node, name)
        assert client.wait_for_services(timeout_sec=5), name
        reply = result(node, client.get_parameters(['robot_description']))
        descriptions.append(reply.values[0].string_value)
    assert descriptions[0] and descriptions[0] == descriptions[1] == descriptions[2]
    print(f'Identical robot_description on all three nodes ({len(descriptions[0])} characters).')

    measured = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda msg: measured.update(zip(msg.name, msg.position)), qos_profile_sensor_data)
    wheels = {f'{end}_{side}_wheel_joint' for end in ('front', 'rear') for side in ('left', 'right')}
    until(node, 'arm and passive wheel states', lambda: set(LEFT + RIGHT) | wheels <= measured.keys())
    assert all(measured[j] == 0.0 for j in wheels)

    validity = service(node, GetStateValidity, '/check_state_validity')
    request = GetStateValidity.Request()
    request.robot_state.is_diff = True
    assert result(node, validity.call_async(request)).valid, 'initial state is in collision'
    request.robot_state.joint_state = JointState(name=['openarm_right_joint2'], position=[-0.2])
    reply = result(node, validity.call_async(request))
    contacts = [{c.contact_body_1, c.contact_body_2} for c in reply.contacts]
    assert not reply.valid and {'rack_link', 'openarm_right_link7'} in contacts, contacts
    print('Four parked wheels present. MoveIt detects right wrist contact with the rack.')

    # /move_action can accept requests before MoveIt's controller client discovers the JTC.
    # Probe that connection at the measured pose before sending the first moving goal.
    execution = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
    assert execution.wait_for_server(timeout_sec=10), '/execute_trajectory'
    hold = ExecuteTrajectory.Goal(controller_names=['left_joint_trajectory_controller'])
    hold.trajectory.joint_trajectory.joint_names = LEFT
    hold.trajectory.joint_trajectory.points = [JointTrajectoryPoint(
        positions=[measured[j] for j in LEFT], time_from_start=Duration(nanosec=100_000_000))]

    def holding():
        handle = result(node, execution.send_goal_async(hold))
        assert handle.accepted, 'MoveIt rejected the stationary readiness goal'
        reply = result(node, handle.get_result_async())
        code = reply.result.error_code.val
        if code == MoveItErrorCodes.CONTROL_FAILED:
            return False
        assert reply.status == GoalStatus.STATUS_SUCCEEDED and code == MoveItErrorCodes.SUCCESS, code
        return True

    until(node, 'MoveIt failed to execute the measured hold through the left JTC', holding, timeout=10)

    switch_mode(node, 'gravity')
    initial = [measured[j] for j in LEFT]
    target = initial.copy()
    target[3] += 0.4
    hold.trajectory.joint_trajectory.points = [
        JointTrajectoryPoint(positions=initial),
        JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=5))]
    tracking = []
    def sample_gravity(msg):
        i = msg.joint_names.index(LEFT[3])
        tracking.append((msg.reference.positions[i], msg.feedback.positions[i]))
    state_sub = node.create_subscription(JointTrajectoryControllerState,
        '/left_joint_trajectory_controller/controller_state', sample_gravity, 1)
    statuses = set()
    status_sub = node.create_subscription(GoalStatusArray,
        '/left_joint_trajectory_controller/follow_joint_trajectory/_action/status',
        lambda msg: statuses.update(s.status for s in msg.status_list), qos_profile_action_status_default)
    moving = result(node, execution.send_goal_async(hold))
    assert moving.accepted
    reply = result(node, moving.get_result_async(), timeout=12.)
    assert reply.status == GoalStatus.STATUS_ABORTED and reply.result.error_code.val == MoveItErrorCodes.CONTROL_FAILED, reply
    until(node, 'JTC aborted the missed gravity target', lambda: GoalStatus.STATUS_ABORTED in statuses)
    node.destroy_subscription(state_sub)
    node.destroy_subscription(status_sub)
    assert tracking and max(ref for ref, _ in tracking) >= target[3] - .001
    assert max(abs(q - initial[3]) for _, q in tracking) < 1e-5
    print(f'Gravity tracking: {len(tracking)} JTC samples, reference reached {target[3]:.3f}, '
          f'feedback stayed {initial[3]:.3f}; JTC aborted, MoveIt CONTROL_FAILED.', flush=True)
    switch_mode(node, 'impedance')

    def execute(group, constraints):
        goal = MoveGroup.Goal()
        goal.request.group_name = group
        goal.request.pipeline_id = 'ompl'
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [constraints]
        goal.request.allowed_planning_time = 5.0
        goal.request.num_planning_attempts = 3
        goal.request.max_velocity_scaling_factor = 0.2
        goal.request.max_acceleration_scaling_factor = 0.2
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        handle = result(node, move.send_goal_async(goal))
        assert handle.accepted, group
        reply = result(node, handle.get_result_async(), timeout=30)
        code = reply.result.error_code.val
        assert reply.status == GoalStatus.STATUS_SUCCEEDED and code == MoveItErrorCodes.SUCCESS, (group, code)
        trajectory = reply.result.planned_trajectory.joint_trajectory
        assert len(trajectory.points) >= 2, group
        print(f'{group} planned and executed {len(trajectory.points)} trajectory points.')
        return dict(zip(trajectory.joint_names, trajectory.points[-1].positions))

    samples = []

    def reference(msg):
        joint = msg.interface_values[msg.joint_names.index(LEFT[3])]
        samples.append((joint.values[joint.interface_names.index('reference/position')],
                        joint.values[joint.interface_names.index('reference/velocity')]))

    sub = node.create_subscription(DynamicJointState, '/left_mit_controller/controller_state', reference, 1)
    targets = [-0.10, -0.15, 0.08, 0.45, 0.0, 0.0, 0.0]
    execute('left_arm', joint_goal(LEFT, targets))
    until(node, 'left arm joint feedback', lambda: all(abs(measured[j] - q) < 0.01 for j, q in zip(LEFT, targets)))
    node.destroy_subscription(sub)
    moving = [(q, v) for q, v in samples if 0.01 < q < targets[3] - 0.01 and abs(v) > 0.001]
    positions = [q for q, v in moving]
    assert moving and max(positions) - min(positions) > 0.1, 'left MIT joint4 interpolation'
    print('Left arm feedback:', [round(measured[j], 6) for j in LEFT])
    print(f'Left MIT joint4 moving reference: {min(positions):.4f}..{max(positions):.4f} rad, '
          f'peak sampled speed {max(abs(v) for q, v in moving):.4f} rad/s.')

    fk = service(node, GetPositionFK, '/compute_fk')
    tip = 'openarm_right_hand'

    def right_pose(positions):
        request = GetPositionFK.Request()
        request.header.frame_id = 'base_footprint'
        request.fk_link_names = [tip]
        request.robot_state.is_diff = True
        request.robot_state.joint_state = JointState(name=RIGHT, position=positions)
        reply = result(node, fk.call_async(request))
        assert reply.error_code.val == MoveItErrorCodes.SUCCESS, reply.error_code
        return reply.pose_stamped[0]

    desired = right_pose([0.10, 0.20, -0.10, 0.50, 0.10, 0.10, 0.0])
    endpoint = execute('right_arm', pose_goal(tip, desired))
    until(node, 'right arm joint feedback', lambda: all(abs(measured[j] - q) < 0.001 for j, q in endpoint.items()))
    actual = right_pose([measured[j] for j in RIGHT]).pose
    p, q = actual.position, desired.pose.position
    a, b = actual.orientation, desired.pose.orientation
    distance = dist((p.x, p.y, p.z), (q.x, q.y, q.z))
    angle = 2 * acos(min(1.0, abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w)))
    assert distance < 0.002 and angle < 0.015, (distance, angle)
    print(f'Right arm measured FK error: {distance:.6f} m, {angle:.6f} rad.')

    finger = 'openarm_left_finger_joint1'
    opening = 0.025
    statuses = set()
    node.create_subscription(GoalStatusArray, '/left_gripper_controller/gripper_cmd/_action/status',
                             lambda msg: statuses.update(s.status for s in msg.status_list),
                             qos_profile_action_status_default)
    execute('left_gripper', joint_goal([finger], [opening]))
    until(node, 'left gripper joint feedback', lambda: abs(measured[finger] - opening) < 0.001)
    until(node, 'MoveIt GripperCommand success', lambda: GoalStatus.STATUS_SUCCEEDED in statuses)
    print(f'Left gripper feedback: {measured[finger]:.6f}. PASS')


if __name__ == '__main__':
    run_smoke('openarm_mit_moveit.launch.py', 191, __doc__, check)
