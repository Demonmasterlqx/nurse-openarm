# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Launch and exercise both arms on GenericSystem in a private ROS domain."""

import subprocess
import time
from xml.etree import ElementTree as ET

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
from controller_manager_msgs.srv import SwitchController
from openarm_control_msgs.msg import ControlOwner
from openarm_control_msgs.srv import AcquireControl, ReleaseControl
from rclpy.wait_for_message import wait_for_message
from openarm_mit_bringup.openarm_mode import switch_mode
from openarm_mit_bringup.robot_model import POSE_TOLERANCE
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from smoke_common import wait_for_idle, controllers, result, run_smoke, service, until, wait_for_chain


MIT = 'left_mit_controller'
JTC = 'left_joint_trajectory_controller'
JOINTS = [f'openarm_left_joint{i}' for i in range(1, 8)]


def check(node, arm_type):
    listing = wait_for_chain(node)
    switch_mode(node, 'trajectory')  # idempotent
    switching = service(node, SwitchController, '/controller_manager/switch_controller')

    def switch(start=(), stop=()):
        request = SwitchController.Request(activate_controllers=list(start),
                                           deactivate_controllers=list(stop),
                                           strictness=SwitchController.Request.STRICT)
        response = result(node, switching.call_async(request))
        assert response.ok, response.message

    subprocess.run(['ros2', 'control', 'list_controllers', '--chained-interfaces'], check=True, timeout=30)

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

    params = AsyncParameterClient(node, '/' + MIT)
    def param(name, value):
        reply = result(node, params.set_parameters_atomically([Parameter(name, value=value)])).result
        assert reply.successful, reply.reason

    until(node, 'initial MIT telemetry', lambda: len(state) == 7 and JOINTS[3] in measured)
    modes, right = {}, {}
    for side in ('left', 'right'):
        node.create_subscription(String, f'/{side}_mit_controller/control_mode',
                                 lambda msg, side=side: modes.update({side: msg.data}),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(DynamicJointState, '/right_mit_controller/controller_state',
                             lambda msg: right.update({name: dict(zip(j.interface_names, j.values))
                                 for name, j in zip(msg.joint_names, msg.interface_values)}), 1)

    def both_modes(mode):
        return modes == {'left': mode, 'right': mode}

    until(node, 'both arms started in gravity with zero kp', lambda:
          both_modes('gravity') and field('mode') == [1.0] * 7 and field('kp') == [0.0] * 7
          and len(right) == 7 and all(j['mode'] == 1 and j['kp'] == 0 for j in right.values()))
    # Move the JTC reference while gravity holds the measured pose.
    jtc_error = []

    def read_jtc_error(msg):
        jtc_error[:] = msg.error.positions

    node.create_subscription(JointTrajectoryControllerState, f'/{JTC}/controller_state', read_jtc_error, 1)
    client = ActionClient(node, FollowJointTrajectory, f'/{JTC}/follow_joint_trajectory')
    assert client.wait_for_server(timeout_sec=5)
    offset = [0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0]
    displacement = FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=JOINTS, points=[
        JointTrajectoryPoint(positions=offset, time_from_start=Duration(nanosec=200_000_000))]))
    handle = result(node, client.send_goal_async(displacement))
    assert handle.accepted
    action = result(node, handle.get_result_async())
    assert action.result.error_code == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
    # Re-establish an offset reference after JTC has aborted its action.
    topic = node.create_publisher(JointTrajectory, f'/{JTC}/joint_trajectory', 1)
    until(node, 'JTC topic connected', lambda: topic.get_subscription_count())
    topic.publish(displacement.trajectory)
    until(node, 'JTC reference displaced from gravity feedback', lambda:
          len(jtc_error) == 7 and abs(jtc_error[3] - offset[3]) < 1e-6)
    print('Chained gravity -> impedance, left JTC reference - feedback [rad]:', jtc_error)
    switch_mode(node, 'impedance')
    until(node, 'both arms in impedance, held JTC point applied', lambda:
          both_modes('impedance') and field('mode') == [0.0] * 7 and abs(measured[JOINTS[3]]) < 1e-6)
    wait_for_chain(node)
    # Isolate gravity from the constant friction bias at zero measured speed.
    param('friction_scale', 0.0)
    param('gravity_scale', 0.0)
    until(node, 'all feedforward scales disabled', lambda: max(map(abs, field('effort'))) < 1e-8)
    param('gravity_scale', 1.0)
    until(node, 'gravity at rest', lambda: max(map(abs, field('effort'))) > 1e-3)
    initial_gravity = field('effort')

    target = [0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0]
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

    # Exercise hardware command limiting through the chained action, bypassing MoveIt.
    ok, description = wait_for_message(String, node, '/robot_description', time_to_wait=5.,
        qos_profile=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    assert ok
    lower = float(ET.fromstring(description.data).find(f"joint[@name='{JOINTS[3]}']/limit").get('lower'))
    goal.trajectory.points[0].positions[3] = lower - 0.2
    assert not goal.goal_tolerance
    samples = []
    def sample_limit(msg):
        samples.append(msg.position[msg.name.index(JOINTS[3])])
    sub = node.create_subscription(JointState, '/joint_states', sample_limit, qos_profile_sensor_data)
    handle = result(node, client.send_goal_async(goal))
    assert handle.accepted
    outcome = result(node, handle.get_result_async())
    node.destroy_subscription(sub)
    assert outcome.result.error_code == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED, outcome.result
    assert lower - 1e-6 <= min(samples) < lower + 0.01, (lower, min(samples))
    print(f'JTC requested {lower-0.2:.4f}; minimum measured J4 {min(samples):.6f} rad', flush=True)

    acquire = service(node, AcquireControl, '/openarm/control/acquire')
    release = service(node, ReleaseControl, '/openarm/control/release')
    lease = result(node, acquire.call_async(AcquireControl.Request(owner='care_motion', lease_s=1.)))
    assert lease.granted
    goal.trajectory.points[0].positions[3] = 1.
    goal.trajectory.points[0].time_from_start = Duration(sec=4)
    handle = result(node, client.send_goal_async(goal))
    assert handle.accepted
    until(node, 'trajectory moving before expiry', lambda: measured[JOINTS[3]] > lower + 0.01)
    def take_lease():
        nonlocal lease
        lease = result(node, acquire.call_async(AcquireControl.Request(owner='vr', lease_s=2.)))
        return lease.granted
    until(node, 'lease transferred after expiry', take_lease)
    held_time = time.monotonic()
    until(node, 'hold applied', lambda: time.monotonic() > held_time + 0.15)
    held = measured[JOINTS[3]]
    until(node, 'observe expired lease hold', lambda: time.monotonic() > held_time + 0.65)
    assert held < 0.95 and abs(measured[JOINTS[3]] - held) < 1e-5, (held, measured[JOINTS[3]])
    release_sent = node.get_clock().now()
    assert result(node, release.call_async(ReleaseControl.Request(owner='vr', token=lease.token))).released

    owners = []
    node.create_subscription(ControlOwner, '/openarm/control/owner', owners.append,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    until(node, 'VR release parking complete', lambda: owners and not owners[-1].owner and not owners[-1].parking
          and Time.from_msg(owners[-1].header.stamp, release_sent.clock_type) >= release_sent)
    gripper = '/right_gripper_controller'
    state_fields = {}
    node.create_subscription(DynamicJointState, gripper + '/controller_state',
                             lambda msg: state_fields.update(zip(msg.interface_values[0].interface_names,
                                                                 msg.interface_values[0].values)), 1)
    finger_ref = node.create_publisher(Float64, gripper + '/reference', 1)
    until(node, 'gripper reference subscription', lambda: finger_ref.get_subscription_count() == 1)
    endpoint, error, kp = (0.044, 0.0036, 15.0) if arm_type == 'v1.0' else (-0.7854, 0.19635, 5.0)
    finger_ref.publish(Float64(data=2 * endpoint))
    until(node, 'gripper reaches its URDF limit', lambda: state_fields.get('goal') == endpoint
          and state_fields['kp'] == kp and state_fields['allowed_error'] == error
          and abs(state_fields['feedback/position'] - endpoint) < 1e-6)
    fixtures = []
    for side, elbow in [('left', .25), ('right', .35)]:
        arm = ActionClient(node, FollowJointTrajectory, f'/{side}_joint_trajectory_controller/follow_joint_trajectory')
        assert arm.wait_for_server(timeout_sec=5), side
        trajectory = JointTrajectory(joint_names=[j.replace('left', side) for j in JOINTS], points=[
            JointTrajectoryPoint(positions=[0., 0., 0., elbow, 0., 0., 0.], time_from_start=Duration(sec=1))])
        handle = result(node, arm.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory)))
        assert handle.accepted, side
        fixtures.append((side, handle.get_result_async()))
    for side, future in fixtures:
        outcome = result(node, future)
        assert outcome.status == GoalStatus.STATUS_SUCCEEDED, (side, outcome.result)
    left_finger = node.create_publisher(Float64, '/left_gripper_controller/reference', 1)
    until(node, 'left gripper fixture subscriber', lambda: left_finger.get_subscription_count())
    left_endpoint = abs(endpoint)  # Both left grippers open in the positive direction.
    left_finger.publish(Float64(data=left_endpoint))
    fingers = [f'openarm_{s}_finger_joint1' for s in ('left', 'right')]
    until(node, 'both arms and grippers at a nonzero pose', lambda:
          abs(measured[JOINTS[3]] - .25) < 1e-5 and abs(measured['openarm_right_joint4'] - .35) < 1e-5
          and abs(measured[fingers[0]] - left_endpoint) < 1e-5
          and abs(measured[fingers[1]] - endpoint) < 1e-5)
    with subprocess.Popen(['ros2', 'run', 'openarm_mit_bringup', 'openarm_home']) as homing:
        until(node, 'bringup owns homing lease', lambda: any(m.owner == 'bringup' for m in owners), timeout=20)
        assert not result(node, acquire.call_async(AcquireControl.Request(owner='vr', lease_s=1.))).granted
        assert homing.wait(timeout=30) == 0
    until(node, 'homing release parking complete', lambda: not owners[-1].owner and not owners[-1].parking)
    ok, sample = wait_for_message(JointState, node, '/joint_states', time_to_wait=2., qos_profile=qos_profile_sensor_data)
    assert ok, 'Missing measured pose after homing parking'
    parked = dict(zip(sample.name, sample.position))
    arm_error = max(abs(parked[n]) for n in JOINTS + [j.replace('left', 'right') for j in JOINTS])
    assert arm_error <= POSE_TOLERANCE, arm_error
    for side, finger in zip(('left', 'right'), fingers):
        gripper = AsyncParameterClient(node, f'/{side}_gripper_controller')
        tolerance = result(node, gripper.get_parameters(['goal_tolerance'])).values[0].double_value
        assert abs(parked[finger]) <= tolerance, (finger, parked[finger], tolerance)
    print(f'PASS: nonzero homing and VR exclusion; parked arm error {arm_error:.6f} rad, '
          f'finger positions {[parked[f] for f in fingers]}', flush=True)

    switch_mode(node, 'teleop')
    wait_for_idle(node)
    teleop = controllers(node, listing)
    for side in ('left', 'right'):
        mit = teleop[side + '_mit_controller']
        assert mit.state == 'active' and not mit.is_chained
        assert teleop[side + '_joint_trajectory_controller'].state == 'inactive'
        assert teleop[side + '_gripper_controller'].state == 'active'
    direct = node.create_publisher(JointTrajectoryPoint, f'/{MIT}/reference', 1)
    until(node, 'direct reference subscription', lambda: direct.get_subscription_count() == 1)
    switch_mode(node, 'gravity')
    until(node, 'independent gravity', lambda: both_modes('gravity') and field('kp') == [0.0] * 7)
    held = measured[JOINTS[3]]
    target[3] = 0.25
    direct.publish(JointTrajectoryPoint(positions=target))
    print('Independent gravity -> impedance, left reference - feedback [rad]:',
          [q - measured[j] for q, j in zip(target, JOINTS)])
    switch_mode(node, 'impedance')
    until(node, 'direct mode holds measured pose', lambda: both_modes('impedance') and abs(measured[JOINTS[3]] - held) < 1e-5
          and abs(field('reference/position')[3] - held) < 1e-5)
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
    until(node, 'reactivation retains impedance', lambda: stamp >= activation_time
          and field('mode') == [0.0] * 7 and modes['left'] == 'impedance')
    assert field('reference/position') == target
    switch_mode(node, 'impedance')
    until(node, 'reactivated hold survives switching back', lambda: field('mode') == [0.0] * 7
          and field('reference/position') == target)
    switch_mode(node, 'trajectory')
    wait_for_chain(node)
    print('PASS: reactivation holds the measured pose and discards the inactive reference.')



if __name__ == '__main__':
    run_smoke('openarm_mit.bimanual.launch.py', 188, __doc__, check, control_mode='gravity')
