# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Exercise the installed calibration CLI on both v1 GenericSystems."""

import csv
import os
from pathlib import Path
import subprocess
from tempfile import mkdtemp

from openarm_mit_bringup.openarm_mode import switch_mode
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

from smoke_common import wait_for_idle, result, run_smoke, until, wait_for_chain


def check(node, arm_type):
    assert arm_type == 'v1.0'
    wait_for_chain(node)  # Verifies that both plugins are GenericSystem before sending any reference.
    switch_mode(node, 'teleop')
    wait_for_idle(node)
    states = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda m: states.update(zip(m.name, m.position)), qos_profile_sensor_data)
    for side in ('left', 'right'):
        points = node.create_publisher(JointTrajectoryPoint, f'/{side}_mit_controller/reference', 1)
        finger = node.create_publisher(Float64, f'/{side}_gripper_controller/reference', 1)
        until(node, 'test fixture subscriptions', lambda: points.get_subscription_count() and finger.get_subscription_count())
        points.publish(JointTrajectoryPoint(positions=[0., 0., 0., .45, 0., 0., 0.]))
        finger.publish(Float64(data=.022))
        until(node, 'test start pose', lambda: states.get(f'openarm_{side}_joint4') == .45
              and states.get(f'openarm_{side}_finger_joint1') == .022)
        node.destroy_publisher(points)
        node.destroy_publisher(finger)

    output = Path(mkdtemp(prefix='openarm-friction-', dir=os.environ.get('FRICTION_SMOKE_DIR')))
    print(f'Fake data: {output}', flush=True)
    for joint in ['gripper', *(f'joint{i}' for i in range(7, 0, -1))]:
        for side in ('left', 'right'):
            cmd = ['ros2', 'run', 'openarm_mit_bringup', 'friction_calibration', side, joint,
                   '--output', str(output), '--amplitude', '0.06', '--max-speed', '0.2']
            subprocess.run(cmd, input='\n' * (3 if joint == 'gripper' else 1), text=True, check=True, timeout=120)
            prefix = output / f'{side}_{joint}'
            data = yaml.safe_load(prefix.with_suffix('.yaml').read_text())
            assert data['hardware'] == 'GenericSystem' and prefix.with_suffix('.png').stat().st_size > 0
            assert len(data['velocity']['means']) == 10
            tests = ['velocity', 'static'] if joint != 'gripper' else ['velocity', 'arrival', 'stall']
            for test in tests:
                with open(f'{prefix}_{test}.csv') as f:
                    rows = list(csv.DictReader(f))
                assert rows and all(data['bounds_rad'][0] - 1e-9 <= float(r['reference_rad']) <=
                                    data['bounds_rad'][1] + 1e-9 for r in rows)
            if joint == 'gripper':
                assert data['friction_breakaway'] == 0.0
                assert all(a['reached'] for a in data['arrival']) and not data['stall']['detected']
            else:
                assert len(data['static']['trials']) == 6
            client = AsyncParameterClient(node, f'/{side}_mit_controller')
            values = result(node, client.get_parameters(['friction_scale', 'friction_static_scale'])).values
            assert [v.double_value for v in values] == [1., 1.]
            ratio = -23.8 if joint == 'gripper' else 1.
            until(node, 'restored start', lambda: abs(states[data['joint']] * ratio - data['start_rad']) < 1e-6)
    print('PASS: 16 joints, CSV/YAML/PNG, confirmed gripper prompts, restored scales and start poses.', flush=True)


if __name__ == '__main__':
    run_smoke('openarm_friction.launch.py', 186, __doc__, check, launch_args=['grippers:=both'])
