from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import pytest
import xacro
import yaml


@pytest.mark.parametrize('fake', [True, False])
def test_installed_control_description(fake):
    share = get_package_share_path('nursing_openarm_model')
    geometry = ET.parse(share / 'urdf/nursing_openarm.urdf').getroot()
    document = xacro.process_file(share / 'urdf/nursing_openarm.ros2_control.xacro', mappings={
        'use_fake_hardware': str(fake), 'left_can_interface': 'can_left',
        'right_can_interface': 'can_right', 'can_fd': 'false', 'feedback_timeout_ms': '35',
        'missing_motor_warning_cycles': '25', 'feedback_timeout_action': 'stop',
    })
    robot = ET.fromstring(document.toxml())
    systems = robot.findall('ros2_control')
    assert len(systems) == 2
    for side, system in zip(('left', 'right'), systems):
        assert system.get('name') == f'openarm_{side}_hardware_interface'
        joints = system.findall('joint')
        assert [j.get('name') for j in joints] == [
            *(f'openarm_{side}_joint{i}' for i in range(1, 8)), f'openarm_{side}_finger_joint1']
        for index, joint in enumerate(joints, 1):
            assert int(joint.findtext('param[@name="idx"]')) == index
            assert {c.get('name') for c in joint.findall('command_interface')} == {
                'position', 'velocity', 'effort', 'kp', 'kd'}
            assert {s.get('name') for s in joint.findall('state_interface')} == {
                'position', 'velocity', 'effort'}
        plugin = system.findtext('hardware/plugin')
        assert plugin == ('mock_components/GenericSystem' if fake else 'openarm_hardware/OpenArmHW')
        if not fake:
            params = {p.get('name'): p.text for p in system.findall('hardware/param')}
            assert params['arm_prefix'] == side + '_' and params['can_interface'] == 'can_' + side
            assert params['can_fd'] == 'false' and params['ee_type'] == 'parallel_link'
            assert (params['feedback_timeout_ms'], params['missing_motor_warning_cycles'],
                    params['feedback_timeout_action']) == ('35', '25', 'stop')
        robot.remove(system)
    assert ET.canonicalize(ET.tostring(robot), strip_text=True) == ET.canonicalize(
        ET.tostring(geometry), strip_text=True)
    for mesh in robot.iter('mesh'):
        package, path = mesh.get('filename').removeprefix('package://').split('/', 1)
        assert package == 'nursing_openarm_model' and (share / path).is_file()
    config = yaml.safe_load((share / 'config/passive_wheels.yaml').read_text())
    wheels = config['/**/joint_state_broadcaster']['ros__parameters']['extra_joints']
    assert set(wheels) == {j.get('name') for j in robot.findall("joint[@type='continuous']")}
