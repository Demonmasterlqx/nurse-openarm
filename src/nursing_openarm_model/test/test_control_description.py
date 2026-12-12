from struct import iter_unpack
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
            f'openarm_{side}_joint{i}' for i in range(1, 8)]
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
            assert params['can_fd'] == 'false' and params['hand'] == 'false'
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


def test_fixed_hands_meet_the_wrist_seats():
    """Check the interface against the installed meshes, including the collision envelopes."""
    share = get_package_share_path('nursing_openarm_model')
    robot = ET.parse(share / 'urdf/nursing_openarm.urdf')
    assert not robot.findall("joint[@type='prismatic']")
    assert all('finger' not in link.get('name') for link in robot.findall('link'))

    def vertices(mesh):
        path = mesh.get('filename').removeprefix('package://nursing_openarm_model/')
        records = (share / path).read_bytes()[84:]
        for triangle in iter_unpack('<12x9f2x', records):
            yield from (triangle[:3], triangle[3:6], triangle[6:])

    for side in ('left', 'right'):
        prefix = f'openarm_{side}_'
        hand = robot.find(f"link[@name='{prefix}hand']")
        wrist = robot.find(f"link[@name='{prefix}link7']")
        attach = robot.find(f"joint[@name='{prefix}hand_joint'][@type='fixed']")
        tcp = robot.find(f"joint[@name='{prefix}hand_tcp_joint'][@type='fixed']")
        assert attach.find('parent').get('link') == wrist.get('name')
        assert attach.find('child').get('link') == tcp.find('parent').get('link') == hand.get('name')
        assert tcp.find('child').get('link') == prefix + 'hand_tcp'
        mount = tuple(map(float, attach.find('origin').get('xyz').split()))
        assert mount == pytest.approx((0, 0, 0.0495))
        for tag in ('visual', 'collision'):
            wrist_z = [z for m in wrist.findall(f'{tag}/geometry/mesh') for _, _, z in vertices(m)]
            assert max(wrist_z) == pytest.approx(mount[2], abs=1e-6)
            points = list(vertices(hand.find(f'{tag}/geometry/mesh')))
            assert min(p[2] for p in points) == pytest.approx(0, abs=1e-6)
            tip = max(points, key=lambda p: p[2])
            if tag == 'visual':
                assert tuple(map(float, tcp.find('origin').get('xyz').split())) == pytest.approx(tip)
            assert tip == pytest.approx((0.006675, 0.021013 if side == 'left' else -0.021013,
                                         0.085923), abs=0.002)
