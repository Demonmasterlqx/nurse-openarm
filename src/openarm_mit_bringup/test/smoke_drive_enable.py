#!/usr/bin/python3
"""Exercise the real bimanual hardware plugin on two isolated virtual CAN buses."""

import ctypes
import errno
import multiprocessing as mp
import os
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from openarm_control_msgs.msg import DriveState
from openarm_mit_bringup.smoke_common import check_exits, controllers, result, service, until
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class SimulatedArm:
    def __init__(self, interface):
        # Each bus has its own process to handle the 1 kHz manager independently.
        self.online = mp.RawValue(ctypes.c_uint8, 0)
        self.enabled = mp.RawArray(ctypes.c_uint8, 8)
        self.position = mp.RawArray(ctypes.c_uint16, [33010] * 3 + [34200] + [33010] * 3 + [32500])
        self.enable_frames = mp.RawValue(ctypes.c_uint64, 0)
        self.commands = mp.RawValue(ctypes.c_uint64, 0)
        self.max_j4_error = mp.RawValue(ctypes.c_uint16, 0)
        self.interface = interface
        self.ready = mp.Event()
        self.worker = None

    def connect(self):
        self.ready.clear()
        self.worker = mp.Process(target=self.serve, daemon=True)
        self.worker.start()
        assert self.ready.wait(5), self.interface

    def disconnect(self):
        if self.worker:
            self.worker.terminate()
            self.worker.join()
            self.worker = None

    def serve(self):
        frame = struct.Struct('=IB3x64s')
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
            bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            bus.bind((self.interface,))
            self.ready.set()
            while True:
                try:
                    address, _, data = frame.unpack(bus.recv(frame.size))
                except OSError as error:
                    if error.errno == errno.ENETDOWN:
                        continue
                    raise
                axis = (data[0] if address == 0x7ff else address) - 1
                if not 0 <= axis < 8:
                    continue
                if address != 0x7ff:
                    if data[:8] == b'\xff' * 7 + b'\xfc':
                        self.enable_frames.value += 1
                        if axis < self.online.value:
                            self.enabled[axis] = 1
                    elif data[:8] == b'\xff' * 7 + b'\xfd':
                        if axis < self.online.value:
                            self.enabled[axis] = 0
                    else:
                        self.commands.value += 1
                        if axis == 3:
                            error = abs(int.from_bytes(data[:2], 'big') - self.position[axis])
                            self.max_j4_error.value = max(error, self.max_j4_error.value)
                if axis >= self.online.value:
                    continue
                q = self.position[axis]
                reply = bytes([(self.enabled[axis] << 4) | (axis + 1), q >> 8, q & 255,
                               127, 247, 255, 20, 20])
                try:
                    bus.send(frame.pack(0x11 + axis, 8, reply))
                except OSError as error:
                    if error.errno != errno.ENETDOWN:
                        raise


def attach(arm):
    subprocess.run(['ip', 'link', 'add', arm.interface, 'type', 'vcan'], check=True)
    arm.connect()  # Observe the first frame sent after link-up.
    subprocess.run(['ip', 'link', 'set', arm.interface, 'mtu', '72', 'up'], check=True)


def command(value, expected_code):
    run = subprocess.run(['ros2', 'run', 'openarm_mit_bringup', 'openarm_enable', value],
                         capture_output=True, text=True, timeout=25)
    print(run.stdout, flush=True)
    assert run.returncode == expected_code, (run.stdout, run.stderr)
    return run.stdout


def check(node, arms, states, output):
    left, right = arms
    listing = service(node, ListControllers, '/controller_manager/list_controllers', timeout=60)
    hardware = service(node, ListHardwareComponents, '/controller_manager/list_hardware_components')

    def active():
        return {n for n, c in controllers(node, listing).items() if c.state == 'active'}

    broadcaster = {'joint_state_broadcaster'}
    until(node, 'offline startup', lambda: len(controllers(node, listing)) == 7 and len(states) == 2
          and 'move_group' in node.get_node_names(), timeout=60)
    def check_hardware():
        components = result(node, hardware.call_async(ListHardwareComponents.Request())).component
        assert len(components) == 2 and all(h.state.label == 'active' for h in components)

    def check_port_errors(offset):
        def logged():
            text = os.pread(output.fileno(), os.fstat(output.fileno()).st_size - offset, offset).decode(errors='replace')
            offline = [line for line in text.splitlines() if 'CAN port vcan1 offline' in line]
            assert all('[ERROR]' in line and '[OpenArmHW.left]' in line for line in offline)
            assert not any('openarm_left_' in line and 'feedback timeout' in line for line in text.splitlines())
            return len(offline) >= 2
        until(node, 'repeated left port errors', logged)

    check_hardware()
    check_port_errors(0)
    assert active() == broadcaster and all(a.commands.value == a.enable_frames.value == 0 for a in arms)
    assert all(not s.requested_enable and len(s.unconfirmed_joints) == 8 for s in states.values())

    measured_names = set()

    def measured(msg):
        measured_names.clear()
        measured_names.update(name for name in msg.name if name.startswith('openarm_'))

    node.create_subscription(JointState, '/joint_states', measured, qos_profile_sensor_data)
    right.enabled[2] = 1  # A motor was powered before bringup discovered it.
    right.online.value = 8
    until(node, 'healthy side reports with left CAN absent', lambda: states['right'].state == DriveState.DISABLED)
    left.online.value = 7
    attach(left)
    until(node, 'initial disabled feedback', lambda: not right.enabled[2] and
          states['right'].state == DriveState.DISABLED and len(states['left'].unconfirmed_joints) == 1)
    until(node, 'feedback from the 15 connected motors', lambda: len(measured_names) >= 15)
    assert 'openarm_left_finger_joint1' not in measured_names
    assert all(a.enable_frames.value == 0 for a in arms)
    text = command('enable', 1)
    assert 'right: enabled' in text and 'left: rejected (openarm_left_finger_joint1)' in text
    until(node, 'right JTC active', lambda: 'right_joint_trajectory_controller' in active())
    left.online.value = 8
    until(node, 'left gripper connected', lambda: not states['left'].unconfirmed_joints)
    assert left.enable_frames.value == 0
    command('enable', 0)
    until(node, 'both controller chains active', lambda: len(active()) == 7)

    action = ActionClient(node, FollowJointTrajectory, '/right_joint_trajectory_controller/follow_joint_trajectory')
    assert action.wait_for_server(timeout_sec=5)
    target = [0.7] * 7
    trajectory = JointTrajectory(joint_names=[f'openarm_right_joint{i}' for i in range(1, 8)], points=[
        JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=2)),
        JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=20))])
    handle = result(node, action.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory)))
    assert handle.accepted
    until(node, 'moving reference before disable', lambda: right.max_j4_error.value > 10)
    command('disable', 0)
    until(node, 'controllers stopped', lambda: active() == broadcaster)
    counts = [a.commands.value for a in arms]
    right.position[3] = 35000
    right.max_j4_error.value = 0
    time.sleep(0.25)
    assert [a.commands.value for a in arms] == counts
    command('enable', 0)
    until(node, 'rearmed controllers', lambda: len(active()) == 7)
    time.sleep(0.25)
    assert right.commands.value > counts[1] and right.max_j4_error.value < 5, right.max_j4_error.value

    left.online.value = 7
    until(node, 'only left side stops on dropout', lambda: len(active()) == 4 and not left.enabled[0])
    text = command('disable', 1)
    assert 'right: disabled' in text and 'left: unconfirmed (openarm_left_finger_joint1)' in text
    attempts = left.enable_frames.value
    left.online.value = 8
    until(node, 'reconnected side disabled', lambda: states['left'].state == DriveState.DISABLED)
    assert left.enable_frames.value == attempts
    command('enable', 0)
    until(node, 'both sides recovered', lambda: len(active()) == 7)

    def lost_left(offset):
        until(node, 'only left controllers stopped', lambda: states['left'].state == DriveState.UNCONFIRMED
              and len(states['left'].unconfirmed_joints) == 8 and len(active()) == 4)
        until(node, 'only right measurements published', lambda: len(measured_names) == 8 and
              all(name.startswith('openarm_right_') for name in measured_names))
        sent = right.commands.value
        until(node, 'healthy arm still sending MIT', lambda: right.commands.value > sent)
        check_hardware()
        check_port_errors(offset)

    for remove in (False, True):
        offset = os.fstat(output.fileno()).st_size
        if remove:
            old_index = socket.if_nametoindex(left.interface)
            left.disconnect()
            subprocess.run(['ip', 'link', 'del', left.interface], check=True)
        else:
            subprocess.run(['ip', 'link', 'set', left.interface, 'down'], check=True)
        lost_left(offset)
        left_counts = left.enable_frames.value, left.commands.value
        assert 'left: rejected' in command('enable', 1)
        if not remove:
            assert 'left: unconfirmed' in command('disable', 1)
        left.position[3] = 35800 if remove else 35400
        left.max_j4_error.value = 0
        if remove:
            attach(left)
            assert socket.if_nametoindex(left.interface) != old_index
        else:
            subprocess.run(['ip', 'link', 'set', left.interface, 'up'], check=True)
        # DriveState preserves a rejected enable result until the next request.
        expected = DriveState.REJECTED if remove else DriveState.DISABLED
        until(node, 'reconnected side confirms disabled', lambda: states['left'].state == expected
              and not states['left'].unconfirmed_joints and not any(left.enabled) and len(measured_names) == 16)
        assert left_counts == (left.enable_frames.value, left.commands.value)
        command('enable', 0)
        until(node, 'explicit rearm holds new pose', lambda: len(active()) == 7 and left.commands.value > left_counts[1])
        assert left.max_j4_error.value < 5, left.max_j4_error.value
    command('disable', 0)
    print('PASS missing port at startup, DOWN/UP, recreated ifindex, isolated dropout, CLI and measured-pose handoff', flush=True)


def main():
    if len(sys.argv) == 1:
        return subprocess.call(['unshare', '-Urn', sys.executable, __file__, '--isolated'])
    if sys.argv[1:] != ['--isolated'] or socket.if_nameindex() != [(1, 'lo')]:
        raise RuntimeError('An empty network namespace is required')
    mp.set_start_method('forkserver')  # Recreated peers must not inherit the ROS node's signal handlers.
    subprocess.run(['ip', 'link', 'set', 'lo', 'up'], check=True)
    os.environ.update(ROS_DOMAIN_ID='152', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', RCUTILS_COLORIZED_OUTPUT='0')
    arms = [SimulatedArm('vcan1'), SimulatedArm('vcan0')]
    attach(arms[1])  # The left interface is absent when the manager configures both arms.
    rclpy.init()
    node = rclpy.create_node('drive_smoke_test')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    old_enable = node.create_publisher(Bool, '/openarm/enable', qos)
    old_enable.publish(Bool(data=True))  # A restarted driver must wait for a new request.
    states = {}

    def receive(side):
        def update(msg):
            states[side] = msg
        return update

    for side in ('left', 'right'):
        node.create_subscription(DriveState, f'/openarm/{side}/drive_state', receive(side), qos)
    try:
        with tempfile.TemporaryFile() as output:
            launch = subprocess.Popen(['ros2', 'launch', 'openarm_mit_bringup', 'openarm_mit_moveit.launch.py',
                'use_fake_hardware:=false', 'left_can_interface:=vcan1', 'right_can_interface:=vcan0',
                'feedback_timeout_ms:=200', 'rviz:=false', 'vr_ik:=false'],
                stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                check(node, arms, states, output)
            finally:
                offset = output.tell()
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()
                output.seek(0)
                data = output.read()
                text = data.decode(errors='replace')
                print(text)
                assert 'TF_NAN_INPUT' not in text
                check_exits(text, len(data[:offset].decode(errors='replace')), launch.returncode)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        for arm in arms:
            arm.disconnect()


if __name__ == '__main__':
    sys.exit(main())
