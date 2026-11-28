#!/usr/bin/python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Calibrate a single v1 joint through its active teleop controller."""

import argparse
import csv
import math
from contextlib import ExitStack
from pathlib import Path
import select
from statistics import median
import sys
import time
from xml.etree import ElementTree as ET

from control_msgs.msg import DynamicJointState
from controller_manager.controller_manager_services import service_caller
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from openarm_control_msgs.msg import ControlOwner
from openarm_mit_bringup.friction_analysis import fit_velocity, plot_results, summarize_static
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

FINGER_RATIO = -1.0472 / 0.044  # v1 motor radians per metre of finger travel
HALF_RATED = (10., 10., 4.5, 4.5, 1.5, 1.5, 1.5, 1.5) * 2
RATIOS = ((1.,) * 7 + (FINGER_RATIO,)) * 2
JOINTS = [f'openarm_{side}_{joint}' for side in ('left', 'right')
          for joint in [*(f'joint{i}' for i in range(1, 8)), 'finger_joint1']]
FRICTION_PARAMS = ['friction_scale', 'friction_static_scale']
PERIOD = 0.02
TIMEOUT = 0.12


def scan_range(origin, lower, upper, amplitude):
    lo, hi = max(lower + 0.1, origin - amplitude), min(upper - 0.1, origin + amplitude)
    if not lo < origin < hi:
        raise ValueError(f'Start {origin:g} rad needs clearance inside [{lower + 0.1:g}, {upper - 0.1:g}]')
    return lo, hi


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class Calibration(Node):
    def __init__(self, args):
        super().__init__('friction_calibration')
        self.args = args
        self.finger = args.joint == 'gripper'
        self.arm = f'/{args.side}_mit_controller'
        self.offset = 0 if args.side == 'left' else 8
        self.index = self.offset + (7 if self.finger else int(args.joint[-1]) - 1)
        self.name = JOINTS[self.index]
        ctl = f'/{args.side}_gripper_controller' if self.finger else self.arm
        self.topic = ctl + '/reference'
        self.pub = self.create_publisher(Float64 if self.finger else JointTrajectoryPoint, self.topic, 1)
        self.arm_params = AsyncParameterClient(self, self.arm)
        if self.finger:
            self.gripper_params = AsyncParameterClient(self, ctl)
        self.js = self.mit = self.model = None
        self.last_stamp = 0.
        self.other_mode = None
        self.gateway = None
        other = 'right' if args.side == 'left' else 'left'
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ControlOwner, '/openarm/control/owner',
                                 lambda m: setattr(self, 'gateway', m), latched)
        self.create_subscription(String, f'/{other}_mit_controller/control_mode',
                                 lambda m: setattr(self, 'other_mode', m.data), latched)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'js', m), qos)
        self.create_subscription(DynamicJointState, self.arm + '/controller_state',
                                 lambda m: setattr(self, 'mit', m), qos)
        self.create_subscription(String, '/robot_description', lambda m: setattr(self, 'model', m.data),
                                 latched)

    def service(self, kind, name):
        return service_caller(self, '/controller_manager/' + name, kind, kind.Request(),
                              service_timeout=5., call_timeout=5., max_attempts=1)

    def connect(self):
        devices = self.service(ListHardwareComponents, 'list_hardware_components').component
        self.mock = len(devices) == 2 and all(d.plugin_name == 'mock_components/GenericSystem' for d in devices)
        if len(devices) != 2 or any(d.state.label != 'active' for d in devices) or not (
                self.mock or all(d.plugin_name == 'openarm_hardware/OpenArmHW' for d in devices)):
            raise RuntimeError('Expected two active OpenArm v1 hardware components')
        controllers = {c.name: c for c in self.service(ListControllers, 'list_controllers').controller}
        for side in ('left', 'right'):
            mit = controllers[f'{side}_mit_controller']
            if mit.state != 'active' or mit.is_chained or controllers[f'{side}_gripper_controller'].state != 'active':
                raise RuntimeError('Select teleop with both MIT and gripper controllers active')
        deadline = time.monotonic() + 5.
        while None in (self.model, self.js, self.mit, self.other_mode, self.gateway) or not self.pub.get_subscription_count():
            if time.monotonic() >= deadline:
                raise TimeoutError('Waiting for robot description, feedback and reference subscriber')
            rclpy.spin_once(self, timeout_sec=0.05)
        for side in ('left', 'right'):
            for kind in ('mit', 'gripper'):
                topic = f'/{side}_{kind}_controller/reference'
                self.check_publishers(topic, wait_until=deadline)
        model = ET.fromstring(self.model)
        for side in ('left', 'right'):
            finger = model.find(f"joint[@name='openarm_{side}_finger_joint1']")
            if finger is None or finger.get('type') != 'prismatic':
                raise ValueError('Expected the v1 parallel-link grippers')
        if not self.mock:
            for d in devices:
                hw = model.find(f"ros2_control[@name='{d.name}']/hardware")
                if hw.findtext("param[@name='feedback_timeout_action']") != 'stop':
                    raise RuntimeError('Calibration requires feedback_timeout_action:=stop on both CAN links')
        limit = model.find(f"joint[@name='{self.name}']/limit")
        ratio = RATIOS[self.index]
        lower, upper = sorted(float(limit.get(key)) * ratio for key in ('lower', 'upper'))
        self.safe_lo, self.safe_hi = lower + 0.1, upper - 0.1
        self.speed = min(self.args.max_speed, float(limit.get('velocity')) * abs(ratio))
        self.indices = [self.js.name.index(n) for n in JOINTS]
        self.js_names = self.js.name
        self.mit_index = self.mit.joint_names.index(JOINTS[self.offset] if self.finger else self.name)
        self.snapshot()
        self.start = self.q.copy()
        self.origin = self.command = self.q[self.index]
        self.lo, self.hi = scan_range(self.origin, lower, upper, self.args.amplitude)
        self.speeds = [self.speed * x for x in (0.15, 0.25, 0.5, 0.75, 1.)]
        self.guard()

    def snapshot(self):
        deadline = time.monotonic() + TIMEOUT
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.005)
            t, mt = stamp(self.js), stamp(self.mit)
            now = self.get_clock().now().nanoseconds * 1e-9
            if t > self.last_stamp and 0 <= now - max(t, mt) and now - min(t, mt) < TIMEOUT and abs(t - mt) < 0.005:
                break
        else:
            now = self.get_clock().now().nanoseconds * 1e-9
            t, mt = stamp(self.js), stamp(self.mit)
            raise TimeoutError(f'Stale /joint_states or MIT telemetry: joint age {now-t:.3f}s, '
                               f'MIT age {now-mt:.3f}s, skew {t-mt:.3f}s')
        self.last_stamp = t
        if self.js.name != self.js_names:
            self.indices = [self.js.name.index(n) for n in JOINTS]
            self.js_names = self.js.name
        self.q = [self.js.position[i] * r for i, r in zip(self.indices, RATIOS)]
        self.v = self.js.velocity[self.indices[self.index]] * RATIOS[self.index]
        self.tau = [self.js.effort[i] / r for i, r in zip(self.indices, RATIOS)]
        joint = self.mit.interface_values[self.mit_index]
        fields = dict(zip(joint.interface_names, joint.values))
        self.gravity = 0. if self.finger else fields['gravity']
        self.arm_reference = fields['reference/position']
        if (fields['mode'] != 0. or self.other_mode != 'impedance' or
                not all(map(math.isfinite, [*self.q, *self.tau, self.v, self.gravity]))):
            raise RuntimeError('Expected finite telemetry in impedance mode')

    def check_publishers(self, topic, wait_until=None):
        while True:
            if self.gateway.parking or self.gateway.owner:
                raise RuntimeError(f'Gateway parking or control held by {self.gateway.owner}')
            peers = [(p.node_namespace, p.node_name) for p in self.get_publishers_info_by_topic(topic)]
            sources = [p for p in peers if p != ('/', 'command_gateway')]
            expected = [(self.get_namespace(), self.get_name())] if topic == self.topic else []
            if sources == expected:
                return
            # A new participant can discover an endpoint before its ROS node name.
            # During motion a conflict stops the scan on this same sample.
            if wait_until is None or time.monotonic() >= wait_until:
                raise RuntimeError(f'Reference publisher conflict on {topic}: {peers}')
            rclpy.spin_once(self, timeout_sec=0.05)

    def guard(self):
        for i, (q, tau) in enumerate(zip(self.q, self.tau)):
            target = self.command if i == self.index else self.start[i]
            if abs(tau) >= HALF_RATED[i] or abs(q - target) > (0.08 if i % 8 == 7 else 0.15):
                raise RuntimeError(f'{JOINTS[i]}: torque {tau:.3f} Nm, tracking error {target-q:.4f} rad')
        if not self.safe_lo <= self.q[self.index] <= self.safe_hi:
            raise RuntimeError(f'{self.name} entered the 0.1 rad limit margin')
        self.check_publishers(self.topic)

    def publish(self, q, speed=0.):
        self.command = q
        if self.finger:
            self.pub.publish(Float64(data=q / FINGER_RATIO))
        else:
            pos = self.start[self.offset:self.offset + 7]
            vel = [0.] * 7
            pos[self.index % 8], vel[self.index % 8] = q, speed
            self.pub.publish(JointTrajectoryPoint(positions=pos, velocities=vel))

    def tick(self):
        last = self.last_stamp
        time.sleep(PERIOD)
        self.snapshot()
        self.guard()
        if self.last_stamp - last > TIMEOUT:
            raise TimeoutError('Gap in monitored feedback exceeds 120 ms')

    def confirm(self, prompt):
        print(prompt, flush=True)
        while not select.select([sys.stdin], [], [], 0)[0]:
            self.tick()
        input()  # EOF aborts the test.
        self.tick()

    def param_result(self, future):
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.)
        if not future.done():
            raise TimeoutError('controller parameter service timed out')
        return future.result()

    def set_scales(self, values):
        params = [Parameter(n, value=v) for n, v in zip(FRICTION_PARAMS, values)]
        result = self.param_result(self.arm_params.set_parameters_atomically(params)).result
        if not result.successful:
            raise RuntimeError(result.reason)

    def move(self, end, speed, visit=None):
        start = self.command
        length = abs(end - start)
        if not length:
            return
        sign = math.copysign(1., end - start)
        ramp = min(0.15, length / (2 * speed))
        duration = length / speed + ramp
        elapsed = 0.
        last = time.monotonic()
        while elapsed < duration:
            self.tick()
            now = time.monotonic()
            elapsed = min(duration, elapsed + min(now - last, 1.5 * PERIOD))
            last = now
            if elapsed < ramp:
                v = speed * elapsed / ramp
                distance = elapsed * v / 2
            elif elapsed > duration - ramp:
                left = duration - elapsed
                v = speed * left / ramp
                distance = length - left * v / 2
            else:
                v, distance = speed, speed * (elapsed - ramp / 2)
            # Feedback belongs to the preceding reference; discard turnarounds for fitting.
            steady = ramp + 2 * PERIOD < elapsed < duration - ramp and 0.2 < distance / length < 0.8
            if visit and visit(steady):
                self.publish(self.command)
                return
            self.publish(end if elapsed == duration else start + sign * distance, sign * v)

    def dwell(self, duration, visit=None):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.tick()
            if visit:
                visit()

    def recover(self):
        self.snapshot()
        self.check_publishers(self.topic)
        self.start = self.q.copy()
        self.publish(self.q[self.index])
        print('Scan interrupted. Holding the measured pose.', file=sys.stderr, flush=True)

    def restore_scales(self, previous):
        try:
            self.set_scales(previous)
        except TimeoutError:
            self.get_logger().warning('Friction restore reply timed out; reading back both scales')
        actual = self.param_result(self.arm_params.get_parameters(FRICTION_PARAMS)).values
        if [p.double_value for p in actual] != previous:
            raise RuntimeError('Restored friction scales differ from their recorded values')


class Measurements:
    def __init__(self, node, files):
        self.node = node
        self.started = time.monotonic()
        self.writers = {test: csv.writer(f) for test, f in files.items()}
        self.traces = {test: [] for test in files}
        for writer in self.writers.values():
            writer.writerow(('joint_stamp_s', 'mit_stamp_s', 'elapsed_s', 'leg', 'trial', 'target_speed_rad_s', 'steady',
                             'reference_rad', 'position_rad', 'velocity_rad_s', 'torque_Nm', 'gravity_Nm'))

    def record(self, test, leg, trial=0, speed=0., steady=False):
        n = self.node
        q, tau = n.q[n.index], n.tau[n.index]
        elapsed = time.monotonic() - self.started
        self.writers[test].writerow((n.last_stamp, stamp(n.mit), elapsed, leg, trial, speed, int(steady),
                                     n.command, q, n.v, tau, n.gravity))
        self.traces[test].append((elapsed, tau))

    def velocity(self):
        n = self.node
        groups = {}
        n.move(n.lo, n.speed, lambda _: self.record('velocity', 'approach'))
        for speed in n.speeds:
            for direction, end in ((1, n.hi), (-1, n.lo)):
                target = speed * direction
                groups[target] = []
                def sample(steady):
                    self.record('velocity', 'scan', speed=target, steady=steady)
                    if steady:
                        groups[target].append((n.v, n.tau[n.index] - n.gravity))
                n.move(end, speed, sample)
        n.move(n.origin, n.speed, lambda _: self.record('velocity', 'return'))
        return groups

    def static(self):
        n = self.node
        events = []
        for trial in range(1, 4):
            for direction, limit in ((1, n.hi), (-1, n.lo)):
                n.dwell(0.25, lambda: self.record('static', 'settle', trial))
                anchor = n.q[n.index]
                history = []
                consecutive = 0
                event = dict(trial=trial, direction=direction, onset=False)
                def sample(_):
                    nonlocal consecutive
                    self.record('static', 'ramp', trial, direction * min(0.025, n.speed))
                    q = n.q[n.index]
                    # Require three samples past the displacement threshold to reject velocity noise at rest.
                    consecutive = consecutive + 1 if direction * (q - anchor) >= 0.004 else 0
                    history.append((n.tau[n.index] - n.gravity, n.arm_reference - q))
                    if consecutive == 3:
                        torque, error = max(history[:-2], key=lambda pair: direction * pair[0])
                        event.update(onset=True, torque_Nm=torque, error_rad=error)
                        return True
                end = n.origin + direction * min(0.12, abs(limit - n.origin))
                n.move(end, min(0.025, n.speed), sample)
                events.append(event)
                n.move(n.origin, n.speed, lambda _: self.record('static', 'return', trial))
        return summarize_static(events)

    def gripper(self):
        n = self.node
        arrivals = []
        for label, end in (('open', n.lo), ('close', n.hi)):
            approach, hold = [], []
            def approach_sample(_):
                self.record('arrival', label)
                if abs(n.command - end) < 0.03:
                    approach.append(abs(n.tau[n.index]))
            n.move(end, min(0.1, n.speed), approach_sample)
            def hold_sample():
                self.record('arrival', label + '_hold')
                if abs(n.q[n.index] - end) <= 0.01 and abs(n.v) < 0.025:
                    hold.append(n.tau[n.index])
            n.dwell(0.4, hold_sample)
            arrivals.append(dict(direction=label, target_rad=end, reached=len(hold) >= 5,
                                 approach_peak_Nm=max(approach) if approach and len(hold) >= 5 else None,
                                 hold_median_Nm=median(hold) if len(hold) >= 5 else None))
        n.move(n.lo, n.speed, lambda _: self.record('stall', 'open'))
        n.confirm('Place a soft object within the displayed stroke, withdraw hands, then press Enter to close.')
        contact = []
        stall = dict(detected=False, torque_Nm=None)
        def stall_sample(_=False):
            self.record('stall', 'close')
            if n.command - n.q[n.index] < 0.015 or abs(n.v) > 0.025:
                contact.clear()
            else:
                contact.append((n.last_stamp, n.tau[n.index], n.q[n.index]))
                if contact[-1][0] - contact[0][0] >= 0.2:
                    if max(s[2] for s in contact) - min(s[2] for s in contact) <= 0.003:
                        stall.update(detected=True, torque_Nm=median(s[1] for s in contact),
                                     peak_abs_Nm=max(abs(s[1]) for s in contact))
                        return True
                    contact.pop(0)
        n.move(n.hi, min(0.05, n.speed), stall_sample)
        until = time.monotonic() + 0.3
        while not stall['detected'] and time.monotonic() < until:
            n.tick()
            stall_sample()
        n.move(n.lo, n.speed, lambda _: self.record('stall', 'release'))
        n.confirm('Remove the object, withdraw hands, then press Enter to return to the start.')
        n.move(n.origin, n.speed, lambda _: self.record('stall', 'return'))
        return dict(arrival=arrivals, stall=stall)


def run(node, args):
    node.connect()
    print(f'{node.name} ({"GenericSystem" if node.mock else "OpenArmHW"}): start {node.origin:.4f}, '
          f'range [{node.lo:.4f}, {node.hi:.4f}] motor rad; speeds '
          f'{", ".join(f"{v:g}" for v in node.speeds)} rad/s', flush=True)
    if node.finger:
        print(f'Finger positions {node.hi/FINGER_RATIO:.4f} to {node.lo/FINGER_RATIO:.4f} m', flush=True)
    if not args.yes:
        node.confirm('Press Enter to calibrate this joint.')
    node.tick()
    if abs(node.q[node.index] - node.origin) > 0.01:
        raise RuntimeError('Start pose changed during confirmation')
    args.output.mkdir(parents=True, exist_ok=True)
    prefix = args.side + '_' + args.joint
    tests = ('velocity', 'arrival', 'stall') if node.finger else ('velocity', 'static')
    paths = {t: args.output / f'{prefix}_{t}.csv' for t in tests}
    result_path, plot_path = [args.output / (prefix + ext) for ext in ('.yaml', '.png')]
    if any(path.exists() for path in (*paths.values(), result_path, plot_path)):
        raise FileExistsError(f'{prefix} already has data here; use a fresh --output directory')
    result = dict(hardware='GenericSystem' if node.mock else 'OpenArmHW', joint=node.name,
                  bounds_rad=[node.lo, node.hi], start_rad=node.origin)
    names = ['gravity_scale'] if node.finger else ['gravity_scale', *FRICTION_PARAMS]
    values = node.param_result(node.arm_params.get_parameters(names)).values
    gravity = values[0].double_value
    if not (math.isfinite(gravity) and gravity > 0):
        raise ValueError('Positive gravity feedforward required')
    result['gravity_scale'] = gravity
    if node.finger:
        value = node.param_result(node.gripper_params.get_parameters(['friction_breakaway'])).values[0]
        if value.double_value != 0.:
            raise ValueError(f'Start openarm_friction.launch.py with grippers:={args.side}')
        result['friction_breakaway'] = value.double_value
    else:
        previous = [v.double_value for v in values[1:]]
    with ExitStack() as stack:
        files = {t: stack.enter_context(path.open('x', buffering=1)) for t, path in paths.items()}
        measurements = Measurements(node, files)
        if not node.finger:
            stack.callback(node.restore_scales, previous)
            node.set_scales([0., 0.])
        completed = False
        try:
            node.snapshot()
            node.guard()
            node.publish(node.origin)
            node.dwell(0.25)
            groups = measurements.velocity()
            if node.finger:
                result.update(measurements.gripper())
            else:
                result['static'] = measurements.static()
            node.publish(node.origin)
            node.dwell(0.3)
            completed = True
        finally:
            if not completed:
                node.recover()
    result['velocity'] = fit_velocity(groups)
    result_path.write_text(yaml.safe_dump(result, sort_keys=False))
    plot_results(plot_path, result['velocity'], measurements.traces)
    print(f'{result_path}: {result["velocity"]["status"]}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('side', choices=['left', 'right'])
    parser.add_argument('joint', choices=[*(f'joint{i}' for i in range(1, 8)), 'gripper'])
    parser.add_argument('--amplitude', type=float, default=0.3, help='maximum excursion from start [motor rad]')
    parser.add_argument('--max-speed', type=float, default=0.2, help='fastest scan speed [motor rad/s]')
    parser.add_argument('--output', type=Path, default=Path('processing/friction_calib/data'))
    parser.add_argument('--yes', action='store_true', help='confirm the joint range without prompting')
    args = parser.parse_args()
    if not (0 < args.amplitude <= 0.6 and 0 < args.max_speed <= 0.6):
        parser.error('amplitude and max-speed must each be in (0, 0.6]')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Calibration(args)
    try:
        run(node, args)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
