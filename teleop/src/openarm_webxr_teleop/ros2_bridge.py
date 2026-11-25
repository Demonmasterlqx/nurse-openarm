# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import signal
import time
from xml.etree import ElementTree

import dora
import numpy as np
import pyarrow as pa
import rclpy
from dora_openarm_kinematics.ik import extract_values
from openarm_control.config import ARM_JOINT_VELOCITY_LIMITS_RAD_S
from openarm_mit_bringup.openarm_mode import switch_mode
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectoryPoint

from .mapping import JOINTS, SIDES, Gripper, limit_reference


class Bridge(Node):
    def __init__(self):
        super().__init__("openarm_ros2_bridge")
        self.limits = np.array(
            self.declare_parameter(
                "velocity_limits",
                ARM_JOINT_VELOCITY_LIMITS_RAD_S,
                ParameterDescriptor(read_only=True),
            ).value
        )
        self.open_angle = self.declare_parameter(
            "ik_open_angle", np.pi / 4, ParameterDescriptor(read_only=True)
        ).value
        if self.limits.shape != (7,) or not np.all(
            np.isfinite(self.limits) & (self.limits > 0)
        ):
            raise ValueError(
                "velocity_limits must contain seven positive finite rad/s values"
            )
        if not np.isfinite(self.open_angle) or self.open_angle <= 0:
            raise ValueError("ik_open_angle must be positive and finite")
        self.grippers = {}
        self.measured = None
        self.previous = {}
        self.last_time = {}
        self.moving = set()
        self.arm = {
            s: self.create_publisher(
                JointTrajectoryPoint, f"/{s}_mit_controller/reference", 1
            )
            for s in SIDES
        }
        self.finger = {
            s: self.create_publisher(
                Float64MultiArray, f"/{s}_gripper_forward_controller/commands", 1
            )
            for s in SIDES
        }

    def subscribe_feedback(self):
        self.create_subscription(
            String,
            "/robot_description",
            self.description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            JointState,
            "/joint_states",
            self.feedback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def description(self, msg):
        robot = ElementTree.fromstring(msg.data)
        for side, sign in (("right", -1), ("left", 1)):
            limit = robot.find(f"joint[@name='{JOINTS[side][-1]}']/limit")
            endpoint = max(
                (float(limit.attrib[k]) for k in ("lower", "upper")), key=abs
            )
            self.grippers[side] = Gripper(sign * self.open_angle, endpoint)

    def feedback(self, msg):
        if not self.grippers:
            return
        values = dict(zip(msg.name, msg.position))
        if not all(name in values for names in JOINTS.values() for name in names):
            return
        q = np.array([[values[n] for n in JOINTS[s]] for s in SIDES])
        if not np.isfinite(q).all():
            raise ValueError("non-finite /joint_states position")
        for row, side in zip(q, SIDES):
            row[7] = self.grippers[side].to_ik(row[7])
        self.measured = q

    def command(self, side, value):
        q = extract_values(value, "qpos")
        if q.shape != (8,) or not np.isfinite(q).all():
            raise ValueError(f"invalid {side} IK output, expected eight finite values")
        now = time.monotonic()
        if side not in self.previous:
            self.previous[side] = self.measured[SIDES.index(side), :7]
            self.last_time[side] = now - 0.002
        position, velocity = limit_reference(
            self.previous[side], q[:7], now - self.last_time[side], self.limits
        )
        self.arm[side].publish(
            JointTrajectoryPoint(
                positions=position.tolist(), velocities=velocity.tolist()
            )
        )
        self.finger[side].publish(
            Float64MultiArray(data=[self.grippers[side].to_ros(q[7])])
        )
        self.previous[side], self.last_time[side] = position, now
        self.moving.add(side)

    def hold_paused_arms(self):
        for side in self.moving.copy():
            if time.monotonic() - self.last_time[side] >= 0.1:
                self.arm[side].publish(
                    JointTrajectoryPoint(
                        positions=self.previous[side].tolist(), velocities=[0.0] * 7
                    )
                )
                self.moving.remove(side)

    def run(self, flow, stopping):
        waiting = {"source_status", "ik_status"}
        seeded = False
        for event in flow:
            if stopping() or event["type"] in ("STOP", "INPUT_CLOSED"):
                break
            if event["type"] != "INPUT":
                continue
            name = event["id"]
            if name in waiting and event["value"][0].as_py() == "ready":
                waiting.remove(name)
            elif name == "command" and event["value"][0].as_py() == "quit":
                break
            elif name == "tick":
                rclpy.spin_once(self, timeout_sec=0)
                if waiting or self.measured is None:
                    continue
                self.hold_paused_arms()
                # Keep the initial position in IK's queue until it has solved once.
                if not seeded or self.previous:
                    flow.send_output(
                        "position", pa.array(self.measured.ravel(), type=pa.float32())
                    )
                if seeded:
                    flow.send_output("tick", event["value"])
                seeded = True
            elif name.startswith("position_") and seeded:
                self.command(name.removeprefix("position_"), event["value"])


def main():
    flow = dora.Node()
    stopped = False

    def stop(signum, frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    bridge = Bridge()
    try:
        switch_mode(bridge, "teleop")
        try:
            bridge.subscribe_feedback()
            bridge.run(flow, lambda: stopped)
        finally:
            switch_mode(bridge, "trajectory")
    finally:
        bridge.destroy_node()
        rclpy.shutdown()
