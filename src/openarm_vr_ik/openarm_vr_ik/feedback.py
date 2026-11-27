# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
from xml.etree import ElementTree

import numpy as np
from openarm_control import register_common_args, register_ik_args
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .mapping import JOINTS, SIDES, Gripper

LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class ArmNode(Node):
    def parameter(self, name, default):
        return self.declare_parameter(
            name, default, ParameterDescriptor(read_only=True)
        ).value

    def model_args(self, *, ik):
        parser = argparse.ArgumentParser()
        register_common_args(parser)
        if ik:
            register_ik_args(parser)
        args = parser.parse_args([])
        for name, default in vars(args).items():
            if default is not None:
                setattr(args, name, self.parameter(name, default))
        return args

    def subscribe_feedback(self, on_measurement):
        open_angle = self.parameter("ik_open_angle", 0.044)
        self.grippers = {}

        def description(msg):
            robot = ElementTree.fromstring(msg.data)
            for side in SIDES:
                limit = robot.find(f"joint[@name='{JOINTS[side][-1]}']/limit")
                endpoint = max(
                    (float(limit.attrib[k]) for k in ("lower", "upper")), key=abs
                )
                self.grippers[side] = Gripper(
                    np.copysign(open_angle, endpoint), endpoint
                )

        def feedback(msg):
            if not self.grippers:
                return
            values = dict(zip(msg.name, msg.position))
            if not all(name in values for side in SIDES for name in JOINTS[side]):
                return
            q = np.array([[values[n] for n in JOINTS[side]] for side in SIDES])
            if not np.isfinite(q).all():
                raise ValueError("non-finite /joint_states position")
            for row, side in zip(q, SIDES):
                row[7] = self.grippers[side].to_ik(row[7])
            on_measurement(q)

        self.create_subscription(
            String,
            "/robot_description",
            description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        return self.create_subscription(JointState, "/joint_states", feedback, LATEST)
