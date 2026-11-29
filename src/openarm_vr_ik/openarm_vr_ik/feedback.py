# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
import time
from xml.etree import ElementTree

import numpy as np
from openarm_control import Kinematics, register_common_args, register_ik_args, setup_from_args
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .mapping import JOINTS, SIDES, Gripper
from .qos import LATCHED, LATEST


DEFAULT_TICK_HZ = 100.0


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def kinematics_from_description(args, robot, ik_params=None):
    setup = setup_from_args(args)
    # The IK solver snapshots the model limits at construction.
    for side in SIDES:
        for name in JOINTS[side][:7]:
            limit = robot.find(f"joint[@name='{name}']/limit")
            bounds = (float(limit.attrib["lower"]), float(limit.attrib["upper"]))
            setup.model.joint(name).range[:] = bounds
            setup.model.actuator(name.removeprefix("openarm_") + "_ctrl").ctrlrange[:] = bounds
    return Kinematics(setup, ik_params)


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
            parser.set_defaults(tick_hz=DEFAULT_TICK_HZ)
        args = parser.parse_args([])
        for name, default in vars(args).items():
            if default is not None:
                setattr(args, name, self.parameter(name, default))
        return args

    def configure_feedback(self, args, ik_params=None):
        self.grippers = {}
        self.measured_at = -float("inf")
        self.feedback_timeout = self.parameter("feedback_timeout", 0.1)
        if not np.isfinite(self.feedback_timeout) or self.feedback_timeout <= 0:
            raise ValueError("feedback_timeout must be finite and positive")

        def description(msg):
            if self.grippers:
                return
            robot = ElementTree.fromstring(msg.data)
            self.kin = kinematics_from_description(args, robot, ik_params)
            for side in SIDES:
                limit = robot.find(f"joint[@name='{JOINTS[side][-1]}']/limit")
                endpoint = max(
                    (float(limit.attrib[k]) for k in ("lower", "upper")), key=abs
                )
                self.grippers[side] = Gripper(
                    max(self.kin.setup.model.joint(JOINTS[side][-1]).range, key=abs),
                    endpoint,
                )

        self.create_subscription(
            String,
            "/robot_description",
            description,
            LATCHED,
        )
        return self.subscribe_joint_states()

    def subscribe_joint_states(self):
        return self.create_subscription(
            JointState, "/joint_states", self.joint_state, LATEST
        )

    def joint_state(self, msg):
        received = time.monotonic()
        sample = stamp_ns(msg.header.stamp)
        age = (self.get_clock().now().nanoseconds - sample) * 1e-9
        if not self.grippers:
            return
        values = dict(zip(msg.name, msg.position))
        if not all(name in values for side in SIDES for name in JOINTS[side]):
            return
        q = np.array([[values[n] for n in JOINTS[side]] for side in SIDES])
        if not 0 <= age <= self.feedback_timeout or not np.isfinite(q).all():
            self.measured_at = -float("inf")
            self.measurement(None)
            return
        for row, side in zip(q, SIDES):
            row[7] = self.grippers[side].to_ik(row[7])
        self.measured_stamp = sample
        self.measured_at = received - age
        self.measurement(q)
