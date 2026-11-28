#!/usr/bin/env python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import signal
import time

import numpy as np
import rclpy
from openarm_control import Kinematics, setup_from_args
from openarm_control_msgs.msg import EndEffectorTarget
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

from openarm_vr_ik.feedback import DEFAULT_TICK_HZ, ArmNode
from openarm_vr_ik.mapping import SIDES, target_message
from openarm_vr_ik.qos import LATCHED, LATEST

RADIUS = 0.008  # metres
PERIOD = 6.0  # seconds


def circle(start, elapsed):
    phase = elapsed * (2 * np.pi / PERIOD)
    # Horizontal motion also exercises a hanging arm near full extension.
    return start + RADIUS * np.array([np.sin(phase), 1 - np.cos(phase), 0])


class ScriptedTarget(ArmNode):
    def __init__(self):
        super().__init__("scripted_target")
        self.kin = Kinematics(setup_from_args(self.model_args(ik=False)))
        self.period = 1 / self.parameter("tick_hz", DEFAULT_TICK_HZ)
        self.targets = {
            side: self.create_publisher(
                EndEffectorTarget, f"/vr/scripted/{side}/target", LATEST
            )
            for side in SIDES
        }
        self.enable_pub = self.create_publisher(Bool, "/vr/scripted/enable_request", 1)
        self.active = False
        self.measured = self.starts = None
        self.create_subscription(Bool, "/vr/active", self.engagement, LATCHED)
        self.feedback_sub = self.configure_feedback()
        self.create_timer(self.period, self.tick)

    def engagement(self, msg):
        self.active = msg.data
        self.engaged_at = time.monotonic()
        self.measured = self.starts = None
        if self.feedback_sub is None:
            self.feedback_sub = self.subscribe_joint_states()

    def measurement(self, q):
        self.measured = q
        if q is not None and self.active and self.measured_at >= self.engaged_at:
            self.starts = self.kin.fk_bimanual(*q)
            self.endpoints = np.array([self.grippers[s].ik_open for s in SIDES])
            self.finger_phases = np.arccos(
                1 - 2 * np.clip(q[:, 7] / self.endpoints, 0, 1)
            )
            self.start_time = time.monotonic()
            self.destroy_subscription(self.feedback_sub)
            self.feedback_sub = None

    def tick(self):
        if self.measured is None:
            return
        if self.starts is None:
            poses = self.kin.fk_bimanual(*self.measured)
            fingers = self.measured[:, 7]
        else:
            elapsed = time.monotonic() - self.start_time
            poses = [np.r_[circle(p[:3], elapsed), p[3:]] for p in self.starts]
            fingers = (
                self.endpoints
                * (1 - np.cos(self.finger_phases + elapsed * 2 * np.pi / PERIOD))
                / 2
            )
        stamp = self.get_clock().now().to_msg()
        for side, pose, finger in zip(SIDES, poses, fingers):
            self.targets[side].publish(target_message(pose, finger, stamp))


def main():
    # Keep the publisher alive until the disable message has been sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = ScriptedTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.enable_pub.publish(Bool(data=False))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
