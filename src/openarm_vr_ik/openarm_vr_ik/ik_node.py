#!/usr/bin/env python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import time
from functools import partial

import numpy as np
import rclpy
from openarm_control import Kinematics, ik_params_from_args, setup_from_args
from openarm_control.config import ARM_JOINT_VELOCITY_LIMITS_RAD_S
from openarm_control_msgs.msg import EndEffectorTarget
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openarm_vr_ik.feedback import ArmNode, LATEST
from openarm_vr_ik.mapping import JOINTS, SIDES, limit_reference


class IkNode(ArmNode):
    def __init__(self):
        super().__init__("openarm_vr_ik")
        args = self.model_args(ik=True)
        self.kin = Kinematics(setup_from_args(args), ik_params_from_args(args))
        self.period = 1 / args.tick_hz
        self.limits = np.array(
            self.parameter("velocity_limits", ARM_JOINT_VELOCITY_LIMITS_RAD_S)
        )
        self.enabled = self.parameter("enabled", True)
        self.timeout = self.parameter("target_timeout", 0.1)
        self.horizon = Duration(
            seconds=self.parameter("time_from_start", 0.01)
        ).to_msg()
        self.measured = None
        self.previous = None  # IDLE until both hands and joint feedback are available.
        self.targets = {}
        self.received = {}
        self.arm, self.finger = {}, {}
        self.subscribe_feedback(self.measurement)
        for side in SIDES:
            self.create_subscription(
                EndEffectorTarget,
                f"/vr/{side}/target",
                partial(self.target, side),
                LATEST,
            )
            self.arm[side] = self.create_publisher(
                JointTrajectory,
                f"/{side}_joint_trajectory_controller/joint_trajectory",
                1,
            )
            self.finger[side] = self.create_publisher(
                Float64, f"/{side}_gripper_controller/reference", 1
            )
        self.create_subscription(String, "/vr/command", self.command, 10)
        self.create_subscription(
            Bool,
            "/vr/enable",
            self.set_enabled,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.create_timer(self.period, self.tick)

    def measurement(self, q):
        self.measured = q

    def target(self, side, msg):
        p, r = msg.pose.position, msg.pose.orientation
        self.targets[side] = ([p.x, p.y, p.z, r.w, r.x, r.y, r.z], msg.gripper)
        self.received[side] = time.monotonic()

    def publish_point(self, side, positions, velocities):
        point = JointTrajectoryPoint(
            positions=positions.tolist(),
            velocities=velocities,
            time_from_start=self.horizon,
        )
        self.arm[side].publish(
            JointTrajectory(joint_names=JOINTS[side][:7], points=[point])
        )

    def stop(self):
        if self.previous is not None:
            for side in SIDES:
                self.publish_point(side, self.previous[side], [0.0] * 7)
        self.previous = None
        self.received.clear()
        self.targets.clear()

    def command(self, msg):
        if msg.data == "quit":
            self.stop()

    def set_enabled(self, msg):
        if msg.data == self.enabled:
            return
        self.enabled = msg.data
        if not self.enabled:
            self.stop()
        self.get_logger().info(
            f"VR control {'enabled' if self.enabled else 'disabled'}"
        )

    def tick(self):
        if not self.enabled:
            return
        now = time.monotonic()
        fresh = sum(now - stamp <= self.timeout for stamp in self.received.values())
        if self.previous is None:
            if fresh != len(SIDES) or self.measured is None:
                return
            self.kin.sync(self.measured.ravel())
            self.previous = {side: q[:7] for side, q in zip(SIDES, self.measured)}
            self.last_time = None
        elif not fresh:
            age = now - max(self.received.values())
            self.stop()
            self.get_logger().info(
                f"VR targets expired after {age * 1000:.2f} ms, entering IDLE"
            )
            return

        for side in SIDES:
            pose, finger = self.targets[side]
            self.kin.set_target(side, pose)
            self.kin.set_gripper(side, finger)
        result = self.kin.solve()
        if result is None:
            return
        now = time.monotonic()
        elapsed = self.period if self.last_time is None else now - self.last_time
        for side, q in zip(SIDES, result.reshape(2, 8)):
            position, velocity = limit_reference(
                self.previous[side], q[:7], elapsed, self.limits
            )
            self.publish_point(side, position, velocity.tolist())
            self.finger[side].publish(Float64(data=self.grippers[side].to_ros(q[7])))
            self.previous[side] = position
        self.last_time = now


def main():
    rclpy.init()
    node = IkNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
