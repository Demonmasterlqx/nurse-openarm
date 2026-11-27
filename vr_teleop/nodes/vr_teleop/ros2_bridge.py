# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import os
import signal
import time
from xml.etree import ElementTree

import dora
import numpy as np
import pyarrow as pa
import rclpy
from dora_openarm_kinematics.ik import extract_values
from dora_openarm_webxr.frames import ros_pose
from geometry_msgs.msg import TransformStamped
from openarm_control.config import ARM_JOINT_VELOCITY_LIMITS_RAD_S
from openarm_mit_bringup.openarm_mode import switch_mode
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from trajectory_msgs.msg import JointTrajectoryPoint

from .mapping import JOINTS, SIDES, Gripper, limit_reference


TF_FRAMES = {
    "pose_world": ("vr_arm_origin", "vr_world"),
    "pose_reference": ("vr_world", "vr_head"),
    "controller_right": ("vr_world", "vr_right_controller"),
    "controller_left": ("vr_world", "vr_left_controller"),
    "target_right": ("vr_arm_origin", "vr_right_target"),
    "target_left": ("vr_arm_origin", "vr_left_target"),
}


def _arm_origin_transform(robot, arm_type):
    """Derive the active arm model's MJCF arm_origin pose from its URDF."""
    if arm_type == "v1.0":
        mounts = [
            robot.find(f"joint[@name='openarm_{side}_link0_mount_joint']")
            for side in ("left", "right")
        ]
        parent = mounts[0].find("parent").get("link")
        positions = np.array(
            [
                np.fromstring(joint.find("origin").get("xyz"), sep=" ")
                for joint in mounts
            ]
        )
        return parent, positions.mean(axis=0), Rotation.identity()
    if arm_type == "v2.0":
        joint = robot.find("joint[@name='openarm_body_arm_origin_joint']")
        origin = joint.find("origin")
        return (
            joint.find("parent").get("link"),
            np.fromstring(origin.get("xyz"), sep=" "),
            Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")),
        )
    raise ValueError(f"unsupported arm_type {arm_type!r}")


def _transform(parent, child, pose, stamp):
    message = TransformStamped()
    message.header.stamp = stamp
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x = float(pose[0])
    message.transform.translation.y = float(pose[1])
    message.transform.translation.z = float(pose[2])
    message.transform.rotation.x = float(pose[4])
    message.transform.rotation.y = float(pose[5])
    message.transform.rotation.z = float(pose[6])
    message.transform.rotation.w = float(pose[3])
    return message


class TfBridge(Node):
    def __init__(self):
        super().__init__("openarm_vr_tf")
        self.arm_type = self.declare_parameter(
            "arm_type", "v1.0", ParameterDescriptor(read_only=True)
        ).value
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(
            String,
            "/robot_description",
            self.description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def description(self, msg):
        parent, position, rotation = _arm_origin_transform(
            ElementTree.fromstring(msg.data), self.arm_type
        )
        self.static_tf.sendTransform(
            _transform(
                parent,
                "vr_arm_origin",
                [*position, *rotation.as_quat(scalar_first=True)],
                self.get_clock().now().to_msg(),
            )
        )

    def publish_tf_batch(self, pending):
        stamp = self.get_clock().now().to_msg()
        messages = []
        for name, value in pending.items():
            parent, child = TF_FRAMES[name]
            pose = value.field("pose")[0].values.to_numpy()[:7]
            if parent == "vr_world":
                pose = ros_pose(pose)
            messages.append(_transform(parent, child, pose, stamp))
        self.tf.sendTransform(messages)

    def run(self, flow):
        webxr = "pose_reference" in flow.node_config()["inputs"]
        while rclpy.ok():
            pending = {}
            for event in flow.drain():
                if event["type"] in ("STOP", "INPUT_CLOSED"):
                    return
                if event["type"] == "INPUT":
                    pending[event["id"]] = event["value"]
            if webxr:
                # Sample the running IK filter when the corresponding hand arrives.
                for side in SIDES:
                    if f"controller_{side}" not in pending:
                        pending.pop(f"target_{side}", None)
            rclpy.spin_once(self, timeout_sec=0)
            if pending:
                self.publish_tf_batch(pending)
            time.sleep(1 / 90)


def tf_main():
    # Let IK and the control bridge run first when all cores are occupied.
    os.nice(5)
    flow = dora.Node()
    rclpy.init()
    bridge = TfBridge()
    try:
        bridge.run(flow)
    finally:
        bridge.destroy_node()
        rclpy.try_shutdown()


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
            "ik_open_angle", 0.044, ParameterDescriptor(read_only=True)
        ).value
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
            s: self.create_publisher(Float64, f"/{s}_gripper_controller/reference", 1)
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
        for side in SIDES:
            limit = robot.find(f"joint[@name='{JOINTS[side][-1]}']/limit")
            endpoint = max(
                (float(limit.attrib[k]) for k in ("lower", "upper")), key=abs
            )
            self.grippers[side] = Gripper(
                np.copysign(self.open_angle, endpoint), endpoint
            )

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
        self.finger[side].publish(Float64(data=self.grippers[side].to_ros(q[7])))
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
                if seeded:
                    self.hold_paused_arms()
                    flow.send_output("tick", event["value"])
                elif not waiting and self.measured is not None:
                    flow.send_output(
                        "position", pa.array(self.measured.ravel(), type=pa.float32())
                    )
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
    # Keep the ROS wait set registered across the 500 Hz control ticks.
    executor = rclpy.get_global_executor()
    executor.add_node(bridge)
    try:
        switch_mode(bridge, "teleop")
        try:
            bridge.subscribe_feedback()
            bridge.run(flow, lambda: stopped)
        finally:
            switch_mode(bridge, "trajectory")
    finally:
        executor.remove_node(bridge)
        bridge.destroy_node()
        rclpy.shutdown()
