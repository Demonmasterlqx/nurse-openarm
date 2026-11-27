# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import time
from xml.etree import ElementTree

import dora
import numpy as np
import rclpy
from dora_openarm_webxr.frames import ros_pose
from geometry_msgs.msg import TransformStamped
from openarm_control_msgs.msg import EndEffectorTarget
from openarm_vr_ik.mapping import SIDES, target_message
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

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
        super().__init__("openarm_vr_ros2_pub")
        self.targets = {
            f"target_{side}": self.create_publisher(
                EndEffectorTarget, f"/vr/{side}/target", LATEST
            )
            for side in SIDES
        }
        self.commands = self.create_publisher(String, "/vr/command", 10)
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
        pending = {}
        next_tf = time.monotonic() + 1 / 90
        while rclpy.ok():
            event = flow.next(timeout=max(0.0, next_tf - time.monotonic()))
            if event is None or event["type"] in ("STOP", "INPUT_CLOSED"):
                return
            if event["type"] == "INPUT":
                name, value = event["id"], event["value"]
                if name == "command":
                    self.commands.publish(String(data=value[0].as_py()))
                else:
                    if name in self.targets:
                        pose = value.field("pose")[0].values.to_numpy()
                        stamp = self.get_clock().now().to_msg()
                        self.targets[name].publish(
                            target_message(pose[:7], pose[7], stamp)
                        )
                    pending[name] = value
            if time.monotonic() >= next_tf:
                rclpy.spin_once(self, timeout_sec=0)
                for side in SIDES:
                    if f"controller_{side}" not in pending:
                        pending.pop(f"target_{side}", None)
                if pending:
                    self.publish_tf_batch(pending)
                    pending.clear()
                next_tf = time.monotonic() + 1 / 90


def main():
    flow = dora.Node()
    rclpy.init()
    node = TfBridge()
    try:
        node.run(flow)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
