# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import json
import signal
import time
from functools import partial
from xml.etree import ElementTree

import dora
import numpy as np
import pyarrow as pa
import rclpy
from dora_openarm_webxr.frames import ros_pose
from geometry_msgs.msg import TransformStamped
from openarm_control_msgs.msg import DriveState, EndEffectorTarget
from openarm_vr_ik.mapping import SIDES, target_message
from openarm_vr_ik.qos import LATCHED, LATEST
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, Empty, Float32, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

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
                EndEffectorTarget, f"/vr/webxr/{side}/target", LATEST
            )
            for side in SIDES
        }
        self.controls = {}
        for side, buttons in (("right", "ab"), ("left", "xy")):
            for button in buttons:
                self.controls[f"button_{button}"] = self.create_publisher(
                    Bool, f"/vr/{side}/{button}", LATEST
                )
            for axis in ("joystick_x", "joystick_y", "grip"):
                self.controls[f"{axis}_{side}"] = self.create_publisher(
                    Float32, f"/vr/{side}/{axis}", LATEST
                )
        self.enable_pub = self.create_publisher(Bool, "/vr/webxr/enable_request", 10)
        self.toggle_pub = self.create_publisher(Empty, "/vr/webxr/toggle", 10)
        # A toggles motor power on both arms through the hardware interface.
        self.drive_enable_pub = self.create_publisher(Bool, "/openarm/enable", 10)
        self.drive_states = {}
        for side in SIDES:
            self.create_subscription(
                DriveState,
                f"/openarm/{side}/drive_state",
                partial(self.drive_states.__setitem__, side),
                LATCHED,
            )
        self.button_states = {}
        self.status_pub = self.create_publisher(String, "/vr/status", LATCHED)
        self.target_times = dict.fromkeys(self.targets, -float("inf"))
        self.arm_type = self.declare_parameter(
            "arm_type", "v1.0", ParameterDescriptor(read_only=True)
        ).value
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(
            String, "/robot_description", self.description, LATCHED
        )
        self.status = "waiting"
        self.status_pub.publish(String(data=self.status))

    def set_status(self, status):
        if status != self.status:
            self.status = status
            self.status_pub.publish(String(data=status))

    def publish_control(self, name, data):
        pub = self.controls[name]
        pub.publish(pub.msg_type(data=data))
        if name == "button_b" and data and not self.button_states.get(name):
            self.toggle_pub.publish(Empty())
        if name == "button_a" and data and not self.button_states.get(name):
            # Any arm that is powered or powering up makes A a stop.
            powered = any(
                msg.state in (DriveState.ENABLED, DriveState.ENABLING)
                for msg in self.drive_states.values()
            )
            self.drive_enable_pub.publish(Bool(data=not powered))
        if name.startswith("button_"):
            self.button_states[name] = data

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

    def publish_target(self, name, pose, sample_ns, now):
        stamp = Time(nanoseconds=sample_ns).to_msg()
        self.targets[name].publish(target_message(pose[:7], pose[7], stamp))
        age = (self.get_clock().now().nanoseconds - sample_ns) * 1e-9
        self.target_times[name] = now - age if age >= 0 else -float("inf")

    def publish_tf_batch(self, pending):
        stamp = self.get_clock().now().to_msg()
        messages = []
        for name, pose in pending.items():
            parent, child = TF_FRAMES[name]
            pose = pose[:7]
            if parent == "vr_world":
                pose = ros_pose(pose)
            messages.append(_transform(parent, child, pose, stamp))
        self.tf.sendTransform(messages)

    def run(self, flow):
        state = {"enabled": False, "active": False}
        received_state = False

        def send_state(field, msg):
            nonlocal received_state
            if received_state and state[field] == msg.data:
                return
            received_state = True
            state[field] = msg.data
            flow.send_output("teleop_state", pa.array([state]))

        self.create_subscription(
            Bool, "/vr/enable", partial(send_state, "enabled"), LATCHED
        )
        self.create_subscription(
            Bool, "/vr/active", partial(send_state, "active"), LATCHED
        )
        pending = {}
        next_tf = time.monotonic() + 1 / 90
        while rclpy.ok():
            event = flow.next(timeout=max(0.0, next_tf - time.monotonic()))
            if event is None or event["type"] in ("STOP", "INPUT_CLOSED"):
                return
            if event["type"] == "ERROR" and not event["error"].startswith(
                "Timeout event stream error: Receiver timed out"
            ):
                self.get_logger().error(event["error"])
                raise RuntimeError(event["error"])
            now = time.monotonic()
            ready = False
            if event["type"] == "INPUT":
                name, value = event["id"], event["value"]
                if name == "status":
                    ready = value[0].as_py() == "ready"
                elif name == "button_changes":
                    for control, pressed in value[0].as_py().items():
                        self.publish_control(control, pressed)
                elif name == "tracking_frame":
                    frame = json.loads(value[0].as_py())
                    for pose_name, pose in frame["poses"].items():
                        if pose_name in self.targets:
                            self.publish_target(
                                pose_name, pose, event["metadata"]["sample_ns"], now
                            )
                    pending.update(frame["poses"])
                    for control, data in frame["controls"].items():
                        # Sampled button levels refresh the ROS topics. Only the
                        # ordered button stream can introduce a transition.
                        if (
                            control.startswith("button_")
                            and self.button_states.get(control) != data
                        ):
                            continue
                        if control in self.controls:
                            self.publish_control(control, data)
                elif name in self.controls:
                    self.publish_control(name, value[0].as_py())
                else:
                    pose = value.field("pose")[0].values.to_numpy()
                    if name in self.targets:
                        self.publish_target(
                            name, pose, event["metadata"]["sample_ns"], now
                        )
                    pending[name] = pose
            if ready or self.status != "waiting":
                if now - min(self.target_times.values()) <= 0.1:
                    self.set_status("tracking")
                elif ready:
                    self.set_status("ready")
                elif self.status == "tracking":
                    self.set_status("lost")
            if now >= next_tf:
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
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = TfBridge()
    try:
        node.run(flow)
    except KeyboardInterrupt:
        pass
    finally:
        node.enable_pub.publish(Bool(data=False))
        node.set_status("ended")
        node.destroy_node()
        rclpy.try_shutdown()
