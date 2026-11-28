"""ROS trajectory and gripper clients shared by the player and motion server."""

from threading import Event
from xml.etree import ElementTree as ET

import numpy as np
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from .trajectory import FINGERS, JOINTS, SIDES


def wait(future, timeout=5.0):
    ready = Event()
    future.add_done_callback(lambda _: ready.set())
    if not ready.wait(timeout):
        raise TimeoutError("ROS request timed out")
    return future.result()


def require_kinematics(node, model):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    ok, msg = wait_for_message(
        String, node, "/robot_description", qos_profile=qos, time_to_wait=5.0
    )
    if not ok:
        raise TimeoutError("missing /robot_description")

    def joints(root):
        return {
            j.get("name"): ET.canonicalize(ET.tostring(j), strip_text=True)
            for j in root.findall("joint")
        }

    if joints(ET.fromstring(msg.data)) != joints(model.root):
        raise RuntimeError("robot_description differs from the v1/default_bimanual kinematics")


def client(node, action, path):
    result = ActionClient(node, action, path)
    if not result.wait_for_server(timeout_sec=5.0):
        raise RuntimeError(f"action server unavailable: {path}")
    return result


def arm_goals(trajectory):
    q, v, a = trajectory.sample(trajectory.times)
    goals = []
    for k in (0, 7):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS[k : k + 7]
        for i, t in enumerate(trajectory.times):
            goal.trajectory.points.append(
                JointTrajectoryPoint(
                    positions=q[i, k : k + 7].tolist(),
                    velocities=v[i, k : k + 7].tolist(),
                    accelerations=a[i, k : k + 7].tolist(),
                    time_from_start=Duration(seconds=t).to_msg(),
                )
            )
        goals.append(goal)
    return goals


def finger_events(trajectory):
    """Include exact endpoints and sample each moving finger at 10 Hz."""
    values = trajectory.spline(trajectory.times)[:, 14:]
    yield 0.0, list(enumerate(values[0]))
    for k, dt in enumerate(np.diff(trajectory.times)):
        moving = np.flatnonzero(abs(values[k + 1] - values[k]) > 1e-12)
        if len(moving):
            steps = int(np.ceil(dt / 0.1))
            for step in range(1, steps + 1):
                t = trajectory.times[k + 1] - dt * ((steps - step) / steps)
                q = trajectory.spline(t)
                yield t, [(i, q[14 + i]) for i in moving]


def positions(msg):
    fields = dict(zip(msg.name, msg.position))
    return np.array([fields[n] for n in JOINTS + FINGERS])


class Controllers:
    def __init__(self, node):
        self.received = Event()
        node.create_subscription(JointState, "/joint_states", self.observe, qos_profile_sensor_data)
        self.arms = [
            client(
                node,
                FollowJointTrajectory,
                f"/{s}_joint_trajectory_controller/follow_joint_trajectory",
            )
            for s in SIDES
        ]
        self.fingers = [
            client(node, GripperCommand, f"/{s}_gripper_controller/gripper_cmd") for s in SIDES
        ]

    def observe(self, msg):
        self.latest = msg
        self.received.set()

    def current_positions(self):
        self.received.clear()
        if not self.received.wait(5.0):
            raise TimeoutError("missing /joint_states")
        return positions(self.latest)

    def send_arms(self, path, start):
        requests = []
        for arm, goal in zip(self.arms, arm_goals(path)):
            goal.trajectory.header.stamp = start.to_msg()
            requests.append(arm.send_goal_async(goal))
        try:
            handles = [wait(request) for request in requests]
        except TimeoutError:
            # A controller may accept after its peer times out.
            for request in requests:
                request.add_done_callback(self.cancel_late_goal)
            raise
        accepted = [(h, h.get_result_async()) for h in handles if h.accepted]
        if len(accepted) != len(handles):
            self.cancel_unfinished(accepted)
            raise RuntimeError(f"arm goal rejected: {[h.accepted for h in handles]}")
        return accepted

    @staticmethod
    def cancel_late_goal(request):
        handle = request.result()
        if handle.accepted:
            handle.cancel_goal_async()

    @staticmethod
    def cancel_unfinished(active):
        for handle, result in active:
            if not result.done():
                wait(handle.cancel_goal_async())
                wait(result)

    def finger(self, index, target):
        goal = GripperCommand.Goal()
        goal.command.position = target
        handle = wait(self.fingers[index].send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError(f"{SIDES[index]} finger command rejected")
        return handle.get_result_async()
