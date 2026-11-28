"""ROS trajectory and gripper clients shared by the player and motion server."""

from threading import Event

import numpy as np
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from openarm_mit_bringup.robot_model import POSE_TOLERANCE, resting_positions
from openarm_mit_bringup.motion_clients import ActionClients
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from .trajectory import JOINTS, MARGIN, SIDES

def arm_goals(trajectory):
    q, v, a = trajectory.sample(trajectory.times)
    goals = []
    for k in (0, 7):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS[k : k + 7]
        goal.path_tolerance = [
            JointTolerance(name=n, position=MARGIN) for n in goal.trajectory.joint_names
        ]
        goal.goal_tolerance = [
            JointTolerance(name=n, position=POSE_TOLERANCE) for n in goal.trajectory.joint_names
        ]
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


class Controllers(ActionClients):
    def __init__(self, node):
        self.node = node
        super().__init__(node)
        self.modes = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for side in SIDES:
            node.create_subscription(
                String,
                f"/{side}_mit_controller/control_mode",
                lambda msg, s=side: self.modes.update({s: msg.data}),
                latched,
            )
    def current_positions(self, *, check_fingers=False):
        # Only the planning and handover barriers need a sample. A permanent 1 kHz
        # Python callback competes with lease renewal even while both arms are idle.
        ready = Event()
        latest = None

        def observe(sample):
            nonlocal latest
            latest = sample
            ready.set()

        sub = self.node.create_subscription(
            JointState, "/joint_states", observe, qos_profile_sensor_data
        )
        try:
            if not ready.wait(5.0):
                raise TimeoutError("missing /joint_states")
        finally:
            self.node.destroy_subscription(sub)
        return resting_positions(latest, self.clock.now(), 0.0005 if check_fingers else None)

    def require_impedance(self):
        for side in SIDES:
            if self.modes.get(side) != "impedance":
                raise RuntimeError(
                    f"{side} MIT requires impedance, got {self.modes.get(side, 'unknown')}"
                )

    def send_arms(self, path, start, owns_control):
        return self.send_arm_goals(arm_goals(path), start, owns_control)
