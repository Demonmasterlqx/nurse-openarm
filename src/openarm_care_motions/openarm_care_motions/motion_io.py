"""Publish synchronized arm trajectories."""

from time import sleep

from openarm_mit_bringup.motion_clients import fresh
from openarm_mit_bringup.robot_model import joint_values, positions
from rclpy.duration import Duration
from rclpy.qos import QoSCompatibility, qos_check_compatible, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .trajectory import JOINTS, SIDES


def arm_messages(trajectory, start):
    q, v, a = trajectory.sample(trajectory.times)
    for k in (0, 7):
        msg = JointTrajectory(joint_names=JOINTS[k : k + 7])
        msg.header.stamp = start.to_msg()
        for i, t in enumerate(trajectory.times):
            msg.points.append(
                JointTrajectoryPoint(
                    positions=q[i, k : k + 7].tolist(),
                    velocities=v[i, k : k + 7].tolist(),
                    accelerations=a[i, k : k + 7].tolist(),
                    time_from_start=Duration(seconds=t).to_msg(),
                )
            )
        yield msg


class Controllers:
    def __init__(self, node, executor, *, require_controllers=False):
        self.require_controllers = require_controllers
        self.node = node
        self.clock = node.get_clock()
        self.executor = executor
        self.arms = [
            node.create_publisher(
                JointTrajectory, f"/{s}_joint_trajectory_controller/joint_trajectory", 1
            )
            for s in SIDES
        ]
        self.latest = None
        self.feedback_problem = "no fresh /joint_states"
        node.create_subscription(
            JointState, "/joint_states", self.observe, qos_profile_sensor_data
        )

    def observe(self, msg):
        self.latest = msg

    def spin(self):
        self.executor.spin_once(timeout_sec=0.01)
        # Sample the 1 kHz broadcaster at playback rate. DDS keeps recent states.
        sleep(0.005)

    def observation(self, now):
        msg = self.latest
        if not fresh(msg, now):
            self.feedback_problem = "no fresh /joint_states"
            return None
        try:
            q = positions(msg)
            v = joint_values(msg.name, msg.velocity, JOINTS)
        except ValueError as exc:
            self.feedback_problem = str(exc)
            return None
        return Time.from_msg(msg.header.stamp, now.clock_type), q, v

    def missing_topics(self):
        if not self.require_controllers:
            return [pub.topic_name for pub in self.arms if not pub.get_subscription_count()]
        # The recorder can match before the controller's volatile subscription.
        missing = []
        for side, pub in zip(SIDES, self.arms):
            writers = self.node.get_publishers_info_by_topic(pub.topic_name)
            offered = next(
                (w.qos_profile for w in writers if w.node_name == self.node.get_name()), None
            )
            endpoints = self.node.get_subscriptions_info_by_topic(pub.topic_name)
            readers = [
                e.node_name
                for e in endpoints
                if offered is not None
                and qos_check_compatible(offered, e.qos_profile)[0] != QoSCompatibility.ERROR
            ]
            controller = f"{side}_joint_trajectory_controller"
            if controller not in readers or pub.get_subscription_count() < len(readers):
                missing.append(pub.topic_name)
        return missing

    def send_arms(self, path, start):
        messages = list(arm_messages(path, start))
        for pub, msg in zip(self.arms, messages):
            if start.nanoseconds and (start - self.clock.now()).nanoseconds < 100_000_000:
                raise TimeoutError("arm submission missed the common start deadline")
            pub.publish(msg)
