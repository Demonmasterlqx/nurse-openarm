"""Control ownership arbiter for both arms and grippers.

Node `command_gateway`.

  /openarm/control/acquire  openarm_control_msgs/srv/AcquireControl
  /openarm/control/release  openarm_control_msgs/srv/ReleaseControl
  /openarm/control/owner    openarm_control_msgs/msg/ControlOwner
                            (depth 1, transient local; on change and at 2 Hz)

One owner at a time, held by a lease. Acquire is granted when nobody holds
the arms, the holder's lease has expired, or the caller already holds it.
There is no preemption. Expiry is checked on every request and by the 2 Hz
timer, which publishes the change.

V1 is cooperative: the gateway does not intercept commands. Participants:
  bringup       startup homing
  care_motion   care_motion_server acquires before each motion
  vr            openarm_vr_ik acquires when it engages and stays idle when refused
  moveit        not integrated yet (documented gap)
"""

import math
import secrets
import time

import rclpy
from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openarm_control_msgs.msg import ControlOwner
from openarm_control_msgs.srv import AcquireControl, ReleaseControl


SIDES = ("left", "right")


def measured_holds(msg, now):
    """One zero-velocity hold per arm, in the JTC joint order."""
    if msg is None:
        return None
    age = now - Time.from_msg(msg.header.stamp, now.clock_type)
    if not 0 <= age.nanoseconds <= 120_000_000:
        return None
    positions = dict(zip(msg.name, msg.position))
    holds = {}
    for side in SIDES:
        names = [f"openarm_{side}_joint{i}" for i in range(1, 8)]
        if not positions.keys() >= set(names):
            return None
        q = [positions[n] for n in names]
        if not all(map(math.isfinite, q)):
            return None
        holds[side] = JointTrajectory(
            joint_names=names,
            points=[
                JointTrajectoryPoint(positions=q, velocities=[0.0] * 7, accelerations=[0.0] * 7)
            ],
        )
    return holds


class Gateway(Node):
    def __init__(self):
        super().__init__("command_gateway")
        self.owner = ""
        self.deadline = 0.0
        self.token = ""
        self.joint_state = None
        self.create_subscription(JointState, "/joint_states", self.observe,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.stops = {
            side: self.create_publisher(
                JointTrajectory, f"/{side}_joint_trajectory_controller/joint_trajectory", 2
            )
            for side in SIDES
        }
        self.cancels = [
            self.create_client(
                CancelGoal,
                f"/{side}_joint_trajectory_controller/follow_joint_trajectory/_action/cancel_goal",
            )
            for side in SIDES
        ]
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(ControlOwner, "/openarm/control/owner", qos)
        self.create_service(AcquireControl, "/openarm/control/acquire", self.acquire)
        self.create_service(ReleaseControl, "/openarm/control/release", self.release)
        self.create_timer(0.5, self.tick)
        self.publish()

    def observe(self, msg):
        self.joint_state = msg

    def expire(self):
        if not self.owner or time.monotonic() < self.deadline:
            return
        first_attempt = bool(self.token)
        self.token = ""
        now = self.get_clock().now()
        holds = measured_holds(self.joint_state, now)
        if holds is not None:
            for side, hold in holds.items():
                self.stops[side].publish(hold)
            self.owner = ""
            return
        # JTC can cancel old action goals using its own state even when the broadcaster is silent.
        if first_attempt:
            self.get_logger().error("Lease expired without a fresh, complete /joint_states sample")
            request = CancelGoal.Request(goal_info=GoalInfo(stamp=now.to_msg()))
            for client in self.cancels:
                if client.service_is_ready():
                    client.call_async(request)

    def tick(self):
        self.expire()
        self.publish()

    def publish(self):
        now = self.get_clock().now()
        msg = ControlOwner(owner=self.owner)
        msg.header.stamp = now.to_msg()
        if self.owner:
            msg.lease_until = (
                now + Duration(seconds=max(0.0, self.deadline - time.monotonic()))
            ).to_msg()
        self.publisher.publish(msg)

    def acquire(self, request, response):
        self.expire()
        response.granted = (
            request.owner in ("bringup", "care_motion", "vr", "moveit")
            and 0 < request.lease_s <= 5
            and (
                not self.owner
                or (
                    time.monotonic() < self.deadline
                    and (request.owner, request.token) == (self.owner, self.token)
                )
            )
        )
        if response.granted:
            if not self.owner:
                self.token = secrets.token_urlsafe(24)
            response.token = self.token
            self.owner = request.owner
            self.deadline = time.monotonic() + request.lease_s
        self.publish()
        response.current_owner = self.owner
        return response

    def release(self, request, response):
        self.expire()
        response.released = (
            bool(self.owner)
            and time.monotonic() < self.deadline
            and (request.owner, request.token) == (self.owner, self.token)
        )
        if response.released:
            self.owner = self.token = ""
        self.publish()
        return response


def main() -> None:
    rclpy.init()
    node = Gateway()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
