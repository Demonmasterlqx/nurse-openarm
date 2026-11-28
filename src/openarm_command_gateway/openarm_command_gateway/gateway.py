"""Cooperative lease arbitration and four-actuator parking."""

import math
import secrets
import signal
from threading import Event
import time

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.msg import ControllerManagerActivity
from std_msgs.msg import Float64
from action_msgs.srv import CancelGoal
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openarm_control_msgs.msg import ControlOwner
from openarm_control_msgs.srv import AcquireControl, ReleaseControl


SIDES = ("left", "right")


def fresh(msg, now):
    return (
        msg is not None
        and 0 <= (now - Time.from_msg(msg.header.stamp, now.clock_type)).nanoseconds <= 120_000_000
    )


def arm_hold(positions, side):
    names = [f"openarm_{side}_joint{i}" for i in range(1, 8)]
    q = [positions.get(n, math.nan) for n in names]
    if not all(map(math.isfinite, q)):
        return None
    return JointTrajectory(
        joint_names=names,
        points=[JointTrajectoryPoint(positions=q, velocities=[0.0] * 7, accelerations=[0.0] * 7)],
    )


def measured_holds(msg, now):
    if not fresh(msg, now):
        return None
    positions = dict(zip(msg.name, msg.position))
    holds = {s: arm_hold(positions, s) for s in SIDES}
    return holds if all(holds.values()) else None


class Gateway(Node):
    def __init__(self):
        super().__init__("command_gateway")
        self.owner = ""
        self.deadline = 0.0
        self.token = ""
        self.reserve = self.declare_parameter("reserve_for", "").value
        self.speed = self.declare_parameter("parking_speed", 0.5).value
        if not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError("parking_speed must be positive and finite (rad/s)")
        self.parking = True
        self.restart_until = time.monotonic() + 5.0
        self.until = self.restart_until
        self.issued = False
        self.cancel_replies = {}
        self.routes = {}
        self.references = {}
        self.grippers = {}
        for side in SIDES:
            self.create_subscription(
                JointTrajectoryControllerState,
                f"/{side}_joint_trajectory_controller/controller_state",
                lambda msg, s=side: self.references.update({s: msg}),
                1,
            )
            self.grippers[side] = self.create_publisher(
                Float64, f"/{side}_gripper_controller/reference", 1
            )
        self.joint_state = None
        self.create_subscription(
            JointState,
            "/joint_states",
            self.observe,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.stops = {
            side: self.create_publisher(
                JointTrajectory, f"/{side}_joint_trajectory_controller/joint_trajectory", 2
            )
            for side in SIDES
        }
        self.direct = {side: self.create_publisher(
            JointTrajectoryPoint, f"/{side}_mit_controller/reference", 1) for side in SIDES}
        self.cancels = [
            self.create_client(
                CancelGoal,
                f"/{side}_joint_trajectory_controller/follow_joint_trajectory/_action/cancel_goal",
            )
            for side in SIDES
        ]
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ControllerManagerActivity, "/controller_manager/activity", self.activity, qos)
        self.publisher = self.create_publisher(ControlOwner, "/openarm/control/owner", qos)
        self.create_service(AcquireControl, "/openarm/control/acquire", self.acquire)
        self.create_service(ReleaseControl, "/openarm/control/release", self.release)
        self.create_timer(0.5, self.tick)
        self.publish()

    def observe(self, msg):
        self.joint_state = msg

    def activity(self, msg):
        states = {c.name: c.state.label for c in msg.controllers}
        routes = {s: states.get(s + "_joint_trajectory_controller") for s in SIDES
                  if states.get(s + "_mit_controller") == "active"
                  and states.get(s + "_gripper_controller") == "active"}
        if routes != self.routes:
            # A stop sent to the previous route does not park the new route.
            self.issued = False
            for side in SIDES:
                if routes.get(side) != self.routes.get(side):
                    self.references.pop(side, None)
            self.routes = routes

    def park_arm(self, positions, side, now):
        hold = arm_hold(positions, side)
        if hold is None:
            return None
        point = hold.points[0]
        route = self.routes.get(side)
        if route == "inactive" and self.direct[side].get_subscription_count():
            if not self.issued:
                self.direct[side].publish(point)
            return 0.01
        state = self.references.get(side)
        if route != "active" or not fresh(state, now) or not self.stops[side].get_subscription_count():
            return None
        ref = dict(zip(state.joint_names, state.reference.positions))
        if not all(math.isfinite(ref.get(n, math.nan)) for n in hold.joint_names):
            return None
        dt = max(0.01, max(abs(ref[n] - q) for n, q in zip(hold.joint_names, point.positions)) / self.speed)
        if not self.issued:
            point.time_from_start = Duration(seconds=dt).to_msg()
            self.stops[side].publish(hold)
        return dt

    def start_parking(self):
        self.owner = self.token = ""
        self.parking = True
        self.issued = False
        self.until = 0.0

    def advance(self):
        clock = time.monotonic()
        if self.owner and clock >= self.deadline:
            if self.owner == self.reserve:
                self.get_logger().error("Startup homing failed: reserved lease expired")
                self.reserve = ""
            self.start_parking()
        if not self.parking:
            return
        # An old client can still submit a goal just before its local lease ends.
        # Repeat the stop at the end of the reboot quarantine before admitting anyone.
        final_restart_stop = self.restart_until is not None and clock >= self.restart_until
        if final_restart_stop:
            self.issued = False
            if all(reply.done() for reply in self.cancel_replies.values()):
                self.restart_until = None
            else:
                self.get_logger().error(
                    "Restart parking awaits JTC cancel-all replies", throttle_duration_sec=2.0
                )
        now = self.get_clock().now()
        positions = (
            dict(zip(self.joint_state.name, self.joint_state.position))
            if fresh(self.joint_state, now)
            else {}
        )
        complete = True
        longest = 0.01
        for side, cancel in zip(SIDES, self.cancels):
            duration = self.park_arm(positions, side, now)
            if duration is None:
                complete = False
            else:
                longest = max(longest, duration)
            finger = positions.get(f"openarm_{side}_finger_joint1", math.nan)
            if math.isfinite(finger) and self.grippers[side].get_subscription_count():
                if not self.issued:
                    self.grippers[side].publish(Float64(data=finger))
            else:
                complete = False
            if cancel.service_is_ready():
                pending = self.cancel_replies.get(side)
                if not self.issued and (pending is None or pending.done()):
                    self.cancel_replies[side] = cancel.call_async(CancelGoal.Request())
            else:
                complete = False
        if not complete:
            self.issued = False
            self.get_logger().error(
                "Parking awaits controller activity, connected command paths and fresh feedback",
                throttle_duration_sec=2.0,
            )
        elif not self.issued:
            self.until = max(self.until, clock + longest + (0.0 if final_restart_stop else 0.3))
            self.issued = True
        elif clock >= self.until:
            if all(reply.done() for reply in self.cancel_replies.values()):
                self.cancel_replies.clear()
                self.parking = False
            else:
                self.get_logger().error(
                    "Parking awaits JTC cancel-all replies", throttle_duration_sec=2.0
                )

    def tick(self):
        self.advance()
        self.publish()

    def publish(self):
        now = self.get_clock().now()
        msg = ControlOwner(owner=self.owner, parking=self.parking)
        msg.header.stamp = now.to_msg()
        if self.owner:
            msg.lease_until = (
                now + Duration(seconds=max(0.0, self.deadline - time.monotonic()))
            ).to_msg()
        self.publisher.publish(msg)

    def acquire(self, request, response):
        self.advance()
        if request.token:
            eligible = bool(self.owner) and (request.owner, request.token) == (
                self.owner,
                self.token,
            )
        else:
            eligible = not self.owner and (not self.reserve or request.owner == self.reserve)
        response.granted = (
            not self.parking
            and eligible
            and 0 < request.lease_s <= 5
            and request.owner in ("bringup", "care_motion", "vr", "moveit")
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
        self.advance()
        response.released = (
            bool(self.owner)
            and time.monotonic() < self.deadline
            and (request.owner, request.token) == (self.owner, self.token)
        )
        if response.released:
            if self.reserve == self.owner:
                self.reserve = ""
            self.start_parking()
            self.advance()
        self.publish()
        return response


def main() -> None:
    # Finish the current DDS take before destroying the context on launch shutdown.
    stopped = Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: stopped.set())
    signal.signal(signal.SIGTERM, lambda *_: stopped.set())
    node = Gateway()
    try:
        while not stopped.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
