#!/usr/bin/env python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import signal
import time
from functools import partial

import numpy as np
import rclpy
from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import ListControllers
from openarm_control import Kinematics, ik_params_from_args, setup_from_args
from openarm_control.config import ARM_JOINT_VELOCITY_LIMITS_RAD_S
from openarm_control_msgs.msg import EndEffectorTarget
from openarm_control_msgs.srv import AcquireControl, ReleaseControl
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Empty, Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openarm_vr_ik.feedback import ArmNode, stamp_ns
from openarm_vr_ik.mapping import JOINTS, SIDES, limit_reference
from openarm_vr_ik.qos import LATCHED, LATEST


class IkNode(ArmNode):
    def __init__(self):
        super().__init__("openarm_vr_ik")
        args = self.model_args(ik=True)
        self.kin = Kinematics(setup_from_args(args), ik_params_from_args(args))
        self.period = 1 / args.tick_hz
        self.limits = np.array(
            self.parameter("velocity_limits", ARM_JOINT_VELOCITY_LIMITS_RAD_S)
        )
        if self.limits.shape != (7,) or not np.all(
            np.isfinite(self.limits) & (self.limits > 0)
        ):
            raise ValueError(
                "velocity_limits must contain seven finite positive speeds"
            )
        self.enabled = self.parameter("enabled", False)
        self.timeout = self.parameter("target_timeout", 0.1)
        self.solve_timeout = self.parameter("solve_timeout", 0.1)
        for value in (self.timeout, self.solve_timeout):
            if not np.isfinite(value) or value <= 0:
                raise ValueError("VR timeouts must be finite and positive")
        self.horizon = Duration(seconds=self.period).to_msg()
        source = self.parameter("input_source", "webxr")
        if source not in ("webxr", "scripted"):
            raise ValueError("input_source must be webxr or scripted")
        self.jtc_states = {}
        self.finger_states = {}
        self.chain_until = self.next_poll = 0.0
        self.chain_query = None
        self.listing = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.create_subscription(
            ControllerManagerActivity,
            "/controller_manager/activity",
            self.activity,
            LATCHED,
        )
        self.measured = None
        self.previous = None  # Last reference, right[8] then left[8], in IK units.
        self.held = {}
        self.targets = {}
        self.impedance = set()
        self.arm, self.finger = {}, {}
        self.configure_feedback()
        for side in SIDES:
            self.create_subscription(
                String,
                f"/{side}_mit_controller/control_mode",
                partial(self.mode, side),
                LATCHED,
            )
            self.create_subscription(
                EndEffectorTarget,
                f"/vr/{source}/{side}/target",
                partial(self.target, side),
                LATEST,
            )
            self.create_subscription(
                JointTrajectoryControllerState,
                f"/{side}_joint_trajectory_controller/controller_state",
                partial(self.jtc_state, side),
                LATEST,
            )
            self.create_subscription(
                DynamicJointState,
                f"/{side}_gripper_controller/controller_state",
                partial(self.finger_state, side),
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
        self.enable_pub = self.create_publisher(Bool, "/vr/enable", LATCHED)
        self.enable_pub.publish(Bool(data=self.enabled))
        self.create_subscription(Bool, "/vr/enable_request", self.set_enabled, 1)
        self.create_subscription(
            Bool, f"/vr/{source}/enable_request", self.set_enabled, 10
        )
        if source == "webxr":
            self.create_subscription(Empty, "/vr/webxr/toggle", self.toggle, 10)
        self.active_pub = self.create_publisher(Bool, "/vr/active", LATCHED)
        self.active_pub.publish(Bool(data=False))
        self.acquire = self.create_client(AcquireControl, "/openarm/control/acquire")
        self.release = self.create_client(ReleaseControl, "/openarm/control/release")
        self.token = ""
        self.pending = self.releasing = None
        self.next_acquire = self.expires = 0.0
        self.withdrawn = False
        self.timer = self.create_timer(self.period, self.tick)

    def activity(self, msg):
        # Activity has lifecycle states only. A new snapshot invalidates older list replies.
        if self.chain_query is not None:
            self.listing.remove_pending_request(self.chain_query)
            self.chain_query = None
        self.next_poll = self.chain_until = 0.0
        active = {c.name for c in msg.controllers if c.state.label == "active"}
        if not all(
            f"{side}_{controller}_controller" in active
            for side in SIDES
            for controller in ("joint_trajectory", "mit")
        ):
            self.stop("controller chain inactive")

    def poll_chain(self, now):
        if self.chain_query is not None:
            if self.chain_query.done():
                controllers = {
                    c.name: c
                    for c in self.chain_query.result().controller
                    if c.state == "active"
                }
                chained = all(
                    f"{s}_joint_trajectory_controller" in controllers
                    and (mit := controllers.get(f"{s}_mit_controller"))
                    and mit.is_chained
                    for s in SIDES
                )
                self.chain_until = self.poll_sent + 1.0 if chained else 0.0
                self.chain_query = None
            elif now >= self.poll_sent + 1.0:
                self.listing.remove_pending_request(self.chain_query)
                self.chain_query = None
        if self.chain_query is None and now >= self.next_poll:
            self.next_poll = now + 0.5
            if self.listing.service_is_ready():
                self.poll_sent = now
                self.chain_query = self.listing.call_async(ListControllers.Request())

    def jtc_state(self, side, msg):
        self.jtc_states[side] = msg

    def finger_state(self, side, msg):
        stamp = stamp_ns(msg.header.stamp)
        if (
            not 0
            <= self.get_clock().now().nanoseconds - stamp
            <= self.feedback_timeout * 1e9
        ):
            return
        for name, fields in zip(msg.joint_names, msg.interface_values):
            if name == JOINTS[side][-1]:
                position = dict(zip(fields.interface_names, fields.values)).get(
                    "feedback/position", np.nan
                )
                if (
                    np.isfinite(position)
                    and stamp >= self.finger_states.get(side, (0, 0))[0]
                ):
                    self.finger_states[side] = (stamp, position)

    def hold(self, side):
        i = SIDES.index(side)
        # The gripper still reports its own measurement when /joint_states stalls.
        grip = self.finger_states.get(side)
        opening = (
            grip[1]
            if grip and grip[0] > self.measured_stamp
            else self.grippers[side].to_ros(self.measured[i, 7])
        )
        self.publish_reference(side, self.previous[i, :7], opening)

    def takeover_reference(self):
        now = self.get_clock().now().nanoseconds
        reference = self.measured.copy()
        for i, side in enumerate(SIDES):
            msg = self.jtc_states.get(side)
            if (
                msg is None
                or not 0
                <= now - stamp_ns(msg.header.stamp)
                <= self.feedback_timeout * 1e9
            ):
                return None
            positions = dict(zip(msg.joint_names, msg.reference.positions))
            if not all(np.isfinite(positions.get(n, np.nan)) for n in JOINTS[side][:7]):
                return None
            reference[i, :7] = [positions[n] for n in JOINTS[side][:7]]
        return reference

    def measurement(self, q):
        if q is None:
            self.stop("stale or invalid joint feedback")
            return
        self.measured = q

    def mode(self, side, msg):
        if msg.data == "impedance":
            if side not in self.impedance:
                self.impedance.add(side)
                self.impedance_since = time.monotonic()
        else:
            self.impedance.discard(side)
            self.stop(f"{side} mode {msg.data}")

    def target(self, side, msg):
        now = time.monotonic()
        stamp = stamp_ns(msg.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if stamp == 0 or not 0 <= age <= self.timeout:
            return
        p, r = msg.pose.position, msg.pose.orientation
        pose = np.array([p.x, p.y, p.z, r.w, r.x, r.y, r.z])
        if (
            msg.header.frame_id != "vr_arm_origin"
            or not np.isfinite(pose).all()
            or not np.isfinite(msg.gripper)
        ):
            return
        norm = np.linalg.norm(pose[3:])
        if not np.isfinite(norm) or norm < 1e-8:
            return
        pose[3:] /= norm
        if self.previous is not None:
            self.tracking_sides(now)  # Observe a gap before replacing the last sample.
        self.targets[side] = (now - age, pose, msg.gripper)

    def publish_reference(self, side, q, opening):
        # Position-only points give JTC a linear segment from its current desired state.
        point = JointTrajectoryPoint(positions=q.tolist(), time_from_start=self.horizon)
        trajectory = JointTrajectory(joint_names=JOINTS[side][:7], points=[point])
        if time.monotonic() < self.expires:
            self.arm[side].publish(trajectory)
        if time.monotonic() < self.expires:
            self.finger[side].publish(Float64(data=opening))

    def return_token(self, token):
        return self.release.call_async(ReleaseControl.Request(owner="vr", token=token))

    def release_token(self, token):
        self.releasing = self.return_token(token)
        self.release_deadline = time.monotonic() + 1.0

    def return_withdrawn_grant(self, future):
        response = future.result()
        if response.granted:
            self.return_token(response.token)

    def lease_reply(self, future):
        if self.pending is future and not self.read_lease(time.monotonic()):
            self.stop("lease expired or renewal refused", lost=True)

    def read_lease(self, now):
        """Consume the service reply before writing, including on a voluntary stop."""
        if self.token and now >= self.expires:
            return False
        if self.pending is None:
            return True
        if not self.pending.done():
            if not self.withdrawn and now >= self.sent + 1.0:
                self.acquire.remove_pending_request(self.pending)
                self.pending = None
            return True
        response = self.pending.result()
        self.pending = None
        if self.token:
            if not response.granted or response.token != self.token:
                return False
        elif not response.granted:
            return True
        elif self.withdrawn or now >= self.sent + 1.0:
            self.release_token(response.token)
            return True
        self.token = response.token
        self.expires = self.sent + 1.0
        return True

    def stop(self, reason, *, lost=False):
        if not self.token:
            self.withdrawn = True
        if not lost:
            lost = not self.read_lease(time.monotonic())
        if self.token and self.pending is not None:
            self.acquire.remove_pending_request(self.pending)
            self.pending = None
        if self.token and not lost:
            if self.previous is not None:
                for side in SIDES:
                    self.hold(side)
            if time.monotonic() < self.expires:
                self.release_token(self.token)
        if self.previous is not None:
            self.active_pub.publish(Bool(data=False))
            self.get_logger().info(f"VR tracking stopped: {reason}")
        self.token = ""
        self.previous = None
        self.held.clear()
        self.targets.clear()
        self.next_acquire = 0.0

    def toggle(self, _event):
        self.set_enabled(Bool(data=not self.enabled))

    def set_enabled(self, msg):
        if msg.data != self.enabled:
            self.enabled = msg.data
            if not self.enabled:
                self.stop("disabled")
            self.enable_pub.publish(msg)

    def tracking_sides(self, now):
        if not self.read_lease(now):
            self.stop("lease expired or renewal refused", lost=True)
            return set()
        fresh = {s for s, (t, _, _) in self.targets.items() if now - t <= self.timeout}
        if not self.enabled or self.releasing is not None:
            return set()
        if now >= self.chain_until or len(self.impedance) != len(SIDES):
            reason = "controller chain unavailable"
        elif (
            self.measured_at < self.impedance_since
            or now - self.measured_at > self.feedback_timeout
        ):
            reason = "joint feedback expired"
        elif not fresh or (self.previous is None and len(fresh) != len(SIDES)):
            reason = "targets expired"
        else:
            reason = None
        if reason:
            if self.token or (self.pending is not None and not self.withdrawn):
                self.stop(reason)
            return set()
        if self.previous is None:
            return fresh
        for i, side in enumerate(SIDES):
            if side not in fresh and side not in self.held:
                self.held[side] = (
                    self.kin.fk(side, self.measured[i]),
                    self.measured[i, 7],
                )
                self.hold(side)
        return fresh

    def tick(self):
        now = time.monotonic()
        if self.releasing is not None:
            if self.releasing.done():
                if not self.releasing.result().released:
                    self.get_logger().warning("VR lease release refused")
            elif now < self.release_deadline:
                return
            else:
                self.release.remove_pending_request(self.releasing)
            self.releasing = None
        self.poll_chain(now)
        fresh = self.tracking_sides(now)
        if not fresh:
            return
        if self.previous is None:
            reference = self.takeover_reference()
            if reference is None:
                if self.token or self.pending is not None:
                    self.stop("missing JTC reference")
                return
            if self.withdrawn and self.pending is not None and now >= self.sent + 1.0:
                # A restarted server cannot answer its predecessor's request. Allow a
                # new session while still returning a genuinely delayed grant.
                self.pending.add_done_callback(self.return_withdrawn_grant)
                self.pending = None
        if self.pending is None and now >= self.next_acquire:
            self.next_acquire = now + 0.3
            if self.acquire.service_is_ready():
                self.sent = now
                self.withdrawn = False
                self.pending = self.acquire.call_async(
                    AcquireControl.Request(owner="vr", token=self.token, lease_s=1.0)
                )
                self.pending.add_done_callback(self.lease_reply)
        if not self.read_lease(time.monotonic()):
            self.stop("renewal refused", lost=True)
            return
        if not self.token:
            return
        if self.previous is None:
            self.previous = reference
            self.kin.sync(self.measured.ravel())
            self.last_output = {}
            self.last_solution = now
            self.active_pub.publish(Bool(data=True))
        recovered = self.held.keys() & fresh
        if recovered:
            seed = self.previous.copy()
            for side in recovered:
                i = SIDES.index(side)
                seed[i] = self.measured[i]
                del self.held[side]
                self.last_output.pop(side, None)
            self.kin.sync(seed.ravel())
        for side in SIDES:
            if side in self.held:
                pose, finger = self.held[side]
            else:
                _, pose, finger = self.targets[side]
            self.kin.set_target(side, pose)
            self.kin.set_gripper(side, finger)
        result = self.kin.solve()
        now = time.monotonic()
        fresh = self.tracking_sides(now)
        if not fresh:
            return
        if now - self.last_solution >= self.solve_timeout:
            self.stop("IK output timed out")
            return
        if result is None:
            return
        self.last_solution = now
        for i, (side, q) in enumerate(zip(SIDES, result.reshape(2, 8))):
            if side not in fresh:
                continue
            elapsed = (
                now - self.last_output[side]
                if side in self.last_output
                else self.period
            )
            self.previous[i, :7] = limit_reference(
                self.previous[i, :7], q[:7], elapsed, self.limits, self.period
            )
            self.previous[i, 7] = q[7]
            self.publish_reference(
                side, self.previous[i, :7], self.grippers[side].to_ros(q[7])
            )
            self.last_output[side] = now

    def shutdown(self, executor):
        self.timer.cancel()
        self.enabled = False
        self.stop("shutdown")
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and (
            self.pending is not None
            or (self.releasing is not None and not self.releasing.done())
        ):
            executor.spin_once(timeout_sec=0.02)
            self.read_lease(time.monotonic())


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def request_stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, request_stop)
    node = IkNode()
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while not stopping:
            executor.spin_once(timeout_sec=0.05)
    finally:
        node.shutdown(executor)
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
