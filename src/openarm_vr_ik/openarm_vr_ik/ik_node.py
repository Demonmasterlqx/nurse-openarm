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
from openarm_control_msgs.srv import AcquireControl, ReleaseControl
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool, Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openarm_vr_ik.feedback import ArmNode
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
        self.enable_pub = self.create_publisher(Bool, "/vr/enable", LATCHED)
        self.enable_pub.publish(Bool(data=self.enabled))
        self.create_subscription(Bool, "/vr/enable_request", self.set_enabled, 1)
        self.active_pub = self.create_publisher(Bool, "/vr/active", LATCHED)
        self.active_pub.publish(Bool(data=False))
        self.acquire = self.create_client(AcquireControl, "/openarm/control/acquire")
        self.release = self.create_client(ReleaseControl, "/openarm/control/release")
        self.token = ""
        self.pending = self.releasing = None
        self.next_acquire = self.expires = 0.0
        self.create_timer(self.period, self.tick)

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
        self.targets[side] = (time.monotonic(), pose, msg.gripper)

    def publish_reference(self, side, q, finger):
        # Position-only points give JTC a linear segment from its current desired state.
        point = JointTrajectoryPoint(positions=q.tolist(), time_from_start=self.horizon)
        trajectory = JointTrajectory(joint_names=JOINTS[side][:7], points=[point])
        if time.monotonic() < self.expires:
            self.arm[side].publish(trajectory)
        opening = Float64(data=self.grippers[side].to_ros(finger))
        if time.monotonic() < self.expires:
            self.finger[side].publish(opening)

    def stop(self, reason, *, lost=False):
        now = time.monotonic()
        if self.pending is not None:
            if self.pending.done() and not self.pending.result().granted:
                lost = True
            self.acquire.remove_pending_request(self.pending)
            self.pending = None
        if self.previous is not None:
            if not lost and now < self.expires:
                for i, side in enumerate(SIDES):
                    self.publish_reference(
                        side, self.previous[i, :7], self.measured[i, 7]
                    )
                self.releasing = self.release.call_async(
                    ReleaseControl.Request(owner="vr", token=self.token)
                )
                self.release_deadline = now + 1.0
            self.active_pub.publish(Bool(data=False))
            self.get_logger().info(f"VR tracking stopped: {reason}")
        self.token = ""
        self.previous = None
        self.held.clear()
        self.targets.clear()
        self.next_acquire = 0.0

    def set_enabled(self, msg):
        if msg.data != self.enabled:
            self.enabled = msg.data
            if not self.enabled:
                self.stop("disabled")
            self.enable_pub.publish(msg)

    def lease(self, now):
        if self.releasing is not None:
            if not self.releasing.done():
                if now < self.release_deadline:
                    return False
                self.release.remove_pending_request(self.releasing)
            self.releasing = None
        if self.token and now >= self.expires:
            self.stop("lease expired", lost=True)
            return False
        if self.pending is None and now >= self.next_acquire:
            self.next_acquire = now + 0.3
            if self.acquire.service_is_ready():
                self.sent = now
                self.pending = self.acquire.call_async(
                    AcquireControl.Request(owner="vr", token=self.token, lease_s=1.0)
                )
        if self.pending is not None:
            if self.pending.done():
                response = self.pending.result()
                self.pending = None
                if not response.granted or now >= self.sent + 1.0:
                    if self.token:
                        self.stop("renewal denied or late", lost=True)
                    return False
                self.token = response.token
                self.expires = self.sent + 1.0
            elif now >= self.sent + 1.0:
                self.acquire.remove_pending_request(self.pending)
                self.pending = None
        return bool(self.token)

    def tick(self):
        now = time.monotonic()
        fresh = {s for s, (t, _, _) in self.targets.items() if now - t <= self.timeout}
        ready = (
            self.enabled
            and len(self.impedance) == len(SIDES)
            and self.measured_at >= self.impedance_since
            and now - self.measured_at <= self.feedback_timeout
            and (len(fresh) == 2 if self.previous is None else bool(fresh))
        )
        if not ready:
            if self.token or self.pending is not None:
                self.stop(
                    "feedback expired"
                    if now - self.measured_at > self.feedback_timeout
                    else "targets expired"
                )
            return
        if not self.lease(now):
            return
        if self.previous is None:
            self.previous = self.measured.copy()
            self.kin.sync(self.previous.ravel())
            self.last_output = {}
            self.last_solution = now
            self.active_pub.publish(Bool(data=True))

        missing = set(SIDES) - fresh
        transitions = missing.symmetric_difference(self.held)
        for side in transitions:
            i = SIDES.index(side)
            self.previous[i] = self.measured[i]
            if side in fresh:
                del self.held[side]
                self.last_output.pop(side, None)
            else:
                self.held[side] = self.kin.fk(side, self.previous[i])
                self.publish_reference(side, self.previous[i, :7], self.previous[i, 7])
        if transitions:
            self.kin.sync(self.previous.ravel())
        for i, side in enumerate(SIDES):
            if side in self.held:
                pose, finger = self.held[side], self.previous[i, 7]
            else:
                _, pose, finger = self.targets[side]
            self.kin.set_target(side, pose)
            self.kin.set_gripper(side, finger)
        result = self.kin.solve()
        now = time.monotonic()
        if now >= self.expires:
            self.stop("lease expired", lost=True)
            return
        if now - self.measured_at > self.feedback_timeout:
            self.stop("feedback expired during solve")
            return
        if all(now - self.targets[s][0] > self.timeout for s in fresh):
            self.stop("targets expired during solve")
            return
        if result is None:
            if now - self.last_solution >= self.solve_timeout:
                self.stop("IK solution timed out")
            return
        self.last_solution = now
        for i, (side, q) in enumerate(zip(SIDES, result.reshape(2, 8))):
            if side not in fresh or now - self.targets[side][0] > self.timeout:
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
            self.publish_reference(side, self.previous[i, :7], q[7])
            self.last_output[side] = now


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
