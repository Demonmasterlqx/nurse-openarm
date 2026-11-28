"""Arbitrate cancellable care motion goals on /openarm/execute_care_motion."""

from threading import RLock

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from openarm_control_msgs.action import ExecuteCareMotion
from openarm_control_msgs.msg import ControlOwner, MotionManagerState
from openarm_mit_bringup.motion_clients import ControlLease

from .design import AMPLITUDE, CYCLES, HEIGHT, REACH
from .executor import CareMotionExecutor
from .motions import NAMES
from .trajectory import SIDES

Result = ExecuteCareMotion.Result


class MotionServer(Node):
    def __init__(self):
        super().__init__("care_motion_server")
        self.motion = CareMotionExecutor(self)
        for key, value in [
            ("wave.amplitude", AMPLITUDE),
            ("wave.cycles", CYCLES),
            ("handover.height", HEIGHT),
            ("handover.reach", REACH),
        ]:
            self.declare_parameter(key, value)
        self.lock = RLock()
        self.active = None
        self.lease = ControlLease(self, "care_motion")
        self.state = MotionManagerState(state="idle")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(
            MotionManagerState, "/openarm/motion_manager/state", qos
        )
        self.create_subscription(ControlOwner, "/openarm/control/owner", self.owner_changed, qos)
        self.create_timer(0.2, self.publish)
        self.action = ActionServer(
            self,
            ExecuteCareMotion,
            "/openarm/execute_care_motion",
            self.execute,
            callback_group=ReentrantCallbackGroup(),
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )

    def publish(self):
        with self.lock:
            self.state.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(self.state)

    def owner_changed(self, msg):
        with self.lock:
            if self.state.control_owner != msg.owner:
                self.state.control_owner = msg.owner
                self.publish()

    def progress(self, update):
        with self.lock:
            self.active.publish_feedback(
                ExecuteCareMotion.Feedback(
                    phase=update.phase,
                    progress=update.progress,
                    elapsed_time=update.elapsed,
                )
            )
            self.state.state = "stopping" if update.phase == "stopping" else "executing"
            self.state.progress = update.progress
            self.publish()

    def run(self, handle):
        req = handle.request
        name = req.motion_name
        sides = SIDES if name in ("salute", "handover") else ("",)
        if name not in NAMES or req.side not in sides or not 0 < req.speed_scale <= 1:
            return Result.INVALID_GOAL, "invalid motion, side or speed scale"
        reply = self.lease.acquire_after_parking()
        if not reply.granted:
            if reply.current_owner:
                return Result.NOT_OWNER, f"control held by {reply.current_owner}"
            return Result.BUSY, "gateway reserved or parking"
        try:
            if handle.is_cancel_requested:
                return Result.CANCELED, "canceled before playback"
            options = {k: p.value for k, p in self.get_parameters_by_prefix(name).items()}
            return self.motion.run(
                name,
                req.side,
                req.speed_scale,
                options,
                self.progress,
                lambda: handle.is_cancel_requested,
                self.lease.owns_control,
            )
        finally:
            try:
                if not self.motion.controllers.finish(self.lease):
                    self.get_logger().warning("Control handoff deferred to gateway parking")
            except (TimeoutError, RuntimeError) as exc:
                self.get_logger().warning(f"Lease release unconfirmed: {exc}")

    def execute(self, handle):
        with self.lock:
            if self.active is not None:
                handle.abort()
                return Result(error_code=Result.BUSY, message="another motion is executing")
            self.active = handle
            self.state.motion_name = handle.request.motion_name
            self.state.request_id = handle.request.request_id
            self.state.state = "executing"
            self.publish()
        try:
            code, message = self.run(handle)
        except TimeoutError as exc:
            code, message = Result.TIMEOUT, str(exc)
        finally:
            with self.lock:
                self.active = None
                self.state = MotionManagerState(
                    state="idle", control_owner=self.state.control_owner
                )
                self.publish()
        if code == Result.SUCCESS:
            handle.succeed()
        elif code == Result.CANCELED:
            handle.canceled()
        else:
            handle.abort()
        return Result(success=code == Result.SUCCESS, error_code=code, message=message)


def main() -> None:
    rclpy.init()
    node = MotionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
