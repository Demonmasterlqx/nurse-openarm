"""Motion Manager: /openarm/execute_care_motion.

Node `care_motion_server`, MultiThreadedExecutor with a ReentrantCallbackGroup
so cancel requests and feedback run while execute_callback blocks.

Goal handling
  goal_callback     ACCEPT every goal (reasons are reported through the result).
  cancel_callback   ACCEPT; forwards to CareMotionExecutor.cancel().
  execute_callback, in this order, aborting with the given code:
    1. another goal executing                         -> BUSY
    2. motion_name not in NAMES, side invalid for the
       motion (left/right for salute/handover, "" for
       wave/hug), speed_scale outside (0, 1]           -> INVALID_GOAL
    3. /openarm/control/acquire(owner="care_motion",
       lease_s=1.0) not granted                        -> NOT_OWNER
    4. executor.run(...)                               -> its code
  The lease is renewed every 0.3 s by a timer while executing and released in
  every exit path after step 3. Feedback is published from on_progress.
  Result: success = (code == SUCCESS); CANCELED results use goal_handle.canceled(),
  other failures goal_handle.abort().

Motion options come from ROS parameters with the defaults of design.py
(`handover.reach`, `handover.height`, `wave.amplitude`, `wave.cycles`);
the goal carries none of them.

State
  Publishes MotionManagerState on /openarm/motion_manager/state (depth 1,
  transient local) at 5 Hz and on every change; control_owner mirrors
  /openarm/control/owner.
"""

import time
from threading import Lock, RLock

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from openarm_control_msgs.action import ExecuteCareMotion
from openarm_control_msgs.msg import ControlOwner, MotionManagerState
from openarm_control_msgs.srv import AcquireControl, ReleaseControl

from .design import AMPLITUDE, CYCLES, HEIGHT, REACH
from .executor import CareMotionExecutor
from .motion_io import wait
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
        self.slot = Lock()
        self.lock = RLock()
        self.active = None
        self.renewing = None
        self.lease_lost = False
        self.state = MotionManagerState(state="idle")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(
            MotionManagerState, "/openarm/motion_manager/state", qos
        )
        self.create_subscription(ControlOwner, "/openarm/control/owner", self.owner_changed, qos)
        self.acquire = self.create_client(AcquireControl, "/openarm/control/acquire")
        self.release = self.create_client(ReleaseControl, "/openarm/control/release")
        self.create_timer(0.2, self.publish)
        self.renew_timer = self.create_timer(0.3, self.renew, autostart=False)
        self.action = ActionServer(
            self,
            ExecuteCareMotion,
            "/openarm/execute_care_motion",
            self.execute,
            callback_group=ReentrantCallbackGroup(),
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=self.cancel,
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

    def request_lease(self):
        return self.acquire.call_async(AcquireControl.Request(owner="care_motion", lease_s=1.0))

    def renew(self):
        with self.lock:
            if self.active is None or self.lease_lost:
                return
            if time.monotonic() >= self.deadline:
                self.lease_lost = True
                self.motion.cancel()
            elif self.renewing is None:
                sent = time.monotonic()
                self.renewing = self.request_lease()
                self.renewing.add_done_callback(lambda f: self.renewed(f, sent))

    def renewed(self, future, sent):
        with self.lock:
            if future is not self.renewing:
                return
            self.renewing = None
            if future.result().granted:
                self.deadline = sent + 1.0
            else:
                self.lease_lost = True
                self.motion.cancel()

    def cancel(self, handle):
        with self.lock:
            if self.active == handle:
                self.motion.cancel()
        return CancelResponse.ACCEPT

    def progress(self, update):
        with self.lock:
            if self.active.is_cancel_requested or self.lease_lost:
                self.motion.cancel()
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
        sent = time.monotonic()
        reply = wait(self.request_lease(), 1.0)
        if not reply.granted:
            return Result.NOT_OWNER, f"control held by {reply.current_owner}"
        try:
            with self.lock:
                self.active = handle
                self.deadline = sent + 1.0
                self.lease_lost = False
                self.renew_timer.reset()
                self.state.motion_name, self.state.request_id = name, req.request_id
                self.state.state = "executing"
                self.publish()
                if handle.is_cancel_requested:
                    return Result.CANCELED, "canceled before playback"
            options = {k: p.value for k, p in self.get_parameters_by_prefix(name).items()}
            result = self.motion.run(name, req.side, req.speed_scale, options, self.progress)
            with self.lock:
                if self.lease_lost:
                    return Result.NOT_OWNER, "control lease lost"
                return result
        finally:
            with self.lock:
                self.active = None
                self.renew_timer.cancel()
                pending, self.renewing = self.renewing, None
                self.state = MotionManagerState(
                    state="idle", control_owner=self.state.control_owner
                )
                self.publish()
            try:
                # Acquire and release are distinct services; finish the last renewal first.
                if pending is not None:
                    wait(pending, 1.0)
            finally:
                wait(self.release.call_async(ReleaseControl.Request(owner="care_motion")))

    def execute(self, handle):
        if self.slot.acquire(blocking=False):
            try:
                code, message = self.run(handle)
            except TimeoutError as exc:
                code, message = Result.TIMEOUT, str(exc)
            finally:
                self.slot.release()
        else:
            code, message = Result.BUSY, "another motion is executing"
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
