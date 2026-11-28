"""ExecuteCareMotion action client.  Coupling: ROS 2 + openarm_control_msgs."""

import asyncio
from collections.abc import Callable

from rclpy.action import ActionClient

from openarm_control_msgs.action import ExecuteCareMotion

from ..ports import MOTION_ERRORS, MotionFeedback, MotionGoal, MotionResult
from .ros import RosBridge

ACTION = "/openarm/execute_care_motion"


class MotionClient:
    """Implements ports.MotionPort.

    wait_for_server(5 s) in __init__; raise RuntimeError when absent.
    submit(): send the goal; a goal refused at the ROS level (only possible
    while the server is shutting down) raises RuntimeError. Returns a
    RosMotionHandle.
    """

    def __init__(self, ros: RosBridge) -> None:
        self.ros = ros
        self.action = ActionClient(ros.node, ExecuteCareMotion, ACTION)
        if not self.action.wait_for_server(timeout_sec=5):
            raise RuntimeError(f"action server unavailable: {ACTION}")

    async def submit(
        self, goal: MotionGoal, on_feedback: Callable[[MotionFeedback], None]
    ) -> "RosMotionHandle":
        started = asyncio.get_running_loop().create_future()

        def feedback(msg):
            if not started.done():
                started.set_result(None)
            on_feedback(MotionFeedback(msg.phase, msg.progress, msg.elapsed_time))

        request = ExecuteCareMotion.Goal(
            motion_name=goal.motion,
            side=goal.side,
            speed_scale=goal.speed_scale,
            request_id=goal.request_id,
        )
        handle = await self.ros.future(
            self.action.send_goal_async(
                request,
                feedback_callback=lambda msg: self.ros.to_loop(feedback, msg.feedback),
            )
        )
        if not handle.accepted:
            raise RuntimeError("motion goal refused by action server")
        return RosMotionHandle(self.ros, handle, started)


class RosMotionHandle:
    """Implements ports.MotionHandle.

    started(): resolves on the first feedback (-> None) or on the result if it
    comes first (-> MotionResult). result(): maps Result.error_code through
    ports.MOTION_ERRORS. cancel(): cancel_goal_async and wait for the response;
    result() resolves later with error "canceled".
    """

    def __init__(self, ros, handle, started):
        self.ros, self.handle, self.first = ros, handle, started
        self.outcome = ros.future(handle.get_result_async())
        self.outcome.add_done_callback(self.finished)

    @staticmethod
    def decode(response):
        r = response.result
        return MotionResult(r.success, MOTION_ERRORS[r.error_code], r.message)

    def finished(self, outcome):
        if not self.first.done():
            if (error := outcome.exception()) is not None:
                self.first.set_exception(error)
            else:
                self.first.set_result(self.decode(outcome.result()))

    async def started(self) -> MotionResult | None:
        return await asyncio.shield(self.first)

    async def result(self) -> MotionResult:
        return self.decode(await asyncio.shield(self.outcome))

    async def cancel(self) -> None:
        await self.ros.future(self.handle.cancel_goal_async())
