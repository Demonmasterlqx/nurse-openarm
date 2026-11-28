"""Jazzy action client shared by care motions and planned skills."""

import asyncio
from collections.abc import Callable, Mapping

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from rclpy.action import ActionClient
from rclpy.exceptions import InvalidHandle
from rclpy.impl.implementation_singleton import rclpy_implementation

from openarm_control_msgs.action import ExecuteCareMotion, ExecuteSkill

from ..ports import (
    MOTION_ERRORS,
    SKILL_ERRORS,
    MotionFeedback,
    MotionGoal,
    MotionRefused,
    MotionRequestNotSent,
    MotionResult,
    MotionUnconfirmed,
)
from .ros import RosBridge

CARE_ACTION = (ExecuteCareMotion, "/openarm/execute_care_motion", "motion_name", MOTION_ERRORS)
SKILL_ACTION = (ExecuteSkill, "/openarm/execute_skill", "skill_name", SKILL_ERRORS)
REQUEST_TIMEOUT = 5.0
# The N250 may need this long for planning and collision checks under full load.
FIRST_FEEDBACK_TIMEOUT = 20.0
# During execution the action server publishes feedback at 10 Hz.
FEEDBACK_GAP_TIMEOUT = 5.0
SERVER_POLL = 0.25


class MotionClient:
    def __init__(
        self, ros: RosBridge, action_type, name: str, goal_field: str, errors: Mapping[int, str]
    ) -> None:
        self.ros, self.goal_type = ros, action_type.Goal
        self.goal_field, self.errors = goal_field, errors
        self.action = ActionClient(ros.node, action_type, name)
        if not self.action.wait_for_server(timeout_sec=REQUEST_TIMEOUT):
            raise RuntimeError(f"action server unavailable: {name}")

    def request(self, send, *args, **kwargs):
        try:
            return self.ros.future(send(*args, **kwargs))
        except (rclpy_implementation.RCLError, InvalidHandle, OSError) as exc:
            raise MotionRequestNotSent(f"ROS 请求发送失败：{exc}") from exc
        except RuntimeError as exc:
            raise MotionUnconfirmed(f"ROS 请求未确认：{exc}") from exc

    async def wait(self, future, deadline):
        loop = asyncio.get_running_loop()
        try:
            while not future.done():
                remaining = deadline() - loop.time()
                if remaining <= 0 or not self.action.server_is_ready():
                    future.cancel()
                    raise MotionUnconfirmed("动作服务失联或应答超时，执行及停稳状态未确认")
                await asyncio.wait([future], timeout=min(SERVER_POLL, remaining))
            if future.cancelled():
                raise MotionUnconfirmed("ROS 应答已撤销，执行结果未确认")
            return future.result()
        except (RuntimeError, OSError) as exc:
            raise MotionUnconfirmed(f"ROS 应答未确认：{exc}") from exc

    async def reply(self, future):
        deadline = asyncio.get_running_loop().time() + REQUEST_TIMEOUT
        return await self.wait(future, lambda: deadline)

    async def submit(self, goal: MotionGoal, on_feedback: Callable[[MotionFeedback], None]):
        loop = asyncio.get_running_loop()
        first = loop.create_future()
        feedback_deadline = None

        def feedback(msg):
            nonlocal feedback_deadline
            feedback_deadline = loop.time() + FEEDBACK_GAP_TIMEOUT
            if not first.done():
                first.set_result(None)
            on_feedback(MotionFeedback(msg.phase, msg.progress, msg.elapsed_time))

        request = self.goal_type(
            **{self.goal_field: goal.motion},
            side=goal.side,
            speed_scale=goal.speed_scale,
            request_id=goal.request_id,
        )
        handle = await self.reply(
            self.request(
                self.action.send_goal_async,
                request,
                feedback_callback=lambda msg: self.ros.to_loop(feedback, msg.feedback),
            )
        )
        if not handle.accepted:
            raise MotionRefused("动作服务拒绝目标")
        # Feedback can reach the loop before the goal acknowledgement.
        if feedback_deadline is None:
            feedback_deadline = loop.time() + FIRST_FEEDBACK_TIMEOUT
        return RosMotionHandle(self, handle, first, lambda: feedback_deadline)


class RosMotionHandle:
    def __init__(self, client, handle, first, deadline):
        self.client, self.handle, self.first = client, handle, first
        self.deadline = deadline
        self.outcome = client.request(handle.get_result_async)
        self.outcome.add_done_callback(self.finished)

    @staticmethod
    def decode(response, errors):
        if response.status == GoalStatus.STATUS_UNKNOWN:
            raise MotionUnconfirmed("动作服务查无目标，执行及停稳状态未确认")
        r = response.result
        return MotionResult(r.success, errors[r.error_code], r.message)

    def finished(self, outcome):
        if not self.first.done():
            self.first.set_result(None)

    async def started(self):
        try:
            await self.client.wait(self.first, self.deadline)
        except MotionUnconfirmed:
            self.outcome.cancel()
            raise
        if self.outcome.done():
            return await self.result()
        return None

    async def result(self):
        response = await self.client.wait(self.outcome, self.deadline)
        return self.decode(response, self.client.errors)

    async def cancel(self):
        response = await self.client.reply(self.client.request(self.handle.cancel_goal_async))
        code = response.return_code
        if code == CancelGoal.Response.ERROR_GOAL_TERMINATED:
            return  # The result, not the cancel acknowledgement, determines the outcome.
        if code == CancelGoal.Response.ERROR_REJECTED or (
            code == CancelGoal.Response.ERROR_NONE and not response.goals_canceling
        ):
            raise MotionRefused("动作服务拒绝取消")
        if code != CancelGoal.Response.ERROR_NONE or not any(
            goal.goal_id == self.handle.goal_id for goal in response.goals_canceling
        ):
            raise MotionUnconfirmed("动作服务未确认此目标的取消请求")
