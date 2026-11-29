"""Merge local care playback with robot feedback and optional skill state."""

import asyncio
from collections.abc import Callable
import time

from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from openarm_control_msgs.msg import MotionManagerState

from ..ports import RobotState
from .ros import RosBridge

SKILL_STATE = "/openarm/skill_server/state"
STATE_TIMEOUT = 2.0


class StateClient:
    def __init__(self, ros: RosBridge, enable_skills: bool = False) -> None:
        self.loop = asyncio.get_running_loop()
        self.offline = RobotState("offline", "", "", 0.0)
        self.state = self.offline
        self.callbacks = []
        self.states: dict[str, RobotState] = {}
        self.expiry: dict[str, asyncio.TimerHandle] = {}
        next_report = 0.0

        def joints(msg):
            nonlocal next_report
            now = time.monotonic()
            if now >= next_report:
                ros.to_loop(
                    self.update, "/joint_states", RobotState("idle", "", "", 0.0)
                )
                next_report = now + 0.5

        ros.node.create_subscription(
            JointState, "/joint_states", joints, qos_profile_sensor_data
        )
        if enable_skills:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

            def skill(msg):
                ros.to_loop(
                    self.update,
                    SKILL_STATE,
                    RobotState(
                        msg.state, msg.motion_name, msg.request_id, msg.progress
                    ),
                )

            ros.node.create_subscription(MotionManagerState, SKILL_STATE, skill, qos)

    def playback(self, goal, update):
        state = "stopping" if update.phase == "stopping" else "executing"
        self.states[goal.request_id] = RobotState(
            state, goal.motion, goal.request_id, update.progress
        )
        self.publish()

    def finished(self, goal):
        self.states.pop(goal.request_id, None)
        self.publish()

    def update(self, source, state):
        if source in self.expiry:
            self.expiry[source].cancel()
        self.states[source] = state
        self.expiry[source] = self.loop.call_later(STATE_TIMEOUT, self.expire, source)
        self.publish()

    def expire(self, source):
        del self.expiry[source], self.states[source]
        self.publish()

    def publish(self):
        latest = next(reversed(self.states.values()), self.offline)
        active = next(
            (
                s
                for s in reversed(self.states.values())
                if s.state in {"executing", "stopping"}
            ),
            latest,
        )
        old = self.state
        self.state = active
        if (old.state, old.motion, old.request_id) != (
            active.state,
            active.motion,
            active.request_id,
        ):
            for callback in self.callbacks:
                callback(active)

    def latest(self) -> RobotState:
        return self.state

    def on_change(self, callback: Callable[[RobotState], None]) -> None:
        self.callbacks.append(callback)
