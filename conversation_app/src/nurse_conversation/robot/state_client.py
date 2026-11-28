"""Care motion and skill state subscriber.  Coupling: ROS 2 + openarm_control_msgs."""

import asyncio
from collections.abc import Callable
from dataclasses import replace

from rclpy.qos import DurabilityPolicy, QoSProfile

from openarm_control_msgs.msg import MotionManagerState

from ..ports import RobotState
from .ros import RosBridge

CARE_STATE = "/openarm/motion_manager/state"
SKILL_STATE = "/openarm/skill_server/state"
STATE_TIMEOUT = 2.0


class StateClient:
    """Prefer a running service and take control_owner from the latest message.

    Each subscription expires after two seconds. Change callbacks run on the
    asyncio loop and omit progress-only updates.
    """

    def __init__(self, ros: RosBridge, enable_skills: bool = False) -> None:
        self.loop = asyncio.get_running_loop()
        self.offline = RobotState("offline", "", "", "", 0.0)
        self.state = self.offline
        self.callbacks = []
        self.states: dict[str, RobotState] = {}  # In message arrival order.
        self.expiry: dict[str, asyncio.TimerHandle] = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def subscribe(topic):
            ros.node.create_subscription(
                MotionManagerState, topic, lambda msg: ros.to_loop(self.update, topic, msg), qos
            )

        subscribe(CARE_STATE)
        if enable_skills:
            subscribe(SKILL_STATE)

    def update(self, source, msg):
        if source in self.expiry:
            self.expiry[source].cancel()
            del self.states[source]
        self.states[source] = RobotState(
            msg.state, msg.motion_name, msg.request_id, msg.control_owner, msg.progress
        )
        self.expiry[source] = self.loop.call_later(STATE_TIMEOUT, self.expire, source)
        self.publish()

    def expire(self, source):
        del self.expiry[source], self.states[source]
        self.publish()

    def publish(self):
        latest = next(reversed(self.states.values()), self.offline)
        active = next(
            (s for s in reversed(self.states.values()) if s.state in {"executing", "stopping"}),
            latest,
        )
        old = self.state
        state = self.state = replace(active, control_owner=latest.control_owner)
        if (old.state, old.motion, old.request_id, old.control_owner) != (
            state.state,
            state.motion,
            state.request_id,
            state.control_owner,
        ):
            for callback in self.callbacks:
                callback(state)

    def latest(self) -> RobotState:
        return self.state

    def on_change(self, callback: Callable[[RobotState], None]) -> None:
        self.callbacks.append(callback)
