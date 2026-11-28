"""Motion Manager state subscriber.  Coupling: ROS 2 + openarm_control_msgs."""

import asyncio
from collections.abc import Callable

from rclpy.qos import DurabilityPolicy, QoSProfile

from openarm_control_msgs.msg import MotionManagerState

from ..ports import RobotState
from .ros import RosBridge

TOPIC = "/openarm/motion_manager/state"  # openarm_control_msgs/msg/MotionManagerState


class StateClient:
    """Implements ports.RobotStatePort.

    Subscribes with depth 1, TRANSIENT_LOCAL. Until the first message, and when
    no message has arrived for 2 s (the server publishes at 5 Hz), latest()
    returns state="offline". Callbacks fire on the asyncio loop when any field
    other than progress changes.
    """

    def __init__(self, ros: RosBridge) -> None:
        self.loop = asyncio.get_running_loop()
        self.offline = RobotState("offline", "", "", "", 0.0)
        self.state = self.offline
        self.callbacks = []
        self.expiry = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        ros.node.create_subscription(
            MotionManagerState,
            TOPIC,
            lambda m: ros.to_loop(
                self.update,
                RobotState(m.state, m.motion_name, m.request_id, m.control_owner, m.progress),
            ),
            qos,
        )

    def update(self, state):
        if self.expiry is not None:
            self.expiry.cancel()
        if state != self.offline:
            self.expiry = self.loop.call_later(2, self.update, self.offline)
        old, self.state = self.state, state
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
