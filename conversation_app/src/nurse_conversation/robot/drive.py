"""Operator motor requests, following openarm_enable's writer-matched feedback protocol."""

import asyncio
from dataclasses import replace
import time
from functools import partial
from uuid import uuid4

import rclpy
from openarm_control_msgs.msg import DriveState
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from ..events import DriveStatus

ROOT = "/openarm"
SIDES = ("left", "right")
STATES = {
    DriveState.ENABLED: "enabled", DriveState.DISABLED: "disabled",
    DriveState.ENABLING: "enabling", DriveState.REJECTED: "rejected",
    DriveState.UNCONFIRMED: "unconfirmed",
}


class DriveControl:
    def __init__(self, ros, bus):
        self.bus = bus
        self.loop = asyncio.get_running_loop()
        self.latest = DriveStatus(uuid4().hex)
        self.expiry = {}
        self.worker = None
        self.writer = None
        self.feedback = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for side in SIDES:
            ros.node.create_subscription(
                DriveState, f"{ROOT}/{side}/drive_state",
                partial(self._forward, ros, side), qos,
            )

    def _forward(self, ros, side, msg):
        ros.to_loop(self._receive, side, msg)

    def _update(self, **changes):
        updated = replace(self.latest, **changes)
        if updated != self.latest:
            self.latest = replace(updated, t=time.time(), feedback_only="status" not in changes)
            self.bus.publish(self.latest)

    def _receive(self, side, msg):
        if timer := self.expiry.pop(side, None):
            timer.cancel()
        state = "unknown"
        if msg is not None:
            state = STATES.get(msg.state, "unknown")
            self.expiry[side] = self.loop.call_later(2, self._receive, side, None)
        if self.latest.status == "pending" and msg is not None:
            if bytes(msg.request_writer) == self.writer and msg.requested_enable == self.latest.enable:
                self.feedback[side] = state
            else:
                self.feedback.pop(side, None)
        self._update(**{side: state}, matched=tuple(sorted(self.feedback)))

    def request(self, enable, previous):
        pending = self.latest.status == "pending"
        if enable and (pending or previous != self.latest.request_id):
            return False
        if pending:
            if not self.latest.enable:
                return True
            self.worker.cancel()
            self._update(status="superseded")
        self.writer = None
        self.feedback.clear()
        self._update(request_id=uuid4().hex, enable=enable, status="pending", matched=())
        self.worker = asyncio.create_task(self._send(enable))
        return True

    async def _send(self, enable):
        # A new DDS writer distinguishes this click from retained feedback, even
        # when two consecutive commands request the same state.
        node = None
        try:
            node = rclpy.create_node("openarm_enable_" + self.latest.request_id)
            topic = f"{ROOT}/enable"
            publisher = node.create_publisher(Bool, topic, 10)
            target = "enabled" if enable else "disabled"
            sent = 0
            start = self.loop.time()
            deadline = start + 6
            while self.loop.time() < deadline:
                if self.writer is None:
                    for endpoint in node.get_publishers_info_by_topic(topic):
                        if endpoint.node_name == node.get_name() and endpoint.node_namespace == node.get_namespace():
                            self.writer = bytes(endpoint.endpoint_gid)
                            break
                count = min(2, publisher.get_subscription_count())
                if count > sent and (not enable or count == 2 or self.loop.time() >= start + 1):
                    publisher.publish(Bool(data=enable))
                    sent = count
                    deadline = max(deadline, self.loop.time() + 3)
                if self.latest.matched == SIDES and all(
                    state in {target, "rejected"} for state in (self.latest.left, self.latest.right)
                ):
                    self._update(status="confirmed" if self.latest.left == self.latest.right == target else "rejected")
                    return
                await asyncio.sleep(0.03)
            rejected = "rejected" in self.feedback.values()
            self._update(status="rejected" if rejected else "unconfirmed")
        except RuntimeError:
            self._update(status="failed")
        finally:
            if node is not None:
                node.destroy_node()

    async def close(self):
        for timer in self.expiry.values():
            timer.cancel()
        if self.worker:
            self.worker.cancel()
            await asyncio.gather(self.worker, return_exceptions=True)
