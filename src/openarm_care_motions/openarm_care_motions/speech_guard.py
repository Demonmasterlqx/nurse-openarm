"""Read-only interlocks for optional speech motion, before and during playback."""

from functools import partial
from time import monotonic

from action_msgs.msg import GoalStatus, GoalStatusArray
from controller_manager_msgs.msg import ControllerManagerActivity
from openarm_control_msgs.msg import DriveState, MotionManagerState
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String


SIDES = ("left", "right")
DRIVE_TIMEOUT = 0.25
BUSY = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}


class SpeechGuard:
    def __init__(self, node, interrupt):
        self.node = node
        self.interrupt = interrupt
        self.drives = {}
        self.blocked = {"controllers", *SIDES}
        self.optional = ("/vr/enable", "/vr/active", "/openarm/skill_server/state")
        self.seen = set()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(
            ControllerManagerActivity, "/controller_manager/activity", self.controllers, latched
        )
        for side in SIDES:
            node.create_subscription(
                DriveState, f"/openarm/{side}/drive_state", partial(self.drive, side), 1
            )
            node.create_subscription(
                String, f"/{side}_mit_controller/control_mode", partial(self.mode, side), latched
            )
            node.create_subscription(
                GoalStatusArray,
                f"/{side}_joint_trajectory_controller/follow_joint_trajectory/_action/status",
                partial(self.action, side),
                latched,
            )
        for topic in self.optional[:2]:
            node.create_subscription(Bool, topic, partial(self.vr, topic), latched)
        node.create_subscription(MotionManagerState, self.optional[2], self.skill, latched)

    def update(self, key, blocked):
        if blocked:
            self.blocked.add(key)
            self.interrupt()
        else:
            self.blocked.discard(key)

    def drive(self, side, msg):
        if msg.state == DriveState.ENABLED and msg.requested_enable and not msg.unconfirmed_joints:
            self.drives[side] = monotonic()
        elif self.drives.pop(side, None) is not None:
            self.interrupt()

    def controllers(self, msg):
        active = {item.name for item in msg.controllers if item.state.label == "active"}
        self.update("controllers", any(
            f"{side}_{kind}_controller" not in active
            for side in SIDES for kind in ("mit", "joint_trajectory")
        ))

    def mode(self, side, msg):
        self.update(side, msg.data != "impedance")

    def action(self, side, msg):
        self.update(f"action_{side}", any(item.status in BUSY for item in msg.status_list))

    def vr(self, topic, msg):
        self.seen.add(topic)
        self.update(topic, msg.data)

    def skill(self, msg):
        self.seen.add(self.optional[2])
        self.update("skills", msg.state != "idle")

    def ready(self):
        since = monotonic() - DRIVE_TIMEOUT
        return (
            not self.blocked
            and all(self.drives.get(side, float("-inf")) >= since for side in SIDES)
            and all(topic in self.seen or not self.node.count_publishers(topic) for topic in self.optional)
        )

    def taken_over(self):
        return not self.blocked.isdisjoint({"/vr/active", "action_left", "action_right"})
