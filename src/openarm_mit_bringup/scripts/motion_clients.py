"""ROS clients for coordinated arm and gripper actions."""

import time
from threading import Condition, Event, RLock
from uuid import uuid4

from action_msgs.msg import GoalInfo, GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.qos import DurabilityPolicy, QoSProfile
from openarm_control_msgs.msg import ControlOwner
from openarm_control_msgs.srv import AcquireControl, ReleaseControl
from rclpy.action import ActionClient
from rclpy.duration import Duration
from unique_identifier_msgs.msg import UUID

SIDES = ("left", "right")


class LeaseLost(RuntimeError):
    """Playback no longer owns the controller command interfaces."""


def wait(future, timeout=5.0):
    if future.done():
        return future.result()
    ready = Event()
    future.add_done_callback(lambda _: ready.set())
    if not ready.wait(timeout):
        raise TimeoutError("ROS request timed out")
    return future.result()


def client(node, action, path):
    result = ActionClient(node, action, path)
    if not result.wait_for_server(timeout_sec=5.0):
        raise RuntimeError(f"action server unavailable: {path}")
    return result


def new_goal_id():
    return UUID(uuid=list(uuid4().bytes))


def cancel_by_id(client, goal_id):
    return client.call_async(CancelGoal.Request(goal_info=GoalInfo(goal_id=goal_id)))


def common_start(clock):
    return clock.now() + Duration(seconds=0.75)


TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)


class GoalTicket:
    """One submitted UUID, from send through the controller's terminal reply."""

    def __init__(self, action, cancel, goal):
        self.id = new_goal_id()
        self.cancel_service = cancel
        self.request = action.send_goal_async(goal, goal_uuid=self.id)
        self.result = None
        self.accept_by = time.monotonic() + 5.0

    def result_future(self):
        if self.result is None and self.request.done() and self.request.result().accepted:
            self.result = self.request.result().get_result_async()
        return self.result

    def terminal(self):
        result = self.result_future()
        return self.request.done() and (
            result is None or (result.done() and result.result().status in TERMINAL)
        )

    def poll(self):
        if not self.request.done():
            if time.monotonic() >= self.accept_by:
                raise TimeoutError("controller goal acceptance timed out")
            return None
        future = self.result_future()
        if future is None:
            raise RuntimeError("controller goal rejected")
        return future.result() if future.done() else None

    def cancel(self):
        if self.terminal():
            return
        if self.request.done():
            self.request.result().cancel_goal_async()
        else:
            cancel_by_id(self.cancel_service, self.id)
            # A cancel service reply can precede acceptance of the original UUID.
            self.request.add_done_callback(self.cancel_accepted)

    @staticmethod
    def cancel_accepted(request):
        handle = request.result()
        if handle.accepted:
            handle.cancel_goal_async()


class ActionClients:
    def __init__(self, node):
        self.goals = []
        self.clock = node.get_clock()
        self.arms, self.arm_cancels = [], []
        self.fingers, self.finger_cancels = [], []
        for side in SIDES:
            arm = f"/{side}_joint_trajectory_controller/follow_joint_trajectory"
            finger = f"/{side}_gripper_controller/gripper_cmd"
            self.arms.append(client(node, FollowJointTrajectory, arm))
            self.arm_cancels.append(node.create_client(CancelGoal, arm + "/_action/cancel_goal"))
            self.fingers.append(client(node, GripperCommand, finger))
            self.finger_cancels.append(
                node.create_client(CancelGoal, finger + "/_action/cancel_goal")
            )

    def send_arm_goals(self, goals, start, owns_control):
        # Leave 250 ms for cancellation before the common start. Stop splines start immediately.
        budget = (start - self.clock.now()).nanoseconds * 1e-9 - 0.25 if start else 0.5
        deadline = time.monotonic() + budget
        if budget <= 0:
            raise TimeoutError("missed arm submission deadline")
        tickets = []
        for arm, cancel, goal in zip(self.arms, self.arm_cancels, goals):
            if not owns_control():
                raise LeaseLost("control lease lost")
            if start:
                goal.trajectory.header.stamp = start.to_msg()
            tickets.append(self.submit(arm, cancel, goal))
        for ticket in tickets:
            if not wait(ticket.request, deadline - time.monotonic()).accepted:
                raise RuntimeError("arm goal rejected")
        if time.monotonic() >= deadline:
            raise TimeoutError("missed arm acceptance deadline")
        return tickets

    def submit(self, action, cancel, goal):
        self.goals = [t for t in self.goals if not t.terminal()]
        ticket = GoalTicket(action, cancel, goal)
        self.goals.append(ticket)
        return ticket

    def finger(self, index, target):
        goal = GripperCommand.Goal()
        goal.command.position = target
        return self.submit(self.fingers[index], self.finger_cancels[index], goal)

    def finish(self, lease):
        deadline = time.monotonic() + 5.0
        goals, self.goals = self.goals, []
        try:
            for goal in goals:
                goal.cancel()
            for goal in goals:
                wait(goal.request, deadline - time.monotonic())
                result = goal.result_future()
                if result is not None:
                    reply = wait(result, deadline - time.monotonic())
                    if reply.status not in TERMINAL:
                        raise RuntimeError(f"controller reported nonterminal status {reply.status}")
        except (TimeoutError, RuntimeError) as exc:
            lease.node.get_logger().error(
                f"Controller acceptance or terminal reply unconfirmed ({exc}); leaving lease to expire"
            )
            lease.abandon()
            return False
        return lease.release()


class ControlLease:
    """One renewable lease for a motion whose action calls run beside the ROS executor."""

    def __init__(self, node, owner):
        self.node = node
        self.owner = owner
        self.changed = Condition()
        self.observed = None
        self.observed_at = 0.0
        self._parking_ended_at = 0.0
        node.create_subscription(
            ControlOwner,
            "/openarm/control/owner",
            self.observe,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.lock = RLock()
        self.token = ""
        self.deadline = 0.0
        self.pending = None
        self.acquire_client = node.create_client(AcquireControl, "/openarm/control/acquire")
        self.release_client = node.create_client(ReleaseControl, "/openarm/control/release")
        self.timer = node.create_timer(0.3, self.renew, autostart=False)

    def observe(self, msg):
        with self.changed:
            self.observed_at = time.monotonic()
            if self.observed is not None and self.observed.parking and not msg.parking:
                self._parking_ended_at = self.observed_at
            self.observed = msg
            self.changed.notify_all()

    def acquire_after_parking(self):
        sent = time.monotonic()
        reply = self.acquire()
        if reply.granted or reply.current_owner:
            return reply
        deadline = time.monotonic() + 6.0
        with self.changed:
            if not self.changed.wait_for(lambda: self.observed_at >= sent, timeout=1.0):
                raise TimeoutError("gateway owner state unavailable")
            if self.observed.parking and not self.observed.owner:
                if not self.changed.wait_for(lambda: not self.observed.parking,
                                             timeout=deadline - time.monotonic()):
                    raise TimeoutError("gateway still parking")
            elif self._parking_ended_at < sent:
                return reply
        return self.acquire()

    def request(self, token):
        return self.acquire_client.call_async(
            AcquireControl.Request(owner=self.owner, lease_s=1.0, token=token)
        )

    def acquire(self):
        sent = time.monotonic()
        future = self.request("")
        try:
            reply = wait(future, 1.0)
        except TimeoutError:
            self.acquire_client.remove_pending_request(future)
            raise
        if reply.granted:
            with self.lock:
                self.token = reply.token
                self.deadline = sent + 1.0
                self.timer.reset()
        return reply

    def owns_control(self):
        with self.lock:
            return bool(self.token) and time.monotonic() < self.deadline

    def renew(self):
        with self.lock:
            if self.owns_control() and self.pending is None:
                sent = time.monotonic()
                self.pending = self.request(self.token)
                self.pending.add_done_callback(lambda f: self.renewed(f, sent))

    def renewed(self, future, sent):
        with self.lock:
            if future is self.pending:
                self.pending = None
                reply = future.result()
                self.deadline = (
                    sent + 1.0
                    if (
                        time.monotonic() < self.deadline
                        and reply.granted
                        and reply.token == self.token
                    )
                    else 0.0
                )

    def abandon(self):
        with self.lock:
            self.timer.cancel()
            self.token = ""
            if self.pending is not None:
                self.acquire_client.remove_pending_request(self.pending)
                self.pending = None

    def release(self):
        with self.lock:
            token = self.token
            self.abandon()
        future = self.release_client.call_async(
            ReleaseControl.Request(owner=self.owner, token=token)
        )
        try:
            return wait(future, 1.0).released
        except TimeoutError:
            self.release_client.remove_pending_request(future)
            raise
