"""ROS clients for coordinated arm and gripper actions."""

import time
from threading import Event, RLock
from uuid import uuid4

from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory, GripperCommand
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


class ActionClients:
    def __init__(self, node):
        self.clock = node.get_clock()
        self.arms, self.arm_cancels = [], []
        self.fingers, self.finger_cancels = [], []
        for side in SIDES:
            arm = f"/{side}_joint_trajectory_controller/follow_joint_trajectory"
            finger = f"/{side}_gripper_controller/gripper_cmd"
            self.arms.append(client(node, FollowJointTrajectory, arm))
            self.arm_cancels.append(
                node.create_client(CancelGoal, arm + "/_action/cancel_goal")
            )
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
        requests = []
        ids = [new_goal_id() for _ in self.arms]
        try:
            for arm, goal, goal_id in zip(self.arms, goals, ids):
                if not owns_control():
                    raise LeaseLost("control lease lost")
                if start:
                    goal.trajectory.header.stamp = start.to_msg()
                requests.append(arm.send_goal_async(goal, goal_uuid=goal_id))
            for request in requests:
                handle = wait(request, deadline - time.monotonic())
                if not handle.accepted:
                    raise RuntimeError("arm goal rejected")
            if time.monotonic() >= deadline:
                raise TimeoutError("missed arm acceptance deadline")
        except (KeyboardInterrupt, RuntimeError, TimeoutError):
            active = []
            for request, cancel, goal_id in zip(requests, self.arm_cancels, ids):
                if not request.done():
                    cancel_by_id(cancel, goal_id)
                    request.add_done_callback(self.cancel_late_goal)
                elif request.result().accepted:
                    handle = request.result()
                    active.append((handle, handle.get_result_async()))
            self.cancel_unfinished(active)
            raise
        return [(r.result(), r.result().get_result_async()) for r in requests]

    @staticmethod
    def cancel_late_goal(request):
        handle = request.result()
        if handle.accepted:
            handle.cancel_goal_async()

    @staticmethod
    def cancel_unfinished(active):
        deadline = time.monotonic() + 5.0
        pending = [
            (h.cancel_goal_async(), result) for h, result in active if not result.done()
        ]
        for reply, result in pending:
            wait(reply, deadline - time.monotonic())
            wait(result, deadline - time.monotonic())

    def finger(self, index, target):
        goal = GripperCommand.Goal()
        goal.command.position = target
        goal_id = new_goal_id()
        request = self.fingers[index].send_goal_async(goal, goal_uuid=goal_id)
        try:
            handle = wait(request)
        except (KeyboardInterrupt, TimeoutError):
            cancel_by_id(self.finger_cancels[index], goal_id)
            request.add_done_callback(self.cancel_late_goal)
            raise
        if not handle.accepted:
            raise RuntimeError(f"{SIDES[index]} finger command rejected")
        return handle, handle.get_result_async()


class ControlLease:
    """One renewable lease for a motion whose action calls run beside the ROS executor."""

    def __init__(self, node, owner):
        self.node = node
        self.owner = owner
        self.lock = RLock()
        self.token = ""
        self.deadline = 0.0
        self.pending = None
        self.acquire_client = node.create_client(
            AcquireControl, "/openarm/control/acquire"
        )
        self.release_client = node.create_client(
            ReleaseControl, "/openarm/control/release"
        )
        self.timer = node.create_timer(0.3, self.renew, autostart=False)

    def request(self, token):
        return self.acquire_client.call_async(
            AcquireControl.Request(owner=self.owner, lease_s=1.0, token=token)
        )

    def acquire(self):
        sent = time.monotonic()
        reply = wait(self.request(""), 1.0)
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
                    sent + 1.0 if reply.granted and reply.token == self.token else 0.0
                )

    def release(self):
        with self.lock:
            token, self.token = self.token, ""
            self.timer.cancel()
            pending, self.pending = self.pending, None
        # Requests to distinct services can cross in flight.
        if pending is not None:
            try:
                wait(pending, 1.0)
            except TimeoutError as exc:
                self.node.get_logger().warning(
                    f"Lease renewal outstanding at release: {exc}"
                )
        reply = wait(
            self.release_client.call_async(
                ReleaseControl.Request(owner=self.owner, token=token)
            ),
            1.0,
        )
        return reply.released
