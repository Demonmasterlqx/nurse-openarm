"""ROS clients for coordinated arm and gripper actions."""

import math
import time
from threading import Event
from uuid import uuid4

from action_msgs.msg import GoalInfo, GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID

SIDES = ("left", "right")


def fresh(msg, now):
    return (
        msg is not None
        and 0 <= (now - Time.from_msg(msg.header.stamp, now.clock_type)).nanoseconds <= 120_000_000
    )


def arm_hold(positions, side):
    names = [f"openarm_{side}_joint{i}" for i in range(1, 8)]
    q = [positions.get(n, math.nan) for n in names]
    if not all(map(math.isfinite, q)):
        return None
    return JointTrajectory(
        joint_names=names,
        points=[JointTrajectoryPoint(positions=q, velocities=[0.0] * 7, accelerations=[0.0] * 7)],
    )


def measured_holds(msg, now):
    if not fresh(msg, now):
        return None
    positions = dict(zip(msg.name, msg.position))
    holds = {s: arm_hold(positions, s) for s in SIDES}
    return holds if all(holds.values()) else None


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

    def send_arm_goals(self, goals, start):
        # Leave 250 ms for cancellation before the common start. Stop splines start immediately.
        budget = (start - self.clock.now()).nanoseconds * 1e-9 - 0.25 if start else 0.5
        deadline = time.monotonic() + budget
        if budget <= 0:
            raise TimeoutError("missed arm submission deadline")
        tickets = []
        for arm, cancel, goal in zip(self.arms, self.arm_cancels, goals):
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

    def finish(self):
        deadline = time.monotonic() + 5.0
        goals, self.goals = self.goals, []
        for goal in goals:
            goal.cancel()
        for goal in goals:
            wait(goal.request, deadline - time.monotonic())
            result = goal.result_future()
            if result is not None:
                reply = wait(result, deadline - time.monotonic())
                if reply.status not in TERMINAL:
                    raise RuntimeError(f"controller reported nonterminal status {reply.status}")
