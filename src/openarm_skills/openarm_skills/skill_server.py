"""MoveIt-planned skills behind the control lease: /openarm/execute_skill.

Node `skill_server`, MultiThreadedExecutor + ReentrantCallbackGroup, one goal
at a time (same pattern as openarm_care_motions/action_server.py).

Coupling: ROS 2, moveit_msgs (MoveGroup action /move_action provided by the
existing move_group in openarm_mit_moveit.launch.py), openarm_control_msgs.

execute_callback, in order, aborting with the given code:
  1. another goal executing                                  -> BUSY
  2. skill_name not in SKILLS, side not in left/right/both,
     speed_scale outside (0, 1]                              -> INVALID_GOAL
  3. Acquire the moveit lease. On an unowned parking window wait up to 6 s
     and retry once. A competing owner or final refusal -> NOT_OWNER.
  4. for each group of the skill (side "both" = left then right, sequentially):
       publish feedback phase="planning";
       send MoveGroup.Goal with request.group_name, goal_constraints from the
       SRDF named state (joint constraints, tolerance 1e-3 rad / 1e-4 m),
       max_velocity_scaling_factor = max_acceleration_scaling_factor =
       speed_scale, planning_options.plan_only = False;
       on accept publish phase="executing";
       MoveItErrorCodes.SUCCESS -> next group; PLANNING_FAILED / NO_IK /
       INVALID_* codes -> PLANNING_FAILED; CONTROL_FAILED / TIMED_OUT /
       others -> CONTROLLER_FAILED with the MoveIt code name in message.
     Lease lost during execution -> cancel the MoveGroup goal, NOT_OWNER.
  5. SUCCESS, progress 1.0.
Cancel: cancel the active MoveGroup goal (MoveIt stops the JTC trajectory;
the JTC holds), publish phase="stopping", result CANCELED after the MoveGroup
result arrives. Allow 5 s to confirm acceptance or a stop. If unconfirmed,
return TIMEOUT and stop renewing so the gateway parks on expiry.

SKILLS maps names to (group suffix, named state):
  pose_home      -> ("arm", "home")
  pose_hands_up  -> ("arm", "hands_up")
  gripper_open   -> ("gripper", "open")
  gripper_close  -> ("gripper", "closed")
Group name = f"{side}_{suffix}". Named-state joint values are read once at
startup from the /robot_description_semantic parameter of move_group (SRDF
XML; group_state elements). Note the v1 SRDF spells the left half-closed state
"half closed"; it is not used. A skill whose state is missing for a group
fails startup (ValueError) — the SRDF is configuration, not user input.

State: publishes MotionManagerState on /openarm/skill_server/state like the
care-motion server (state idle/executing/stopping, motion_name = skill_name).
"""

import time
from threading import RLock
from xml.etree import ElementTree

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from openarm_control_msgs.action import ExecuteSkill
from openarm_control_msgs.msg import ControlOwner, MotionManagerState
from openarm_mit_bringup.motion_clients import ControlLease, GoalTicket, SIDES, TERMINAL, cancel_by_id
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile

SKILLS = {
    "pose_home": ("arm", "home"),
    "pose_hands_up": ("arm", "hands_up"),
    "gripper_open": ("gripper", "open"),
    "gripper_close": ("gripper", "closed"),
}
Result = ExecuteSkill.Result
MOVEIT_CODES = {getattr(MoveItErrorCodes, name): name for name in dir(MoveItErrorCodes)
                if name.isupper() and isinstance(getattr(MoveItErrorCodes, name), int)}


def named_states(xml):
    srdf = ElementTree.fromstring(xml)
    targets = {}
    for suffix, state in SKILLS.values():
        for side in SIDES:
            group = f"{side}_{suffix}"
            joints = srdf.findall(f"group_state[@group='{group}'][@name='{state}']/joint")
            if not joints:
                raise ValueError(f"missing SRDF joint target for {group}/{state}")
            targets[group, state] = {j.attrib["name"]: float(j.attrib["value"]) for j in joints}
    return targets


def valid_goal(req):
    return req.skill_name in SKILLS and req.side in (*SIDES, "both") and 0 < req.speed_scale <= 1


def move_goal(group, joints, scale):
    tolerance = 1e-3 if group.endswith("_arm") else 1e-4
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = group
    request.pipeline_id = "ompl"
    request.start_state.is_diff = True
    request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=q, tolerance_above=tolerance,
                        tolerance_below=tolerance, weight=1.0) for name, q in joints.items()
    ])]
    request.max_velocity_scaling_factor = scale
    request.max_acceleration_scaling_factor = scale
    request.allowed_planning_time = 5.0
    request.num_planning_attempts = 3
    goal.planning_options.plan_only = False
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal


def move_result(code):
    name = MOVEIT_CODES.get(code, f"unknown MoveIt code {code}")
    if code == MoveItErrorCodes.SUCCESS:
        return Result.SUCCESS, name
    if name.startswith("INVALID_") or code in (MoveItErrorCodes.PLANNING_FAILED, MoveItErrorCodes.NO_IK_SOLUTION):
        return Result.PLANNING_FAILED, name
    return Result.CONTROLLER_FAILED, name


class SkillServer(Node):
    def __init__(self):
        super().__init__("skill_server")
        params = AsyncParameterClient(self, "/move_group")
        if not params.wait_for_services(timeout_sec=120.0):
            raise TimeoutError("/move_group parameter services unavailable")
        response = params.get_parameters(["robot_description_semantic"])
        rclpy.spin_until_future_complete(self, response, timeout_sec=60.0)
        if not response.done():
            raise TimeoutError("reading /move_group robot_description_semantic timed out")
        self.targets = named_states(response.result().values[0].string_value)
        self.move = ActionClient(self, MoveGroup, "/move_action")
        self.move_cancel = self.create_client(CancelGoal, "/move_action/_action/cancel_goal")
        self.lease = ControlLease(self, "moveit")
        self.lock = RLock()
        self.active = None
        self.state = MotionManagerState(state="idle")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MotionManagerState, "/openarm/skill_server/state", qos)
        self.create_subscription(ControlOwner, "/openarm/control/owner", self.owner_changed, qos)
        self.create_timer(0.2, self.publish)
        self.action = ActionServer(
            self, ExecuteSkill, "/openarm/execute_skill", self.execute,
            callback_group=ReentrantCallbackGroup(), goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.publish()

    def publish(self):
        with self.lock:
            self.state.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(self.state)

    def owner_changed(self, msg):
        with self.lock:
            if self.state.control_owner != msg.owner:
                self.state.control_owner = msg.owner
                self.publish()

    def feedback(self, phase, progress=0.0):
        with self.lock:
            self.active.publish_feedback(ExecuteSkill.Feedback(
                phase=phase, progress=progress, elapsed_time=time.monotonic() - self.started,
            ))
            self.state.state = "stopping" if phase == "stopping" else "executing"
            self.state.progress = progress
            self.publish()

    def stop_reason(self, handle):
        if not self.lease.owns_control():
            return Result.NOT_OWNER, "control lease lost"
        if handle.is_cancel_requested:
            return Result.CANCELED, "skill canceled"
        return None

    def acquire(self):
        lease = self.lease
        sent = time.monotonic()
        reply = lease.acquire()
        if reply.granted or reply.current_owner:
            return reply
        # The acquire response and the owner sample travel on different DDS channels.
        deadline = time.monotonic() + 6.0
        with lease.changed:
            if lease.observed is None or not lease.observed.parking:
                lease.changed.wait_for(lambda: lease.observed_at >= sent, timeout=1.0)
            if lease.observed is None or lease.observed.owner or not lease.observed.parking:
                return reply
            lease.changed.wait_for(lambda: not lease.observed.parking,
                                   timeout=deadline - time.monotonic())
        return lease.acquire()

    def run_group(self, handle, goal):
        self.feedback("planning")
        with self.lease.lock:
            stop = self.stop_reason(handle)
            if stop:
                self.feedback("stopping")
                return stop
            if not self.move.server_is_ready():
                return Result.CONTROLLER_FAILED, "/move_action unavailable"
            ticket = GoalTicket(self.move, self.move_cancel, goal)

        stop_by = None
        result = None
        while rclpy.ok():
            if result is None and ticket.request.done():
                if ticket.request.exception() is not None:
                    cancel_by_id(self.move_cancel, ticket.id)
                    raise TimeoutError(f"MoveGroup acceptance unconfirmed: {ticket.request.exception()}")
                result = ticket.result_future()
                if result is None:
                    return self.stop_reason(handle) or stop or (Result.CONTROLLER_FAILED, "MoveGroup rejected goal")
                if stop is None:
                    self.feedback("executing")
            if result is not None and result.done():
                if result.exception() is not None:
                    cancel_by_id(self.move_cancel, ticket.id)
                    raise TimeoutError(f"MoveGroup result unconfirmed: {result.exception()}")
                reply = result.result()
                if reply.status not in TERMINAL:
                    ticket.cancel()
                    raise TimeoutError(f"MoveGroup terminal result unconfirmed (status {reply.status})")
                if not self.lease.owns_control():
                    if stop is None:
                        self.feedback("stopping")
                    return Result.NOT_OWNER, "control lease lost"
                code = reply.result.error_code.val
                if stop and (reply.status == GoalStatus.STATUS_CANCELED or code == MoveItErrorCodes.PREEMPTED):
                    return stop
                return move_result(code)

            now = time.monotonic()
            if stop is None:
                stop = self.stop_reason(handle)
                if stop is None and not self.move.server_is_ready():
                    stop = Result.CONTROLLER_FAILED, "/move_action disconnected"
                if stop:
                    self.feedback("stopping")
                    ticket.cancel()
                    stop_by = now + 5.0
            deadline = ticket.accept_by if result is None else stop_by
            if deadline is not None and now >= deadline:
                if stop is None:
                    self.feedback("stopping")
                    ticket.cancel()
                stage = "acceptance" if result is None else "terminal result"
                raise TimeoutError(f"MoveGroup {stage} unconfirmed after 5 s")
            time.sleep(0.02 if deadline is None else min(0.02, deadline - now))
        raise ExternalShutdownException()

    def run(self, handle):
        req = handle.request
        if not valid_goal(req):
            return Result.INVALID_GOAL, "invalid skill, side or speed scale"
        reply = self.acquire()
        if not reply.granted:
            owner = reply.current_owner
            return Result.NOT_OWNER, f"control held by {owner}" if owner else "control unavailable"
        confirmed = False
        try:
            suffix, state = SKILLS[req.skill_name]
            for side in (SIDES if req.side == "both" else (req.side,)):
                group = f"{side}_{suffix}"
                goal = move_goal(group, self.targets[group, state], req.speed_scale)
                code, message = self.run_group(handle, goal)
                if code != Result.SUCCESS:
                    message = f"{group}: {message}"
                    break
            confirmed = True
        except RCLError as exc:
            raise TimeoutError(f"MoveGroup reply unconfirmed: {exc}") from exc
        finally:
            if not confirmed:
                self.lease.abandon()
                self.get_logger().warning("MoveGroup goal unconfirmed; leaving lease to expire for gateway parking")
        try:
            released = self.lease.release()
        except TimeoutError as exc:
            self.get_logger().warning(f"Lease release unconfirmed: {exc}")
            if code == Result.SUCCESS:
                return Result.TIMEOUT, f"lease release unconfirmed: {exc}"
        else:
            if not released and code == Result.SUCCESS:
                return Result.NOT_OWNER, "control lease already lost at release"
        return code, "skill completed" if code == Result.SUCCESS else message

    def execute(self, handle):
        with self.lock:
            if self.active is not None:
                handle.abort()
                return Result(error_code=Result.BUSY, message="another skill is executing")
            self.active = handle
            self.started = time.monotonic()
            self.state.state = "executing"
            self.state.motion_name = handle.request.skill_name
            self.state.request_id = handle.request.request_id
            self.publish()
        try:
            try:
                code, message = self.run(handle)
            except TimeoutError as exc:
                code, message = Result.TIMEOUT, str(exc)
            if code == Result.SUCCESS:
                self.feedback("executing", 1.0)
                handle.succeed()
            elif code == Result.CANCELED:
                handle.canceled()
            else:
                handle.abort()
            return Result(success=code == Result.SUCCESS, error_code=code, message=message)
        finally:
            with self.lock:
                self.active = None
                self.state = MotionManagerState(state="idle", control_owner=self.state.control_owner)
                self.publish()


def main() -> None:
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = SkillServer()
        executor.add_node(node)
        try:
            executor.spin()
        finally:
            executor.shutdown()
            node.action.destroy()
            node.move.destroy()
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
