"""Execute SRDF named-state skills through MoveGroup, one goal per service at a time."""

import time
from threading import RLock
from xml.etree import ElementTree

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from openarm_control_msgs.action import ExecuteSkill
from openarm_control_msgs.msg import MotionManagerState
from openarm_mit_bringup.motion_clients import GoalTicket, SIDES, TERMINAL, cancel_by_id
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


def skill_label(req):
    return f"request_id={req.request_id!r} skill={req.skill_name!r} side={req.side!r}"


def move_goal(group, joints, scale):
    tolerance = 1e-3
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
        self.get_logger().info("Waiting for /move_group SRDF")
        if not params.wait_for_services(timeout_sec=120.0):
            raise TimeoutError("/move_group parameter services unavailable")
        response = params.get_parameters(["robot_description_semantic"])
        rclpy.spin_until_future_complete(self, response, timeout_sec=60.0)
        if not response.done():
            raise TimeoutError("reading /move_group robot_description_semantic timed out")
        self.targets = named_states(response.result().values[0].string_value)
        self.move = ActionClient(self, MoveGroup, "/move_action")
        self.move_cancel = self.create_client(CancelGoal, "/move_action/_action/cancel_goal")
        self.lock = RLock()
        self.active = None
        self.state = MotionManagerState(state="idle")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MotionManagerState, "/openarm/skill_server/state", qos)
        self.create_timer(0.2, self.publish)
        self.action = ActionServer(
            self, ExecuteSkill, "/openarm/execute_skill", self.execute,
            callback_group=ReentrantCallbackGroup(), goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.publish()
        self.get_logger().info("/openarm/execute_skill ready")

    def publish(self):
        with self.lock:
            self.state.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(self.state)

    def feedback(self, phase, progress=0.0):
        with self.lock:
            self.active.publish_feedback(ExecuteSkill.Feedback(
                phase=phase, progress=progress, elapsed_time=time.monotonic() - self.started,
            ))
            self.state.state = "stopping" if phase == "stopping" else "executing"
            self.state.progress = progress
            self.publish()

    def stop_reason(self, handle):
        if handle.is_cancel_requested:
            return Result.CANCELED, "skill canceled"
        return None

    def run_group(self, handle, goal):
        self.feedback("planning")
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
        self.get_logger().info(f"Starting {skill_label(req)} speed_scale={req.speed_scale:g}")
        try:
            suffix, state = SKILLS[req.skill_name]
            for side in (SIDES if req.side == "both" else (req.side,)):
                group = f"{side}_{suffix}"
                goal = move_goal(group, self.targets[group, state], req.speed_scale)
                code, message = self.run_group(handle, goal)
                if code != Result.SUCCESS:
                    return code, f"{group}: {message}"
        except RCLError as exc:
            raise TimeoutError(f"MoveGroup reply unconfirmed: {exc}") from exc
        return Result.SUCCESS, "skill completed"

    def execute(self, handle):
        logger = self.get_logger()
        label = skill_label(handle.request)
        with self.lock:
            if self.active is not None:
                handle.abort()
                logger.warning(f"Rejected {label}: busy")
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
                logger.info(f"Completed {label}")
            elif code == Result.CANCELED:
                handle.canceled()
                logger.info(f"{label}: {message}")
            else:
                handle.abort()
                if code == Result.INVALID_GOAL:
                    logger.warning(f"Rejected {label}: {message}")
                else:
                    logger.error(f"Failed {label} error_code={code}: {message}")
            return Result(success=code == Result.SUCCESS, error_code=code, message=message)
        finally:
            with self.lock:
                self.active = None
                self.state = MotionManagerState(state="idle")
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
