"""MoveIt-planned skills behind the control lease: /openarm/execute_skill.

Node `skill_server`, MultiThreadedExecutor + ReentrantCallbackGroup, one goal
at a time (same pattern as openarm_care_motions/action_server.py).

Coupling: ROS 2, moveit_msgs (MoveGroup action /move_action provided by the
existing move_group in openarm_mit_moveit.launch.py), openarm_control_msgs.

execute_callback, in order, aborting with the given code:
  1. another goal executing                                  -> BUSY
  2. skill_name not in SKILLS, side not in left/right/both,
     speed_scale outside (0, 1]                              -> INVALID_GOAL
  3. ControlLease(node, "moveit").acquire() not granted      -> NOT_OWNER
     (reuse ControlLease from openarm_mit_bringup's motion_clients.py;
     do not write a second lease client)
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
result arrives. Release the lease in every exit path after step 3.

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
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from openarm_control_msgs.action import ExecuteSkill
from openarm_control_msgs.msg import ControlOwner, MotionManagerState
from openarm_mit_bringup.motion_clients import ControlLease, SIDES
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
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

    def run_group(self, handle, goal):
        stop = self.stop_reason(handle)
        if stop:
            self.feedback("stopping")
            return stop
        self.feedback("planning")
        if not self.move.server_is_ready():
            return Result.CONTROLLER_FAILED, "/move_action unavailable"

        # Retain the lease while waiting for acceptance so a late goal can be stopped.
        pending = self.move.send_goal_async(goal)
        child = None
        while rclpy.ok():
            if not stop:
                stop = self.stop_reason(handle)
                if stop:
                    self.feedback("stopping")
                    if child is not None:
                        child.cancel_goal_async()
            if pending.done():
                if child is not None:
                    return stop or move_result(pending.result().result.error_code.val)
                child = pending.result()
                if not child.accepted:
                    return stop or (Result.CONTROLLER_FAILED, "MoveGroup rejected goal")
                pending = child.get_result_async()
                if stop:
                    child.cancel_goal_async()
                else:
                    self.feedback("executing")
                continue
            if not self.move.server_is_ready():
                return Result.CONTROLLER_FAILED, "/move_action disconnected before result"
            time.sleep(0.05)
        raise ExternalShutdownException()

    def run(self, handle):
        req = handle.request
        if not valid_goal(req):
            return Result.INVALID_GOAL, "invalid skill, side or speed scale"
        reply = self.lease.acquire()
        if not reply.granted:
            return Result.NOT_OWNER, f"control held by {reply.current_owner}"
        release_error = None
        try:
            suffix, state = SKILLS[req.skill_name]
            for side in (SIDES if req.side == "both" else (req.side,)):
                group = f"{side}_{suffix}"
                goal = move_goal(group, self.targets[group, state], req.speed_scale)
                code, message = self.run_group(handle, goal)
                if code != Result.SUCCESS:
                    return code, f"{group}: {message}"
        finally:
            try:
                if not self.lease.release():
                    release_error = Result.NOT_OWNER, "control lease already lost at release"
            except TimeoutError as exc:
                release_error = Result.TIMEOUT, f"lease release unconfirmed: {exc}"
            if release_error:
                self.get_logger().warning(release_error[1])
        return release_error or (Result.SUCCESS, "skill completed")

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
            if code == Result.SUCCESS and handle.is_cancel_requested:
                self.feedback("stopping")
                code, message = Result.CANCELED, "skill canceled"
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
