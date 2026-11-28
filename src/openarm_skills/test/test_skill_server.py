from types import SimpleNamespace
from unittest.mock import Mock
from xml.etree import ElementTree

import pytest
from ament_index_python.packages import get_package_share_path
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes as MoveIt
from openarm_control_msgs.action import ExecuteSkill
from openarm_skills.skill_server import SkillServer, move_goal, move_result, named_states, valid_goal
from rclpy.task import Future

Result = ExecuteSkill.Result
CONFIG = get_package_share_path("openarm_bimanual_moveit_config") / "config"


@pytest.fixture(scope="module")
def targets():
    return named_states((CONFIG / "openarm_v1.0/openarm_bimanual.srdf").read_text())


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("suffix,state,positions,tolerance", [
    ("arm", "home", [0.] * 7, 1e-3),
    ("arm", "hands_up", [0., 0., 0., 2., 0., 0., 0.], 1e-3),
    ("gripper", "open", [0.044], 1e-4),
    ("gripper", "closed", [0.], 1e-4),
])
def test_named_goal(targets, side, suffix, state, positions, tolerance):
    group = f"{side}_{suffix}"
    stem = "joint" if suffix == "arm" else "finger_joint"
    expected = {f"openarm_{side}_{stem}{i}": q for i, q in enumerate(positions, 1)}
    assert targets[group, state] == expected
    goal = move_goal(group, targets[group, state], 0.35)
    assert goal.request.group_name == group
    assert goal.request.max_velocity_scaling_factor == goal.request.max_acceleration_scaling_factor == 0.35
    assert goal.planning_options.plan_only is False
    constraint, = goal.request.goal_constraints
    assert {j.joint_name: j.position for j in constraint.joint_constraints} == expected
    for joint in constraint.joint_constraints:
        assert joint.tolerance_above == joint.tolerance_below == tolerance
        assert joint.weight == 1.0


def test_missing_state():
    srdf = ElementTree.parse(CONFIG / "openarm_v1.0/openarm_bimanual.srdf").getroot()
    srdf.remove(srdf.find("group_state[@group='right_gripper'][@name='closed']"))
    with pytest.raises(ValueError, match="right_gripper/closed"):
        named_states(ElementTree.tostring(srdf))


@pytest.mark.parametrize("skill,side,scale,valid", [
    ("pose_home", "left", 1.0, True), ("gripper_close", "right", 0.01, True),
    ("pose_hands_up", "both", 0.5, True), ("invalid", "both", 1.0, False),
    ("gripper_open", "", 1.0, False), ("pose_home", "left", 0.0, False),
    ("pose_home", "left", -0.1, False), ("pose_home", "left", 1.1, False),
    ("pose_home", "left", float("nan"), False),
])
def test_validation(skill, side, scale, valid):
    assert valid_goal(ExecuteSkill.Goal(skill_name=skill, side=side, speed_scale=scale)) is valid


@pytest.mark.parametrize("name,expected", [
    ("SUCCESS", Result.SUCCESS), ("PLANNING_FAILED", Result.PLANNING_FAILED),
    ("NO_IK_SOLUTION", Result.PLANNING_FAILED), ("INVALID_GROUP_NAME", Result.PLANNING_FAILED),
    ("INVALID_ROBOT_STATE", Result.PLANNING_FAILED), ("CONTROL_FAILED", Result.CONTROLLER_FAILED),
    ("TIMED_OUT", Result.CONTROLLER_FAILED), ("PREEMPTED", Result.CONTROLLER_FAILED),
])
def test_moveit_result(name, expected):
    assert move_result(getattr(MoveIt, name)) == (expected, name)


def test_unknown_moveit_result():
    assert move_result(-989) == (Result.CONTROLLER_FAILED, "unknown MoveIt code -989")


def test_lease_lost_while_moving(targets, monkeypatch):
    server = SkillServer.__new__(SkillServer)
    server.targets = targets
    server.lease = Mock()
    server.get_logger = Mock()
    server.lease.release.return_value = False
    server.lease.acquire.return_value.granted = True
    server.lease.owns_control.return_value = True
    server.move = Mock()
    child = Mock(accepted=True)
    accepted, finished = Future(), Future()
    accepted.set_result(child)
    server.move.send_goal_async.return_value = accepted
    child.get_result_async.return_value = finished
    phases = []

    def feedback(phase):
        phases.append(phase)
        if phase == "executing":
            server.lease.owns_control.return_value = False

    def moveit_stopped():
        child.cancel_goal_async.assert_called_once()
        server.lease.release.assert_not_called()
        reply = MoveGroup.Result(error_code=MoveIt(val=MoveIt.PREEMPTED))
        finished.set_result(SimpleNamespace(result=reply))

    server.feedback = feedback
    monkeypatch.setattr("openarm_skills.skill_server.rclpy.ok", lambda: True)
    monkeypatch.setattr("openarm_skills.skill_server.time.sleep", lambda _: moveit_stopped())
    req = ExecuteSkill.Goal(skill_name="pose_home", side="both", speed_scale=0.5)
    code, message = server.run(SimpleNamespace(request=req, is_cancel_requested=False))
    assert code == Result.NOT_OWNER and "lease lost" in message
    assert phases == ["planning", "executing", "stopping"]
    server.move.send_goal_async.assert_called_once()
    server.lease.release.assert_called_once()
