from threading import RLock
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, call
from xml.etree import ElementTree

import pytest
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_path
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes as MoveIt
from openarm_control_msgs.action import ExecuteSkill
from openarm_control_msgs.msg import ControlOwner, MotionManagerState
from openarm_mit_bringup import motion_clients
from openarm_skills import skill_server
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


@pytest.fixture
def motion(targets, monkeypatch):
    clock = SimpleNamespace(now=10.0, tick=lambda: None)

    def sleep(seconds):
        clock.now += seconds
        clock.tick()

    clock.monotonic = lambda: clock.now
    clock.sleep = sleep
    monkeypatch.setattr(skill_server, "time", clock)
    monkeypatch.setattr(motion_clients, "time", clock)
    monkeypatch.setattr(skill_server.rclpy, "ok", lambda: True)
    server = SkillServer.__new__(SkillServer)
    server.targets = targets
    server.lock = RLock()
    server.active = None
    server.state = MotionManagerState(state="idle")
    server.feedback, server.publish, server.get_logger = Mock(), Mock(), Mock()
    server.lease = Mock(lock=RLock(), observed=None, observed_at=0.0, token="test", deadline=30.0)
    server.lease.acquire.return_value = SimpleNamespace(granted=True, current_owner="moveit")
    server.lease.owns_control.side_effect = lambda: motion_clients.ControlLease.owns_control(server.lease)
    server.lease.release.return_value = True
    server.move, server.move_cancel = Mock(), Mock()
    accepted, finished = Future(), Future()
    server.move.send_goal_async.return_value = accepted
    child = Mock(accepted=True)
    child.get_result_async.return_value = finished
    outer = Mock(request=ExecuteSkill.Goal(skill_name="pose_home", side="both", speed_scale=0.5),
                 is_cancel_requested=False)
    return SimpleNamespace(server=server, lease=server.lease, outer=outer, accepted=accepted,
                           child=child, finished=finished, clock=clock)


def terminal(future, status=GoalStatus.STATUS_SUCCEEDED, code=MoveIt.SUCCESS):
    future.set_result(SimpleNamespace(status=status, result=MoveGroup.Result(error_code=MoveIt(val=code))))


@pytest.mark.parametrize("late_cancel", ["before_result", "during_release"])
def test_both_completed_before_cancel(motion, late_cancel):
    m = motion
    goals = []

    def send(goal, goal_uuid):
        goals.append(goal.request.group_name)
        m.lease.release.assert_not_called()
        accepted, finished = Future(), Future()
        accepted.set_result(Mock(accepted=True, get_result_async=lambda: finished))
        if len(goals) == 2 and late_cancel == "before_result":
            def tick():
                if m.outer.is_cancel_requested:
                    terminal(finished)
                m.outer.is_cancel_requested = True
            m.clock.tick = tick
        else:
            terminal(finished)
        return accepted

    def release():
        if late_cancel == "during_release":
            m.outer.is_cancel_requested = True
        return True

    m.server.move.send_goal_async.side_effect = send
    m.lease.release.side_effect = release
    reply = m.server.execute(m.outer)
    assert reply.success and reply.error_code == Result.SUCCESS
    assert goals == ["left_arm", "right_arm"]
    m.outer.succeed.assert_called_once()
    m.outer.canceled.assert_not_called()
    m.lease.acquire.assert_called_once()
    m.lease.release.assert_called_once()


@pytest.mark.parametrize("reason", ["denied", "expired"])
def test_lease_lost(motion, reason):
    m = motion
    m.accepted.set_result(m.child)
    if reason == "expired":
        m.lease.deadline = 10.1
    def tick():
        if m.child.cancel_goal_async.called:
            m.lease.release.assert_not_called()
            terminal(m.finished, GoalStatus.STATUS_ABORTED, MoveIt.CONTROL_FAILED)
        elif reason == "denied":
            refusal = Future()
            refusal.set_result(SimpleNamespace(granted=False))
            m.lease.pending = refusal
            motion_clients.ControlLease.renewed(m.lease, refusal, m.clock.now)
    m.clock.tick = tick
    reply = m.server.execute(m.outer)
    assert reply.error_code == Result.NOT_OWNER and "lease lost" in reply.message
    m.child.cancel_goal_async.assert_called_once()
    m.lease.release.assert_called_once()
    m.server.move.send_goal_async.assert_called_once()


@pytest.mark.parametrize("stage", ["acceptance", "cancel", "disconnect"])
def test_unconfirmed_expires_without_release(motion, stage):
    m = motion
    if stage != "acceptance":
        m.accepted.set_result(m.child)
        def tick():
            if stage == "cancel":
                m.outer.is_cancel_requested = True
            else:
                m.server.move.server_is_ready.return_value = False
        m.clock.tick = tick
    reply = m.server.execute(m.outer)
    assert reply.error_code == Result.TIMEOUT and "unconfirmed" in reply.message
    assert m.clock.now == pytest.approx(15.0 if stage == "acceptance" else 15.02)
    m.lease.abandon.assert_called_once()
    m.lease.release.assert_not_called()
    m.server.get_logger().warning.assert_called_once()
    m.server.move.send_goal_async.assert_called_once()
    if stage == "acceptance":
        cancel, = m.server.move_cancel.call_async.call_args.args
        assert cancel.goal_info.goal_id == m.server.move.send_goal_async.call_args.kwargs['goal_uuid']
        m.accepted.set_result(m.child)
    m.child.cancel_goal_async.assert_called_once()


@pytest.mark.parametrize("accepted", [True, False])
def test_early_cancel_waits_for_movegroup(motion, accepted):
    m = motion
    def tick():
        m.lease.release.assert_not_called()
        if not m.outer.is_cancel_requested:
            m.outer.is_cancel_requested = True
        elif not m.accepted.done():
            m.child.accepted = accepted
            m.accepted.set_result(m.child)
        else:
            m.child.cancel_goal_async.assert_called_once()
            terminal(m.finished, GoalStatus.STATUS_CANCELED, MoveIt.PREEMPTED)
    m.clock.tick = tick
    assert m.server.execute(m.outer).error_code == Result.CANCELED
    m.lease.release.assert_called_once()
    m.lease.abandon.assert_not_called()
    m.server.move.send_goal_async.assert_called_once()


def test_unknown_status_cannot_release(motion):
    m = motion
    m.accepted.set_result(m.child)
    terminal(m.finished, GoalStatus.STATUS_UNKNOWN, MoveIt.UNDEFINED)
    assert m.server.execute(m.outer).error_code == Result.TIMEOUT
    m.lease.abandon.assert_called_once()
    m.lease.release.assert_not_called()


@pytest.mark.parametrize("owner,parking", [("vr", False), ("", False)])
def test_refusal_outside_parking(motion, owner, parking):
    m = motion
    m.lease.acquire.return_value = SimpleNamespace(granted=False, current_owner=owner)
    m.lease.observed = ControlOwner(owner=owner, parking=parking)
    m.lease.observed_at = m.clock.now
    m.lease.changed = MagicMock()
    assert m.server.execute(m.outer).error_code == Result.NOT_OWNER
    m.lease.acquire.assert_called_once()
    if owner:
        m.lease.changed.wait_for.assert_not_called()
    m.server.move.send_goal_async.assert_not_called()


@pytest.mark.parametrize("after", ["free", "vr", "still_parking"])
def test_parking_retry(motion, after):
    m = motion
    m.lease.observed = ControlOwner(parking=True)
    m.lease.changed = MagicMock()
    def wait_parking(predicate, timeout):
        assert not predicate() and timeout == 6.0
        if after == "still_parking":
            m.clock.now += timeout
            return False
        m.lease.observed = ControlOwner(owner="vr" if after == "vr" else "", parking=False)
        return predicate()
    m.lease.changed.wait_for.side_effect = wait_parking
    first = SimpleNamespace(granted=False, current_owner="")
    second = SimpleNamespace(granted=after == "free", current_owner="vr" if after == "vr" else "")
    m.lease.acquire.side_effect = [first, second]
    m.accepted.set_result(m.child)
    terminal(m.finished)
    assert m.server.execute(m.outer).error_code == (Result.SUCCESS if after == "free" else Result.NOT_OWNER)
    assert m.lease.acquire.call_args_list == [call(), call()]
    m.lease.changed.wait_for.assert_called_once()


@pytest.mark.parametrize("stage", ["acceptance", "result"])
def test_failed_reply_abandons_uuid(motion, stage):
    m = motion
    if stage == "acceptance":
        m.accepted.set_exception(RuntimeError("transport error"))
    else:
        m.accepted.set_result(m.child)
        m.finished.set_exception(RuntimeError("transport error"))
    reply = m.server.execute(m.outer)
    assert reply.error_code == Result.TIMEOUT and "unconfirmed" in reply.message
    cancel, = m.server.move_cancel.call_async.call_args.args
    assert cancel.goal_info.goal_id == m.server.move.send_goal_async.call_args.kwargs['goal_uuid']
    m.lease.abandon.assert_called_once()
    m.lease.release.assert_not_called()


def test_accepted_motion_can_take_longer_than_five_seconds(motion):
    m = motion
    m.outer.request.side = "right"
    m.accepted.set_result(m.child)
    def tick():
        if m.clock.now >= 16.0:
            terminal(m.finished)
    m.clock.tick = tick
    assert m.server.execute(m.outer).success
    m.child.cancel_goal_async.assert_not_called()
    m.lease.release.assert_called_once()


def test_result_request_transport_failure(motion):
    m = motion
    m.accepted.set_result(m.child)
    m.child.get_result_async.side_effect = skill_server.RCLError("result service unavailable")
    reply = m.server.execute(m.outer)
    assert reply.error_code == Result.TIMEOUT and "unconfirmed" in reply.message
    m.lease.abandon.assert_called_once()
    m.lease.release.assert_not_called()
