# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from openarm_control.config import ARM_JOINT_VELOCITY_LIMITS_RAD_S
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from openarm_vr_ik import feedback as feedback_module, ik_node
from openarm_vr_ik.feedback import ArmNode
from openarm_vr_ik.mapping import JOINTS, SIDES, target_message


@pytest.fixture
def ik(monkeypatch, request):
    params = {"enabled": True, **getattr(request, "param", {})}
    now = Mock(return_value=1.0)
    monkeypatch.setattr(ik_node, "time", SimpleNamespace(monotonic=now))
    monkeypatch.setattr(feedback_module, "time", SimpleNamespace(monotonic=now))
    monkeypatch.setattr(
        ArmNode,
        "get_clock",
        lambda self: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)
        ),
    )
    monkeypatch.setattr(ArmNode, "__init__", lambda self, name: None)
    monkeypatch.setattr(
        ArmNode,
        "parameter",
        lambda self, name, default: params.get(name, default),
    )
    monkeypatch.setattr(ArmNode, "create_timer", Mock())
    monkeypatch.setattr(ArmNode, "get_logger", Mock())
    monkeypatch.setattr(
        ArmNode, "create_publisher", Mock(side_effect=lambda *args: Mock())
    )
    subscriptions = {}
    monkeypatch.setattr(
        ArmNode,
        "create_subscription",
        lambda self, typ, topic, callback, qos: subscriptions.update({topic: callback}),
    )
    monkeypatch.setattr(ik_node, "setup_from_args", Mock())
    kin = Mock()
    kin.seeds = []
    kin.sync.side_effect = lambda q: kin.seeds.append(q.copy())
    kin.setup.model.joint.return_value.range = (0.0, 0.044)
    kin.solve.return_value = np.tile([10.0] * 7 + [0.044], 2)
    monkeypatch.setattr(ik_node, "Kinematics", Mock(return_value=kin))
    acquire, release = Mock(), Mock()
    acquire.call_async.return_value.done.return_value = True
    acquire.call_async.return_value.result.return_value.granted = True
    acquire.call_async.return_value.result.return_value.token = "lease-1"
    release.call_async.return_value.done.return_value = True
    monkeypatch.setattr(ArmNode, "create_client", Mock(side_effect=[acquire, release]))
    node = ik_node.IkNode()
    joints = "".join(
        f'<joint name="{JOINTS[s][-1]}"><limit lower="0" upper="0.08"/></joint>'
        for s in SIDES
    )
    subscriptions["/robot_description"](String(data=f"<robot>{joints}</robot>"))
    for side in SIDES:
        subscriptions[f"/{side}_mit_controller/control_mode"](String(data="impedance"))
    return node, subscriptions, now


def send_target(sub, side, x=0.0):
    # The source clock need not agree with the receiver's monotonic clock.
    sub[f"/vr/{side}/target"](target_message([x, 0, 0, 1, 0, 0, 0], 0.044, Time()))


def feedback(sub, position, *, stamp=None):
    names = [name for side in SIDES for name in JOINTS[side]]
    values = [position] * 7 + [0.04] + [-position] * 7 + [0.0]
    msg = JointState(name=names[::-1], position=values[::-1])
    msg.header.stamp = Time(sec=1) if stamp is None else stamp
    sub["/joint_states"](msg)


def last_point(node, side):
    msg = node.arm[side].publish.call_args.args[0]
    assert msg.joint_names == JOINTS[side][:7]
    assert msg.header.stamp.sec == msg.header.stamp.nanosec == 0
    (point,) = msg.points
    assert not point.velocities and not point.accelerations  # Linear JTC segment.
    return point


def test_takeover_reseeds_and_limits_first_successful_frame(ik):
    node, sub, now = ik
    send_target(sub, "right")
    send_target(sub, "left")
    sub["/joint_states"](JointState(name=JOINTS["right"], position=[0.0] * 8))
    node.tick()
    node.kin.sync.assert_not_called()
    now.return_value += 0.2
    limits = np.array(ARM_JOINT_VELOCITY_LIMITS_RAD_S)
    for i, measured in enumerate([0.1, 0.3], 1):
        feedback(sub, measured)
        send_target(sub, "right")
        node.tick()
        assert node.kin.sync.call_count == i - 1
        send_target(sub, "left")
        node.kin.solve.side_effect = [None, np.tile([10.0] * 7 + [0.044], 2)]
        node.tick()
        assert node.arm["left"].publish.call_count == (i - 1) * 2
        now.return_value += 0.02
        node.tick()
        assert node.kin.sync.call_count == i
        np.testing.assert_allclose(
            node.kin.seeds[-1],
            [measured] * 7 + [0.022] + [-measured] * 7 + [0.0],
        )
        for side in SIDES:
            point = last_point(node, side)
            start = measured if side == "right" else -measured
            np.testing.assert_allclose(point.positions, start + limits * node.period)
            assert node.finger[side].publish.call_args.args[0].data == pytest.approx(
                0.08
            )
        now.return_value += 0.2
        node.tick()
        for side in SIDES:
            point = last_point(node, side)
            start = measured if side == "right" else -measured
            np.testing.assert_allclose(point.positions, start + limits * node.period)
            assert node.arm[side].publish.call_count == i * 2


def engage(ik, position=0.1):
    node, sub, _ = ik
    feedback(sub, position)
    for side in SIDES:
        send_target(sub, side)
    node.tick()


@pytest.mark.parametrize(
    "ik, hz", [({}, 100.0), ({"tick_hz": 125.0}, 125.0)], indirect=["ik"]
)
def test_rate_sets_timer_solver_step_and_jtc_duration(ik, hz):
    node, _, _ = ik
    engage(ik)
    node.create_timer.assert_called_once_with(1 / hz, node.tick)
    _, solver = ik_node.Kinematics.call_args.args
    assert solver.dt == 1 / hz
    for side in SIDES:
        assert (
            last_point(node, side).time_from_start == Duration(seconds=1 / hz).to_msg()
        )


def test_one_hand_holds_measured_joints_and_gripper_then_reseeds(ik):
    node, sub, now = ik
    engage(ik)
    now.return_value += 0.12
    feedback(sub, 0.3)
    send_target(sub, "left", 0.3)
    node.tick()
    np.testing.assert_allclose(last_point(node, "right").positions, 0.3)
    assert node.finger["right"].publish.call_args.args[0].data == pytest.approx(0.04)
    now.return_value += 0.002
    feedback(sub, 0.5)
    node.tick()
    assert node.arm["right"].publish.call_count == 2
    assert node.arm["left"].publish.call_count == 3
    send_target(sub, "right", 0.6)
    now.return_value += 0.002
    node.tick()
    np.testing.assert_allclose(node.kin.seeds[-1][:7], 0.5)
    np.testing.assert_allclose(
        last_point(node, "right").positions, 0.5 + node.period * node.limits
    )


@pytest.mark.parametrize(
    "cause", ["feedback_timeout", "nonfinite", "mode", "disable", "targets"]
)
def test_voluntary_stop_holds_both_fingers_releases_token_and_reseeds(ik, cause):
    node, sub, now = ik
    engage(ik)
    previous = {s: last_point(node, s).positions for s in SIDES}
    now.return_value += 0.12
    if cause == "nonfinite":
        feedback(sub, float("nan"))
    elif cause == "mode":
        sub["/right_mit_controller/control_mode"](String(data="gravity"))
    elif cause == "disable":
        sub["/vr/enable_request"](Bool(data=False))
    else:
        if cause == "feedback_timeout":
            for s in SIDES:
                send_target(sub, s)
        else:
            feedback(sub, 0.1)
        node.tick()
    release = node.release.call_async.call_args.args[0]
    assert (release.owner, release.token) == ("vr", "lease-1")
    for side, opening in zip(SIDES, (0.04, 0.0)):
        assert last_point(node, side).positions == previous[side]
        assert node.finger[side].publish.call_args.args[0].data == pytest.approx(
            opening
        )
    for s in SIDES:
        send_target(sub, s)
    if cause in ("feedback_timeout", "nonfinite", "mode", "disable"):
        node.tick()
        assert node.kin.solve.call_count == 1
    if cause == "mode":
        feedback(sub, 0.2)
        now.return_value += 0.002
        sub["/right_mit_controller/control_mode"](String(data="impedance"))
        node.tick()
        assert node.kin.solve.call_count == 1
    sub["/vr/enable_request"](Bool(data=True))
    feedback(sub, 0.5)
    node.tick()
    np.testing.assert_allclose(node.kin.seeds[-1][:7], 0.5)
    assert node.active_pub.publish.call_args.args[0].data


def test_acquisition_requires_recent_complete_measurement(ik):
    node, sub, now = ik
    feedback(sub, 0.1)
    now.return_value += 120
    for side in SIDES:
        send_target(sub, side)
    sub["/joint_states"](JointState(name=JOINTS["right"], position=[0.0] * 8))
    node.tick()
    node.acquire.call_async.assert_not_called()
    feedback(sub, 0.1, stamp=Time())  # Complete but already stale at delivery.
    node.tick()
    node.acquire.call_async.assert_not_called()
    engage(ik, 0.8)
    np.testing.assert_allclose(node.kin.seeds[-1][:7], 0.8)


@pytest.mark.parametrize("ik", [{"enabled": False}], indirect=True)
def test_start_disabled_waits_for_enable(ik):
    node, sub, _ = ik
    engage(ik)
    node.kin.solve.assert_not_called()
    assert not node.enable_pub.publish.call_args.args[0].data
    sub["/vr/enable_request"](Bool(data=True))
    node.tick()
    assert node.enable_pub.publish.call_args.args[0].data
    node.kin.sync.assert_called_once()


@pytest.mark.parametrize("cause", ["denied", "expired", "slow_solve"])
def test_lost_lease_never_writes_hold_or_motion(ik, cause):
    node, sub, now = ik
    engage(ik)
    assert node.acquire.call_async.call_args.args[0].token == ""
    now.return_value += 0.31
    req = node.acquire.call_async.return_value
    if cause == "denied":
        req.result.return_value.granted = False
    elif cause == "expired":
        now.return_value += 1
    else:
        req.done.return_value = False

        def slow_solve():
            now.return_value += 1
            return np.zeros(16)

        node.kin.solve.side_effect = slow_solve
    feedback(sub, 0.1)
    for s in SIDES:
        send_target(sub, s)
    node.tick()
    if cause != "expired":
        assert node.acquire.call_async.call_args.args[0].token == "lease-1"
    for s in SIDES:
        assert node.arm[s].publish.call_count == node.finger[s].publish.call_count == 1
    assert not node.token and node.previous is None
    node.release.call_async.assert_not_called()


def test_denied_initial_grant_does_not_start_tracking(ik):
    node, _, _ = ik
    node.acquire.call_async.return_value.result.return_value.granted = False
    engage(ik)
    node.kin.solve.assert_not_called()


def test_unsolved_timeout_with_live_feedback_and_targets(ik):
    node, _, now = ik
    engage(ik)
    node.kin.solve.return_value = None
    for dt in (0.01, 0.1):
        now.return_value += dt
        engage(ik)
    assert node.arm["right"].publish.call_count == 2
    assert not node.token
    node.release.call_async.assert_called_once()


@pytest.mark.parametrize(
    "field,value",
    [("frame", "world"), ("qw", 0.0), ("x", float("nan")), ("gripper", float("inf"))],
)
def test_invalid_target_does_not_refresh_last_good_sample(ik, field, value):
    node, sub, now = ik
    engage(ik)
    old = node.targets["right"]
    now.return_value += 0.02
    msg = target_message([0, 0, 0, 1, 0, 0, 0], 0.044, Time())
    if field == "frame":
        msg.header.frame_id = value
    if field == "qw":
        msg.pose.orientation.w = value
    if field == "x":
        msg.pose.position.x = value
    if field == "gripper":
        msg.gripper = value
    sub["/vr/right/target"](msg)
    assert node.targets["right"] is old


@pytest.mark.parametrize(
    "limits", [[1.0] * 6, [1.0] * 6 + [-2.0], [1.0] * 6 + [float("nan")]]
)
def test_velocity_limits_rejected_at_parameter_boundary(monkeypatch, limits):
    monkeypatch.setattr(ArmNode, "__init__", lambda self, name: None)
    monkeypatch.setattr(
        ArmNode, "model_args", Mock(return_value=SimpleNamespace(tick_hz=500))
    )
    monkeypatch.setattr(ik_node, "setup_from_args", Mock())
    monkeypatch.setattr(ik_node, "ik_params_from_args", Mock())
    monkeypatch.setattr(ik_node, "Kinematics", Mock())
    monkeypatch.setattr(ArmNode, "parameter", lambda self, name, default: limits)
    with pytest.raises(ValueError, match="velocity_limits"):
        ik_node.IkNode()


def test_renewal_grant_extends_deadline_and_release_uses_returned_token(ik):
    node, sub, now = ik
    engage(ik)
    now.return_value += 0.31
    node.acquire.call_async.return_value.result.return_value.token = "renewed"
    engage(ik)
    assert node.acquire.call_async.call_args.args[0].token == "lease-1"
    now.return_value = 2.1  # Beyond the initial grant, within the renewed lease.
    sub["/vr/enable_request"](Bool(data=False))
    assert node.release.call_async.call_args.args[0].token == "renewed"
    assert node.arm["right"].publish.call_count == 3


def test_pause_after_renewal_denial_does_not_publish(ik):
    node, sub, now = ik
    engage(ik)
    now.return_value += 0.31
    renewal = node.acquire.call_async.return_value
    renewal.done.return_value = False
    engage(ik)
    renewal.done.return_value = True
    renewal.result.return_value.granted = False
    sub["/vr/enable_request"](Bool(data=False))
    for side in SIDES:
        assert (
            node.arm[side].publish.call_count
            == node.finger[side].publish.call_count
            == 2
        )
    node.release.call_async.assert_not_called()
