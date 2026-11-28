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

from openarm_vr_ik import ik_node
from openarm_vr_ik.feedback import ArmNode
from openarm_vr_ik.mapping import JOINTS, SIDES, target_message


@pytest.fixture
def ik(monkeypatch, request):
    params = {"tick_hz": 500.0, **getattr(request, "param", {})}
    now = Mock(return_value=1.0)
    monkeypatch.setattr(ik_node, "time", SimpleNamespace(monotonic=now))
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
    kin.solve.return_value = np.tile([10.0] * 7 + [0.044], 2)
    monkeypatch.setattr(ik_node, "Kinematics", Mock(return_value=kin))
    client = Mock()
    client.call_async.return_value.done.return_value = True
    client.call_async.return_value.result.return_value.granted = True
    monkeypatch.setattr(ArmNode, "create_client", Mock(return_value=client))
    node = ik_node.IkNode()
    joints = "".join(
        f'<joint name="{JOINTS[s][-1]}"><limit lower="0" upper="0.08"/></joint>'
        for s in SIDES
    )
    subscriptions["/robot_description"](String(data=f"<robot>{joints}</robot>"))
    return node, subscriptions, now


def send_target(sub, side, x=0.0):
    # The source clock need not agree with the receiver's monotonic clock.
    sub[f"/vr/{side}/target"](target_message([x, 0, 0, 1, 0, 0, 0], 0.044, Time()))


def feedback(sub, position):
    names = [name for side in SIDES for name in JOINTS[side]]
    values = [position] * 7 + [0.04] + [-position] * 7 + [0.0]
    sub["/joint_states"](JointState(name=names[::-1], position=values[::-1]))


def last_point(node, side):
    msg = node.arm[side].publish.call_args.args[0]
    assert msg.joint_names == JOINTS[side][:7]
    assert msg.header.stamp.sec == msg.header.stamp.nanosec == 0
    (point,) = msg.points
    assert point.time_from_start == Duration(seconds=0.01).to_msg()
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
            node.kin.sync.call_args.args[0],
            [measured] * 7 + [0.022] + [-measured] * 7 + [0.0],
        )
        for side in SIDES:
            point = last_point(node, side)
            start = measured if side == "right" else -measured
            np.testing.assert_allclose(point.positions, start + limits * 0.002)
            np.testing.assert_allclose(point.velocities, limits)
            assert node.finger[side].publish.call_args.args[0].data == pytest.approx(
                0.08
            )
        now.return_value += 0.2
        node.tick()
        for side in SIDES:
            point = last_point(node, side)
            start = measured if side == "right" else -measured
            np.testing.assert_allclose(point.positions, start + limits * 0.002)
            assert list(point.velocities) == [0.0] * 7
            assert node.arm[side].publish.call_count == i * 2


def test_one_hand_holds_last_target_then_both_time_out(ik):
    node, sub, now = ik
    feedback(sub, 0.1)
    send_target(sub, "right", 0.2)
    node.tick()
    node.kin.solve.assert_not_called()
    send_target(sub, "left", 0.1)
    node.tick()
    now.return_value += 0.2
    send_target(sub, "left", 0.3)
    node.tick()
    calls = node.kin.set_target.call_args_list[-2:]
    assert [(c.args[0], c.args[1][0]) for c in calls] == [("right", 0.2), ("left", 0.3)]
    now.return_value += 0.099
    node.tick()
    positions = {s: last_point(node, s).positions for s in SIDES}
    now.return_value += 0.002
    node.tick()
    for s in SIDES:
        point = last_point(node, s)
        assert point.positions == positions[s] and list(point.velocities) == [0.0] * 7
    node.tick()
    assert node.kin.solve.call_count == 3
    for s in SIDES:
        assert node.arm[s].publish.call_count == 4
        assert node.finger[s].publish.call_count == 3


def test_nonfinite_measurement(ik):
    _, sub, _ = ik
    with pytest.raises(ValueError, match="non-finite /joint_states"):
        feedback(sub, float("nan"))


def test_disable_stops_once_and_reenable_reseeds_from_feedback(ik):
    node, sub, now = ik
    feedback(sub, 0.1)
    for side in SIDES:
        send_target(sub, side)
    node.tick()
    last_positions = {side: last_point(node, side).positions for side in SIDES}
    sub["/vr/enable"](Bool(data=False))
    for side in SIDES:
        point = last_point(node, side)
        assert point.positions == last_positions[side]
        assert list(point.velocities) == [0.0] * 7

    feedback(sub, 0.3)
    for _ in range(3):
        now.return_value += 0.2
        for side in SIDES:
            send_target(sub, side)
        node.tick()
    sub["/vr/enable"](Bool(data=False))
    assert node.kin.sync.call_count == node.kin.solve.call_count == 1
    for side in SIDES:
        assert node.arm[side].publish.call_count == 2
        assert node.finger[side].publish.call_count == 1

    sub["/vr/enable"](Bool(data=True))
    node.tick()
    assert node.kin.sync.call_count == node.kin.solve.call_count == 2
    np.testing.assert_allclose(node.kin.sync.call_args.args[0], node.measured.ravel())
    step = np.array(ARM_JOINT_VELOCITY_LIMITS_RAD_S) * min(node.period, 0.01)
    for side, start in zip(SIDES, (0.3, -0.3)):
        np.testing.assert_allclose(last_point(node, side).positions, start + step)
        assert node.arm[side].publish.call_count == 3
        assert node.finger[side].publish.call_count == 2
    sub["/vr/enable"](Bool(data=True))
    assert node.get_logger().info.call_count == 2


@pytest.mark.parametrize("ik", [{"enabled": False}], indirect=True)
def test_start_disabled_waits_for_enable(ik):
    node, sub, _ = ik
    feedback(sub, 0.1)
    for side in SIDES:
        send_target(sub, side)
    node.tick()
    node.kin.sync.assert_not_called()
    for side in SIDES:
        node.arm[side].publish.assert_not_called()
        node.finger[side].publish.assert_not_called()

    sub["/vr/enable"](Bool(data=True))
    node.tick()
    node.kin.sync.assert_called_once()
    for side in SIDES:
        node.arm[side].publish.assert_called_once()
        node.finger[side].publish.assert_called_once()


def test_lease_grant_and_denied_renewal(ik):
    node, sub, now = ik
    feedback(sub, 0.1)
    for side in SIDES:
        send_target(sub, side)
    request = node.acquire.call_async.return_value
    request.done.return_value = False
    node.tick()
    node.kin.solve.assert_not_called()
    request.done.return_value = True
    request.result.return_value.granted = False
    node.tick()
    node.kin.solve.assert_not_called()
    for granted in (True, False):
        now.return_value += 0.31
        for side in SIDES:
            send_target(sub, side)
        request.result.return_value.granted = granted
        node.tick()
    assert node.kin.solve.call_count == 1
    assert node.previous is None and not node.owned
    for side in SIDES:
        assert list(last_point(node, side).velocities) == [0.0] * 7
