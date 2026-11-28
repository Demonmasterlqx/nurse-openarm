# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from control_msgs.msg import (
    DynamicJointState,
    InterfaceValue,
    JointTrajectoryControllerState,
)
from controller_manager_msgs.msg import ControllerState
from trajectory_msgs.msg import JointTrajectoryPoint
from openarm_control.config import ARM_JOINT_VELOCITY_LIMITS_RAD_S
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Header, String

from openarm_vr_ik import feedback as feedback_module, ik_node
from openarm_vr_ik.feedback import ArmNode
from openarm_vr_ik.mapping import JOINTS, SIDES, target_message


def contract_gateway(node, now, *, startup=False):
    """A v2 peer with fresh feedback at rest, hence a 10 ms parking point."""
    owner = token = ""
    reservation = "bringup" if startup else ""
    until = now() + 5.0 if startup else now()
    deadline = 0.0
    generation = 0
    parks = []

    def park(duration):
        nonlocal owner, token, until
        owner = token = ""
        until = now() + duration
        parks.append(("right_arm", "left_arm", "right_gripper", "left_gripper"))

    def acquire(req):
        nonlocal owner, token, deadline, generation
        if owner and now() >= deadline:
            park(0.31)
        eligible = (
            req.owner in ("bringup", "vr", "care_motion", "moveit")
            and 0 < req.lease_s <= 5
        )
        granted = (
            eligible
            and now() >= until
            and (
                (
                    not owner
                    and not req.token
                    and (not reservation or req.owner == reservation)
                )
                or (owner == req.owner and token == req.token)
            )
        )
        if granted:
            if not owner:
                generation += 1
                token = f"lease-{generation}"
            owner, deadline = req.owner, now() + req.lease_s
        return SimpleNamespace(granted=granted, token=token if granted else "")

    def release(req):
        nonlocal reservation
        if owner and now() >= deadline:
            park(0.31)
        if not owner or (req.owner, req.token) != (owner, token):
            return SimpleNamespace(released=False)
        if reservation == owner:
            reservation = ""
        park(0.31)
        return SimpleNamespace(released=True)

    def completed(response):
        future = Mock()
        future.done.return_value = True
        future.result.return_value = response
        return future

    node.acquire.call_async.side_effect = lambda req: completed(acquire(req))
    node.release.call_async.side_effect = lambda req: completed(release(req))

    return SimpleNamespace(acquire=acquire, release=release, park=park, parks=parks)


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
    listing = Mock()
    listing.call_async.return_value.result.return_value.controller = [
        ControllerState(
            name=f"{s}_{kind}_controller", state="active", is_chained=(kind == "mit")
        )
        for s in SIDES
        for kind in ("joint_trajectory", "mit")
    ]
    monkeypatch.setattr(
        ArmNode, "create_client", Mock(side_effect=[listing, acquire, release])
    )
    node = ik_node.IkNode()
    contract_gateway(node, now)
    joints = "".join(
        f'<joint name="{JOINTS[s][-1]}"><limit lower="0" upper="0.08"/></joint>'
        for s in SIDES
    )
    subscriptions["/robot_description"](String(data=f"<robot>{joints}</robot>"))
    for side in SIDES:
        subscriptions[f"/{side}_mit_controller/control_mode"](String(data="impedance"))
    node.tick()  # First controller list request.
    return node, subscriptions, now


def send_target(sub, side, x=0.0):
    (topic,) = (key for key in sub if key.endswith(f"/{side}/target"))
    sub[topic](target_message([x, 0, 0, 1, 0, 0, 0], 0.044, Time(sec=1)))


def feedback(sub, position, *, stamp=None, reference=None):
    names = [name for side in SIDES for name in JOINTS[side]]
    values = [position] * 7 + [0.04] + [-position] * 7 + [0.0]
    msg = JointState(name=names[::-1], position=values[::-1])
    msg.header.stamp = Time(sec=1) if stamp is None else stamp
    for side, sign in zip(SIDES, (1, -1)):
        q = position if reference is None else reference
        state = JointTrajectoryControllerState(
            header=msg.header,
            joint_names=JOINTS[side][:7],
            reference=JointTrajectoryPoint(positions=[sign * q] * 7),
        )
        sub[f"/{side}_joint_trajectory_controller/controller_state"](state)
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
        now.return_value += 0.32  # Gateway parking after release.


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


def test_one_hand_holds_last_reference_and_measured_gripper_then_reseeds(ik):
    node, sub, now = ik
    engage(ik)
    previous = np.array(last_point(node, "right").positions)
    now.return_value += 0.06
    feedback(sub, 0.3)
    send_target(sub, "left")
    node.kin.solve.return_value = np.tile([*previous, 0.044], 2)
    node.tick()
    now.return_value += 0.055
    send_target(sub, "left", 0.3)
    node.tick()
    np.testing.assert_allclose(last_point(node, "right").positions, previous)
    assert node.finger["right"].publish.call_args.args[0].data == pytest.approx(0.04)
    now.return_value += 0.002
    feedback(sub, 0.5)
    node.tick()
    assert node.arm["right"].publish.call_count == 3
    assert node.arm["left"].publish.call_count == 4
    node.kin.solve.return_value = np.tile([10.0] * 7 + [0.044], 2)
    send_target(sub, "right", 0.6)
    now.return_value += 0.002
    node.tick()
    np.testing.assert_allclose(node.kin.seeds[-1][:7], 0.5)
    np.testing.assert_allclose(
        last_point(node, "right").positions, previous + node.period * node.limits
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
    now.return_value += 0.32
    engage(ik, 0.5)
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
    node.tick()  # Renew the chain snapshot after the simulated 120-second pause.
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
    # Keep input and output alive while advancing to the scheduled renewal.
    for _ in range(5):
        now.return_value += 0.05
        engage(ik)
    now.return_value += 0.06
    node.acquire.call_async.side_effect = None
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
        assert node.arm[s].publish.call_count == node.finger[s].publish.call_count == 6
    assert not node.token and node.previous is None
    node.release.call_async.assert_not_called()


def test_denied_initial_grant_does_not_start_tracking(ik):
    node, _, _ = ik
    node.acquire.call_async.side_effect = None
    node.acquire.call_async.return_value.result.return_value.granted = False
    engage(ik)
    node.kin.solve.assert_not_called()


def test_unsolved_timeout_with_live_feedback_and_targets(ik):
    node, _, now = ik
    engage(ik)
    node.kin.solve.return_value = None
    for dt in (0.04, 0.04, 0.03):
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
    msg = target_message([0, 0, 0, 1, 0, 0, 0], 0.044, Time(sec=1))
    if field == "frame":
        msg.header.frame_id = value
    if field == "qw":
        msg.pose.orientation.w = value
    if field == "x":
        msg.pose.position.x = value
    if field == "gripper":
        msg.gripper = value
    sub["/vr/webxr/right/target"](msg)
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


@pytest.mark.parametrize("reply", ["same", "changed", "denied"])
def test_renewal_and_pause(ik, reply):
    node, sub, now = ik
    engage(ik)
    for _ in range(6):
        now.return_value += 0.05
        engage(ik)
    node.acquire.call_async.side_effect = None
    renewal = node.acquire.call_async.return_value
    renewal.done.return_value = False
    now.return_value += 0.02
    node.next_acquire = now()
    engage(ik)
    assert node.acquire.call_async.call_args.args[0].token == "lease-1"
    count = node.arm["right"].publish.call_count
    renewal.done.return_value = True
    renewal.result.return_value.token = "changed" if reply == "changed" else "lease-1"
    renewal.result.return_value.granted = reply != "denied"
    sub["/vr/enable_request"](Bool(data=False))
    if reply == "same":
        assert node.release.call_async.call_args.args[0].token == "lease-1"
        assert node.arm["right"].publish.call_count == count + 1
    else:
        assert node.arm["right"].publish.call_count == count
        node.release.call_async.assert_not_called()


def test_pause_before_first_grant_releases_it_without_writing(ik):
    node, sub, _ = ik
    node.acquire.call_async.side_effect = None
    grant = node.acquire.call_async.return_value
    grant.done.return_value = False
    engage(ik)
    sub["/vr/enable_request"](Bool(data=False))
    grant.done.return_value = True
    (callback,) = grant.add_done_callback.call_args.args
    callback(grant)
    assert node.release.call_async.call_args.args[0].token == "lease-1"
    for s in SIDES:
        node.arm[s].publish.assert_not_called()
        node.finger[s].publish.assert_not_called()


def test_takeover_and_pause_start_at_actual_jtc_reference(ik):
    node, sub, _ = ik
    feedback(sub, 0.3, reference=0.12)
    for side in SIDES:
        send_target(sub, side)
    node.tick()
    for side, start in zip(SIDES, (0.12, -0.12)):
        velocity = (np.array(last_point(node, side).positions) - start) / node.period
        np.testing.assert_allclose(velocity, node.limits)
    before = last_point(node, "right").positions
    sub["/vr/enable_request"](Bool(data=False))
    assert last_point(node, "right").positions == before


@pytest.mark.parametrize("during_solve", [True, False])
def test_single_hand_crosses_deadline_before_next_tick(ik, during_solve):
    node, sub, now = ik
    engage(ik)
    now.return_value = 1.06
    feedback(sub, 0.3)
    send_target(sub, "left")
    node.tick()
    now.return_value = 1.094
    if during_solve:

        def solve():
            now.return_value = 1.109
            return np.zeros(16)

        node.kin.solve.side_effect = solve
    node.tick()
    now.return_value = 1.110
    previous = np.array(last_point(node, "right").positions)
    send_target(sub, "right")
    assert "right" in node.held
    assert node.finger["right"].publish.call_args.args[0].data == pytest.approx(0.04)
    node.kin.solve.side_effect = None
    node.tick()
    np.testing.assert_allclose(node.kin.seeds[-1][:7], 0.3)
    velocity = (np.array(last_point(node, "right").positions) - previous) / node.period
    assert np.all(abs(velocity) <= node.limits + 1e-12)


def test_late_success_after_unsolved_ticks_is_discarded(ik):
    node, sub, now = ik
    engage(ik)
    original = last_point(node, "right").positions
    node.kin.solve.side_effect = [None, None, None, np.ones(16)]
    for t in (1.030, 1.060, 1.090, 1.115):
        now.return_value = t
        engage(ik)
    assert node.previous is None
    assert last_point(node, "right").positions == original
    assert node.arm["right"].publish.call_count == 2


def test_feedback_age_includes_callback_preemption(ik, monkeypatch):
    node, sub, now = ik

    def ros_now():
        now.return_value = 1.125
        return SimpleNamespace(nanoseconds=1_000_000_000)

    monkeypatch.setattr(ArmNode, "get_clock", lambda self: SimpleNamespace(now=ros_now))
    engage(ik)
    assert node.measured_at == 1.0
    node.acquire.call_async.assert_not_called()


def test_feedback_expiry_holds_latest_gripper_measurement(ik, monkeypatch):
    node, sub, now = ik
    engage(ik)
    now.return_value += 0.12
    monkeypatch.setattr(
        ArmNode,
        "get_clock",
        lambda self: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_120_000_000)
        ),
    )
    for side in SIDES:
        msg = DynamicJointState(
            header=Header(stamp=Time(sec=1, nanosec=110000000)),
            joint_names=[JOINTS[side][-1]],
            interface_values=[
                InterfaceValue(interface_names=["feedback/position"], values=[0.063])
            ],
        )
        sub[f"/{side}_gripper_controller/controller_state"](msg)
        msg.interface_values[0].values = [float("nan")]
        sub[f"/{side}_gripper_controller/controller_state"](msg)
    node.tick()
    for side in SIDES:
        assert node.finger[side].publish.call_args.args[0].data == 0.063


@pytest.mark.parametrize("stamp", [Time(), Time(nanosec=899000000), Time(sec=2)])
def test_target_rejects_unstamped_stale_or_future_sample(ik, stamp):
    node, sub, _ = ik
    sub["/vr/webxr/right/target"](target_message([0, 0, 0, 1, 0, 0, 0], 0.0, stamp))
    assert not node.targets


@pytest.mark.parametrize(
    "ik", [{"input_source": "scripted"}, {"input_source": "webxr"}], indirect=True
)
def test_only_selected_input_can_target_or_toggle(ik):
    node, sub, _ = ik
    source = "scripted" if "/vr/scripted/right/target" in sub else "webxr"
    other = "webxr" if source == "scripted" else "scripted"
    assert all(not topic.startswith(f"/vr/{other}/") for topic in sub)
    sub[f"/vr/{source}/enable_request"](Bool(data=True))
    if source == "webxr":
        toggle = sub["/vr/webxr/toggle"]
        toggle(Empty())
        toggle(Empty())
        assert node.enabled
        sub["/vr/enable_request"](Bool(data=False))
        toggle(Empty())
        assert node.enabled
    sub["/vr/enable_request"](Bool(data=False))
    assert not node.enabled


@pytest.mark.parametrize("which", ["jtc", "chain"])
def test_wrong_controller_path_blocks_takeover_and_releases(ik, which):
    node, sub, now = ik
    controllers = node.listing.call_async.return_value.result.return_value.controller
    state = next(
        c
        for c in controllers
        if c.name
        == (
            "left_joint_trajectory_controller"
            if which == "jtc"
            else "right_mit_controller"
        )
    )
    state.state, state.is_chained = (
        ("inactive", False) if which == "jtc" else ("active", False)
    )
    engage(ik)
    node.acquire.call_async.assert_not_called()
    state.state = "active"
    state.is_chained = True
    now.return_value += 0.5
    engage(ik)
    engage(ik)
    assert node.token
    state.is_chained = False
    if which == "jtc":
        state.state = "inactive"
    for _ in range(12):
        now.return_value += 0.05
        engage(ik)
    assert not node.token
    node.release.call_async.assert_called_once()


def test_reserved_startup_and_gateway_restart_with_contract_peer(ik):
    node, _, now = ik
    peer = contract_gateway(node, now, startup=True)

    def request(who, key=""):
        return SimpleNamespace(owner=who, token=key, lease_s=1.0)

    engage(ik)
    assert not node.token
    now.return_value += 5.01
    engage(ik)
    engage(ik)
    assert not node.token
    home = peer.acquire(request("bringup"))
    assert home.granted
    peer.release(request("bringup", home.token))
    assert not peer.acquire(request("vr")).granted
    now.return_value += 0.32
    engage(ik)
    assert node.token and not peer.acquire(request("moveit")).granted
    old = node.token
    count = node.arm["right"].publish.call_count
    peer.park(5.0)  # Gateway restart invalidates both endpoints' old session.
    node.next_acquire = now()
    engage(ik)
    assert not node.token and node.arm["right"].publish.call_count == count
    assert not peer.acquire(request("care_motion")).granted
    now.return_value += 5.01
    assert not peer.acquire(request("vr", old)).granted
    assert peer.acquire(request("care_motion")).granted
    now.return_value += 1.01
    assert not peer.acquire(request("vr")).granted
    assert len(peer.parks) == 3


def test_shutdown_parks_four_actuators_before_release(ik):
    node, _, _ = ik
    engage(ik)
    writes = []
    for side in SIDES:
        node.arm[side].publish.side_effect = lambda msg, s=side: writes.append(
            (s, "arm")
        )
        node.finger[side].publish.side_effect = lambda msg, s=side: writes.append(
            (s, "gripper")
        )
    future = node.release.call_async.return_value
    node.release.call_async.side_effect = (
        lambda req: writes.append((req.owner, req.token)) or future
    )
    node.shutdown(Mock())
    assert writes == [
        ("right", "arm"),
        ("right", "gripper"),
        ("left", "arm"),
        ("left", "gripper"),
        ("vr", "lease-1"),
    ]


def test_late_initial_grant_while_paused_still_uses_granted_token(ik):
    node, sub, now = ik
    node.acquire.call_async.side_effect = None
    grant = node.acquire.call_async.return_value
    grant.done.return_value = False
    engage(ik)
    sub["/vr/enable_request"](Bool(data=False))
    # Losing discovery does not retract the first request or its queued response.
    node.acquire.service_is_ready.return_value = False
    now.return_value += 1.2
    node.tick()
    grant.done.return_value = True
    node.tick()
    assert node.release.call_async.call_args.args[0].token == "lease-1"
    node.arm["right"].publish.assert_not_called()


def test_unanswered_initial_request_can_retry(ik):
    node, _, now = ik
    node.acquire.call_async.side_effect = None
    node.acquire.call_async.return_value.done.return_value = False
    engage(ik)
    now.return_value += 1.01
    engage(ik)
    # The controller snapshot also expired and needs a new query.
    node.acquire.call_async.return_value.done.return_value = True
    engage(ik)
    assert node.token and node.acquire.call_async.call_count == 2


def test_broadcast_stamp_cannot_reveal_one_frozen_finger(ik, monkeypatch):
    node, sub, now = ik
    feedback(sub, 0.1)
    finger = node.measured[0, 7]
    now.return_value += 0.3
    monkeypatch.setattr(
        ArmNode,
        "get_clock",
        lambda self: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_300_000_000)
        ),
    )
    # With hardware timeout_action=warn the broadcaster repeats the stale finger
    # alongside this cycle's seven fresh arm positions and current header stamp.
    feedback(sub, 0.3, stamp=Time(sec=1, nanosec=300_000_000))
    assert node.measured_at == now() and node.measured[0, 7] == finger
    np.testing.assert_allclose(node.measured[0, :7], 0.3)


def test_resume_can_request_again_if_withdrawn_server_never_answered(ik):
    node, sub, now = ik
    late, current = Mock(), Mock()
    late.done.return_value = False
    current.done.return_value = True
    current.result.return_value.granted = True
    current.result.return_value.token = "new-session"
    node.acquire.call_async.side_effect = [late, current]
    engage(ik)
    sub["/vr/enable_request"](Bool(data=False))
    now.return_value += 1.2
    sub["/vr/enable_request"](Bool(data=True))
    engage(ik)
    engage(ik)
    assert node.token == "new-session"
    late.result.return_value.granted = True
    late.result.return_value.token = "old-session"
    for registration in late.add_done_callback.call_args_list:
        registration.args[0](late)
    assert node.release.call_async.call_args.args[0].token == "old-session"
    assert node.token == "new-session" and node.releasing is None
