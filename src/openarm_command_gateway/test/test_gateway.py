from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from openarm_command_gateway import gateway as module
from openarm_control_msgs.srv import AcquireControl, ReleaseControl


@pytest.fixture
def gateway(monkeypatch):
    clock = Mock(return_value=10.0)
    monkeypatch.setattr(module, "time", Mock(monotonic=clock))
    rclpy.init()
    node = module.Gateway()
    node.stops = {s: Mock() for s in module.SIDES}
    node.grippers = {s: Mock() for s in module.SIDES}
    node.direct = {s: Mock() for s in module.SIDES}
    activity(node, "active", "active")
    node.cancels = [Mock(), Mock()]
    node.clock_time = clock
    feedback(node)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def activity(node, left, right):
    controllers = [SimpleNamespace(name=f"{side}_{kind}_controller", state=SimpleNamespace(label=state))
                   for side, route in zip(module.SIDES, [left, right])
                   for kind, state in [("mit", "active"), ("joint_trajectory", route), ("gripper", "active")]]
    node.activity(SimpleNamespace(controllers=controllers))


def feedback(node):
    stamp = node.get_clock().now().to_msg()
    js = JointState()
    js.header.stamp = stamp
    for side, delta in zip(module.SIDES, [0.0, 0.4]):
        names = [f"openarm_{side}_joint{i}" for i in range(1, 8)]
        state = JointTrajectoryControllerState(
            joint_names=names[::-1],
            reference=JointTrajectoryPoint(
                positions=[float(i) + delta for i in reversed(range(7))]
            ),
        )
        state.header.stamp = stamp
        node.references[side] = state
        js.name.extend(names + [f"openarm_{side}_finger_joint1"])
        js.position.extend([float(i) for i in range(7)] + [0.018])
    node.observe(js)


def acquire(node, token="", owner="vr"):
    return node.acquire(
        AcquireControl.Request(owner=owner, token=token, lease_s=2.0), AcquireControl.Response()
    )


def release(node, token, owner="vr"):
    return node.release(
        ReleaseControl.Request(owner=owner, token=token), ReleaseControl.Response()
    ).released


def idle(node):
    assert not acquire(node).granted
    node.clock_time.return_value = 15.0
    feedback(node)
    node.tick()
    assert node.parking
    node.clock_time.return_value = node.until
    node.tick()
    assert not node.parking


@pytest.mark.parametrize("trigger", ["expiry", "release"])
def test_handoff(gateway, trigger):
    g = gateway
    idle(g)
    first = acquire(g).token
    assert first and acquire(g, first).token == first
    assert not acquire(g).granted and not release(g, "other")
    if trigger == "release":
        assert release(g, first)
    else:
        g.clock_time.return_value += 2.0
        g.tick()
    assert g.parking and not g.owner
    assert not acquire(g).granted and not acquire(g, first).granted
    assert g.until == pytest.approx(g.clock_time() + 1.1)
    for i, side in enumerate(module.SIDES):
        point = g.stops[side].publish.call_args.args[0].points[0]
        assert list(point.positions) == list(range(7))
        assert point.time_from_start.nanosec == pytest.approx([1e7, 8e8][i], abs=1)
        assert g.grippers[side].publish.call_args.args[0].data == 0.018
        info = g.cancels[i].call_async.call_args.args[0].goal_info
        assert not any(info.goal_id.uuid) and info.stamp.sec == info.stamp.nanosec == 0
    g.clock_time.return_value = g.until
    assert not acquire(g, first).granted
    assert acquire(g).token not in ("", first)


@pytest.mark.parametrize("fault", ["missing finger", "stale reference", "stale measured"])
def test_startup_retries(gateway, fault):
    g = gateway
    assert g.until == 15.0 and not acquire(g, "pre-restart").granted
    if fault == "missing finger":
        g.joint_state.name.pop()
    elif fault == "stale reference":
        g.references["left"].header.stamp = module.Time().to_msg()
    else:
        g.joint_state.header.stamp.sec = 0
    g.clock_time.return_value = 16.0
    assert not acquire(g).granted
    feedback(g)
    assert not acquire(g).granted
    assert g.cancels[0].call_async.call_count >= 2
    g.clock_time.return_value = g.until
    assert acquire(g).granted


def test_startup_reservation(gateway):
    g = gateway
    g.reserve = "bringup"
    idle(g)
    assert not acquire(g).granted
    token = acquire(g, owner="bringup").token
    assert token and release(g, token, "bringup")
    g.clock_time.return_value = g.until
    assert acquire(g).granted


def test_stale_cancel_cannot_reach_next_holder(gateway):
    from concurrent.futures import Future

    g = gateway
    idle(g)
    token = acquire(g).token
    delayed = Future()
    g.cancels[1].call_async.return_value = delayed
    assert release(g, token)
    g.clock_time.return_value = g.until
    assert not acquire(g).granted
    delayed.set_result(None)
    assert acquire(g).granted


def test_reboot_parks_goals_sent_after_first_stop(gateway):
    g = gateway
    g.tick()
    g.joint_state.position[-1] = 0.031  # pre-restart client commanded a new opening
    g.clock_time.return_value = 15.0
    assert not acquire(g).granted
    assert g.grippers["right"].publish.call_args.args[0].data == 0.031
    assert g.cancels[1].call_async.call_count == 2
    g.clock_time.return_value = g.until
    assert acquire(g).granted


def test_pending_startup_cancel_keeps_grippers_parked(gateway):
    from concurrent.futures import Future

    delayed = Future()
    gateway.cancels[0].call_async.return_value = delayed
    gateway.tick()
    gateway.clock_time.return_value = 15.0
    gateway.joint_state.position[-1] = 0.021
    assert not acquire(gateway).granted
    assert gateway.grippers["right"].publish.call_args.args[0].data == 0.021
    delayed.set_result(None)
    gateway.tick()
    gateway.clock_time.return_value = gateway.until
    assert acquire(gateway).granted


def test_reroute_during_parking(gateway):
    g = gateway
    idle(g)
    token = acquire(g).token
    assert release(g, token)
    activity(g, "inactive", "active")
    g.references["right"].header.stamp = module.Time().to_msg()
    g.tick()
    direct = g.direct["left"].publish.call_args.args[0]
    assert list(direct.positions) == list(range(7))
    assert list(direct.velocities) == list(direct.accelerations) == [0.] * 7
    g.direct["right"].publish.assert_not_called()
    assert not acquire(g).granted
    feedback(g)
    g.tick()
    g.clock_time.return_value = g.until
    assert acquire(g).granted


def test_missing_manager_state_cannot_select_direct_path(gateway):
    gateway.activity(SimpleNamespace(controllers=[]))
    gateway.clock_time.return_value = 20.
    assert not acquire(gateway).granted
    assert gateway.parking
    for side in module.SIDES:
        gateway.direct[side].publish.assert_not_called()


def test_reactivation_needs_new_jtc_reference(gateway):
    g = gateway
    idle(g)
    token = acquire(g).token
    activity(g, "inactive", "inactive")
    assert release(g, token)
    feedback(g)  # Last buffered frame from the previous activation.
    activity(g, "active", "active")
    g.clock_time.return_value = g.until
    assert not acquire(g).granted
    feedback(g)
    g.tick()
    g.clock_time.return_value = g.until
    assert acquire(g).granted
