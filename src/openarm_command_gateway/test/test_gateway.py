from unittest.mock import Mock

import pytest
import rclpy
from sensor_msgs.msg import JointState

from openarm_command_gateway.gateway import Gateway, SIDES, measured_holds
from openarm_control_msgs.srv import AcquireControl, ReleaseControl


@pytest.fixture
def gateway():
    rclpy.init()
    node = Gateway()
    node.stops = {s: Mock() for s in SIDES}
    yield node
    node.destroy_node()
    rclpy.shutdown()


def acquire(node, token=""):
    return node.acquire(
        AcquireControl.Request(owner="vr", token=token, lease_s=2.0), AcquireControl.Response()
    )


def release(node, token):
    return node.release(
        ReleaseControl.Request(owner="vr", token=token), ReleaseControl.Response()
    ).released


def test_same_owner_instances(gateway):
    first = acquire(gateway).token
    assert first and acquire(gateway, first).token == first
    assert not acquire(gateway).granted and not release(gateway, "another")
    assert release(gateway, first)
    second = acquire(gateway).token
    assert second != first and not acquire(gateway, first).granted and not release(gateway, first)
    assert all(not pub.publish.called for pub in gateway.stops.values())


def test_expiry_holds_both_arms_before_regrant(gateway):
    first = acquire(gateway).token
    gateway.deadline = 0.0
    msg = JointState(
        name=[f"openarm_{s}_joint{i}" for s in SIDES for i in range(1, 8)],
        position=[float(i) / 100 for i in range(14)],
    )
    msg.header.stamp = gateway.get_clock().now().to_msg()
    gateway.observe(msg)
    second = acquire(gateway, first)
    assert second.granted and second.token != first
    for i, pub in enumerate(gateway.stops.values()):
        pub.publish.assert_called_once()
        hold = pub.publish.call_args.args[0]
        assert list(hold.points[0].positions) == list(msg.position[7 * i : 7 * i + 7])
    assert not release(gateway, first)


def test_missing_feedback_cancels_old_action_and_defers_transfer(gateway):
    first = acquire(gateway).token
    gateway.cancels = [Mock(), Mock()]
    gateway.deadline = 0.0
    assert not acquire(gateway, first).granted
    for c in gateway.cancels:
        request = c.call_async.call_args.args[0]
        assert request.goal_info.stamp.sec > 0 and not any(request.goal_info.goal_id.uuid)


@pytest.mark.parametrize("fault", ["stale", "missing", "nonfinite"])
def test_invalid_cached_feedback(gateway, fault):
    now = gateway.get_clock().now()
    msg = JointState(name=[f"openarm_{s}_joint{i}" for s in SIDES for i in range(1, 8)],
                     position=[0.0] * 14)
    if fault != "stale":
        msg.header.stamp = now.to_msg()
    if fault == "missing":
        msg.name.pop()
    if fault == "nonfinite":
        msg.position[4] = float("nan")
    assert measured_holds(msg, now) is None


def test_bringup_owns_both_arms_during_homing(gateway):
    request = AcquireControl.Request(owner="bringup", lease_s=1.0)
    first = gateway.acquire(request, AcquireControl.Response())
    assert first.granted and not acquire(gateway).granted
    request.token = first.token
    assert gateway.acquire(request, AcquireControl.Response()).token == first.token
    assert gateway.release(ReleaseControl.Request(owner="bringup", token=first.token),
                           ReleaseControl.Response()).released
    assert acquire(gateway).granted
