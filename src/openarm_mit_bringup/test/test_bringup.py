from contextlib import ExitStack
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

from launch import LaunchContext
from launch.actions import OpaqueFunction
import pytest

from openarm_mit_bringup import openarm_mode, smoke_common

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "launch"))
from openarm_mit_common import launch_description

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))


def test_duplicate_can_parameter_fails_before_nodes():
    context = LaunchContext()
    nodes = Mock()
    actions = launch_description(nodes, "false").entities
    for action in actions:
        if isinstance(action, OpaqueFunction):
            context.launch_configurations.update(
                left_can_interface="same", right_can_interface="same"
            )
            with pytest.raises(ValueError, match="must differ"):
                action.execute(context)
        else:
            action.execute(context)
    nodes.assert_not_called()
    assert context.launch_configurations["feedback_timeout_action"] == "stop"
    assert context.launch_configurations["home"] == "true"


def test_generic_system_required(monkeypatch):
    monkeypatch.setattr(smoke_common, "service", Mock())
    components = [
        SimpleNamespace(plugin_name=p, state=SimpleNamespace(label="active"))
        for p in ("mock_components/GenericSystem", "openarm_hardware/OpenArmHW")
    ]
    monkeypatch.setattr(
        smoke_common, "result", Mock(return_value=SimpleNamespace(component=components))
    )
    with pytest.raises(RuntimeError, match="GenericSystem"):
        smoke_common.require_fake_hardware(Mock())


@pytest.mark.parametrize("right_available", [False, True])
def test_mode_preflight_and_partial_result(monkeypatch, right_available):
    node = Mock()
    clients = [Mock(), Mock()]
    node.create_client.side_effect = clients
    clients[1].wait_for_service.return_value = right_available
    clients[0].call_async.return_value.done.return_value = True
    clients[1].call_async.return_value.done.return_value = False
    clients[0].call_async.return_value.result.return_value = SimpleNamespace(
        success=True, message="accepted"
    )

    def subscribe(kind, topic, cb, qos):
        cb(SimpleNamespace(data="impedance"))
        if "left" in topic:

            def respond(request):
                cb(SimpleNamespace(data=request.mode))
                return clients[0].call_async.return_value

            clients[0].call_async.side_effect = respond

    node.create_subscription.side_effect = subscribe
    monkeypatch.setattr(openarm_mode, "spin_until", lambda node, condition: condition())
    chain = {
        f"{s}_mit_controller": SimpleNamespace(state="active")
        for s in ("left", "right")
    }
    with ExitStack() as resources, pytest.raises(RuntimeError) as exc:
        openarm_mode.set_control_law(node, "gravity", chain, resources)
    if right_available:
        assert "actual=gravity" in str(
            exc.value
        ) and "timeout (actual=impedance)" in str(exc.value)
    else:
        assert "right" in str(exc.value)
        for c in clients:
            c.call_async.assert_not_called()


@pytest.mark.parametrize("offset,seconds", [(0.0, 2.0), (-1.4, 7.5)])
def test_homing_trajectory_from_measured_pose(offset, seconds):
    import openarm_home
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    holds = {
        s: JointTrajectory(
            joint_names=[f"openarm_{s}_joint{i}" for i in range(1, 8)],
            points=[
                JointTrajectoryPoint(
                    positions=[offset if s == "right" else 0.0] * 7,
                    velocities=[0.0] * 7,
                    accelerations=[0.0] * 7,
                )
            ],
        )
        for s in ("left", "right")
    }
    goals, duration = openarm_home.home_goals(holds)
    assert duration == pytest.approx(seconds)
    for side, goal in zip(("left", "right"), goals):
        first, last = goal.trajectory.points
        assert list(first.positions) == [offset if side == "right" else 0.0] * 7
        assert (
            list(last.positions)
            == list(last.velocities)
            == list(last.accelerations)
            == [0.0] * 7
        )
        assert (
            last.time_from_start.sec + last.time_from_start.nanosec * 1e-9
            == pytest.approx(seconds)
        )


def test_homing_failure_releases_bringup_lease(monkeypatch):
    import openarm_home

    node, lease = Mock(), Mock()
    required = [
        "joint_state_broadcaster",
        *(
            s + k
            for s in ("left", "right")
            for k in (
                "_mit_controller",
                "_joint_trajectory_controller",
                "_gripper_controller",
            )
        ),
    ]
    controllers = [SimpleNamespace(name=name, state="active") for name in required]
    monkeypatch.setattr(
        openarm_home, "wait", lambda _: SimpleNamespace(controller=controllers)
    )
    monkeypatch.setattr(openarm_home, "ControlLease", Mock(return_value=lease))
    monkeypatch.setattr(openarm_home, "ActionClients", Mock())
    monkeypatch.setattr(openarm_home.rclpy, "create_node", Mock())
    switch = Mock()
    monkeypatch.setattr(openarm_home, "switch_mode", switch)
    move = Mock(side_effect=RuntimeError("right gripper stalled"))
    monkeypatch.setattr(openarm_home, "move_home", move)
    controllers[-1].state = "inactive"
    with pytest.raises(RuntimeError, match="right_gripper_controller"):
        openarm_home.home(node, "gravity")
    lease.acquire.assert_not_called()
    controllers[-1].state = "active"
    lease.acquire.return_value = SimpleNamespace(granted=False, current_owner="vr")
    with pytest.raises(RuntimeError, match="held by vr"):
        openarm_home.home(node, "gravity")
    move.assert_not_called()
    lease.release.assert_not_called()
    lease.acquire.return_value.granted = True
    with pytest.raises(RuntimeError, match="right gripper stalled"):
        openarm_home.home(node, "gravity")
    lease.release.assert_called_once()
    assert [c.args[1] for c in switch.call_args_list] == ["impedance"]


def test_homing_cleans_up_both_arms_on_stalled_gripper(monkeypatch):
    from concurrent.futures import Future
    from action_msgs.msg import GoalStatus
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    import openarm_home

    node, actions, lease = Mock(), Mock(), Mock()
    stamp = Time(seconds=1)
    node.get_clock.return_value.now.return_value = stamp
    msg = JointState(
        name=[f"openarm_{s}_joint{i}" for s in ("left", "right") for i in range(1, 8)],
        position=[0.1] * 14,
    )
    msg.header.stamp = stamp.to_msg()
    monkeypatch.setattr(
        openarm_home, "wait_for_message", lambda *args, **kwargs: (True, msg)
    )
    stalled = Future()
    stalled.set_result(
        SimpleNamespace(
            status=GoalStatus.STATUS_SUCCEEDED,
            result=SimpleNamespace(stalled=True, reached_goal=False),
        )
    )
    arms = [(Mock(), Future()), (Mock(), Future())]
    fingers = [(Mock(), stalled), (Mock(), Future())]
    actions.send_arm_goals.return_value = list(arms)
    actions.finger.side_effect = fingers
    with pytest.raises(RuntimeError, match="left gripper homing failed"):
        openarm_home.move_home(node, actions, lease)
    (to_cancel,) = actions.cancel_unfinished.call_args.args
    assert list(to_cancel) == arms + fingers


def test_launch_home_flag_orders_startup(monkeypatch):
    import openarm_mit_common as common

    monkeypatch.setattr(common, "Node", lambda **kwargs: SimpleNamespace(**kwargs))
    monkeypatch.setattr(common, "RegisterEventHandler", lambda handler: handler)
    monkeypatch.setattr(
        common, "OnProcessExit", lambda target_action, on_exit: (target_action, on_exit)
    )
    follower = object()
    context = SimpleNamespace(is_shutdown=False)
    direct = common.control_nodes(1, {}, "gravity", False, after_home=[follower])
    assert direct[-1] is follower
    assert (
        direct[2].parameters[-1]["left_mit_controller.node_options_args"][-1]
        == "initial_control_mode:=gravity"
    )
    staged = common.control_nodes(1, {}, "gravity", True, after_home=[follower])
    (spawner, activated), (home, homed) = staged[:2]
    assert spawner in staged and home not in staged and follower not in staged
    assert activated(SimpleNamespace(returncode=0), context) == [home]
    assert home.arguments == ["--control-mode", "gravity"]
    assert homed(SimpleNamespace(returncode=0), context) == [follower]
    for stage in (activated, homed):
        with pytest.raises(RuntimeError, match="Startup"):
            stage(SimpleNamespace(returncode=1), context)
