from contextlib import ExitStack
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, call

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
        assert not goal.path_tolerance and not goal.goal_tolerance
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


@pytest.mark.parametrize("cleanup_error", [TimeoutError, RuntimeError])
def test_homing_failure_releases_bringup_lease(monkeypatch, cleanup_error):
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
    move = Mock(side_effect=TimeoutError("Homing action result timed out"))
    monkeypatch.setattr(openarm_home, "move_home", move)
    controllers[-1].state = "inactive"
    with pytest.raises(RuntimeError, match="right_gripper_controller"):
        openarm_home.home(node, "gravity")
    lease.acquire_after_parking.assert_not_called()
    controllers[-1].state = "active"
    lease.acquire_after_parking.return_value = SimpleNamespace(granted=False, current_owner="vr")
    with pytest.raises(RuntimeError, match="held by vr"):
        openarm_home.home(node, "gravity")
    move.assert_not_called()
    lease.release.assert_not_called()
    openarm_home.ActionClients.return_value.finish.side_effect = cleanup_error("no release reply")
    lease.acquire_after_parking.return_value.granted = True
    with pytest.raises(TimeoutError, match="Homing action result timed out"):
        openarm_home.home(node, "gravity")
    openarm_home.ActionClients.return_value.finish.assert_called_once_with(lease)
    switch.assert_not_called()


def test_home_requires_positions_for_both_arms(monkeypatch):
    from openarm_mit_bringup.robot_model import JOINTS
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    import openarm_home

    node, actions = Mock(), Mock()
    node.get_clock.return_value.now.return_value = Time(seconds=1)
    sample = JointState(name=JOINTS[:-1], position=[0.0] * 13)
    sample.header.stamp.sec = 1
    monkeypatch.setattr(openarm_home, "wait_for_message", Mock(return_value=(True, sample)))
    monkeypatch.setattr(openarm_home, "switch_mode", Mock())
    with pytest.raises(ValueError, match="complete arm positions"):
        openarm_home.move_home(node, actions, Mock())
    actions.send_arm_goals.assert_not_called()


def test_home_continues_after_arm_tolerance_abort_and_gripper_stall(monkeypatch):
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory, GripperCommand
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from openarm_mit_bringup.robot_model import JOINTS
    import openarm_home

    node, actions, lease = Mock(), Mock(), Mock()
    node.get_clock.return_value.now.return_value = Time(seconds=1)
    start = JointState(name=JOINTS, position=[0.0] * 14)
    start.header.stamp.sec = 1
    start.position[JOINTS.index("openarm_right_joint2")] = -0.136
    monkeypatch.setattr(openarm_home, "wait_for_message", Mock(return_value=(True, start)))
    monkeypatch.setattr(openarm_home, "switch_mode", Mock())
    left_arm, right_arm = Mock(), Mock()
    actions.send_arm_goals.return_value = [left_arm, right_arm]
    left_arm.poll.return_value = SimpleNamespace(
        status=GoalStatus.STATUS_ABORTED,
        result=FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED),
    )
    right_arm.poll.side_effect = [None, left_arm.poll.return_value]
    left_gripper, right_gripper = Mock(), Mock()
    stalled = SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=GripperCommand.Result(stalled=True, reached_goal=False)
    )
    left_gripper.poll.side_effect = [None, stalled]
    right_gripper.poll.return_value = stalled

    def finger(index, target):
        if index == 0:
            assert right_arm.poll.call_count == 2
            return left_gripper
        assert left_gripper.poll.call_count == 2
        return right_gripper

    actions.finger.side_effect = finger
    openarm_home.move_home(node, actions, lease)
    right = actions.send_arm_goals.call_args.args[0][1].trajectory
    assert right.points[0].positions[1] == -0.136
    left_arm.poll.assert_called_once_with()
    assert actions.finger.call_args_list == [call(0, 0.0), call(1, 0.0)]
    right_gripper.poll.assert_called_once_with()


@pytest.mark.parametrize("owns_control, error", [(True, TimeoutError), (False, RuntimeError)])
def test_homing_wait_stops_on_timeout_or_lease_loss(monkeypatch, owns_control, error):
    import openarm_home

    ticket, lease = Mock(), Mock()
    ticket.poll.return_value = None
    lease.owns_control.side_effect = [True, owns_control]
    clock = Mock()
    clock.monotonic.side_effect = [0.0, 0.0, 6.0]
    monkeypatch.setattr(openarm_home, "time", clock)
    with pytest.raises(error):
        openarm_home.await_goals([ticket], lease, 6.0)
    ticket.poll.assert_called_once_with()


def robot_description(plugin):
    hardware = ''.join(f'<ros2_control name="openarm_{side}_hardware_interface"><hardware><plugin>{plugin}'
                       '</plugin></hardware></ros2_control>' for side in ('left', 'right'))
    return {'robot_description': f'<robot>{hardware}</robot>'}


def test_launch_home_flag_orders_startup(monkeypatch):
    import openarm_mit_common as common

    monkeypatch.setattr(common, "Node", lambda **kwargs: SimpleNamespace(**kwargs))
    monkeypatch.setattr(common, "RegisterEventHandler", lambda handler: handler)
    monkeypatch.setattr(
        common, "OnProcessExit", lambda target_action, on_exit: (target_action, on_exit)
    )
    follower = object()
    context = SimpleNamespace(is_shutdown=False)
    direct = common.control_nodes(1, robot_description("mock_components/GenericSystem"), "gravity", False, after_home=[follower])
    spawner, ready = direct[0]
    assert spawner in direct and "hardware_components_initial_state.inactive" not in direct[3].parameters[-1]
    assert ready(SimpleNamespace(returncode=0), context) == [follower]
    assert follower not in direct
    with pytest.raises(RuntimeError, match="activation"):
        ready(SimpleNamespace(returncode=1), context)
    assert (
        direct[3].parameters[-1]["left_mit_controller.node_options_args"][-1]
        == "initial_control_mode:=gravity"
    )
    staged = common.control_nodes(1, robot_description("mock_components/GenericSystem"), "gravity", True, after_home=[follower])
    (spawner, activated), (home, homed) = staged[:2]
    assert spawner in staged and home not in staged and follower not in staged
    assert activated(SimpleNamespace(returncode=0), context) == [home]
    assert home.arguments == ["--control-mode", "gravity"]
    assert homed(SimpleNamespace(returncode=0), context) == [follower]
    for stage in (activated, homed):
        with pytest.raises(RuntimeError, match="Startup"):
            stage(SimpleNamespace(returncode=1), context)


def test_smoke_refuses_existing_manager_before_launch(monkeypatch):
    node = Mock()
    node.get_node_names_and_namespaces.return_value = []
    node.get_service_names_and_types.return_value = [('/other/list_controllers', ['controller_manager_msgs/srv/ListControllers'])]
    monkeypatch.setattr(smoke_common, 'rclpy', Mock())
    smoke_common.rclpy.create_node.return_value = node
    launch = Mock()
    monkeypatch.setattr(smoke_common.subprocess, 'Popen', launch)
    monkeypatch.setattr(smoke_common.subprocess, 'run', Mock())
    monkeypatch.setattr(sys, 'argv', ['smoke', '--domain', '53'])
    with pytest.raises(RuntimeError, match='already present'):
        smoke_common.run_smoke('test', 53, '', Mock())
    launch.assert_not_called()


def test_move_group_shutdown_exception_is_narrow():
    before = '[INFO] [move_group-1]: process started with pid [123]\n'
    crash = '[ERROR] [move_group-1]: process has died [pid 123, exit code -11, cmd ...]\n'
    smoke_common.check_exits(before + crash, len(before), 0)
    with pytest.raises(AssertionError, match='move_group'):
        smoke_common.check_exits(before + crash, len(before + crash), 0)
    with pytest.raises(AssertionError, match='command_gateway'):
        smoke_common.check_exits(before + crash + crash.replace('move_group', 'command_gateway'), len(before), 0)


def test_mode_refuses_to_switch_when_vr_owns(monkeypatch):
    node = Mock()
    lease = Mock()
    lease.acquire_after_parking.return_value = SimpleNamespace(granted=False, current_owner='vr')
    monkeypatch.setattr(openarm_mode, 'ControlLease', Mock(return_value=lease))
    monkeypatch.setattr(openarm_mode.rclpy, 'create_node', Mock())
    monkeypatch.setattr(openarm_mode, 'SingleThreadedExecutor', Mock())
    services = Mock()
    monkeypatch.setattr(openarm_mode, 'service_caller', services)
    with pytest.raises(RuntimeError, match='vr'):
        openarm_mode.switch_mode(node, 'teleop')
    services.assert_not_called()
    lease.release.assert_not_called()


def test_lost_acquire_reply_is_removed(monkeypatch):
    from openarm_mit_bringup import motion_clients
    node = Mock()
    lease = motion_clients.ControlLease(node, 'bringup')
    future = lease.acquire_client.call_async.return_value
    monkeypatch.setattr(motion_clients, 'wait', Mock(side_effect=TimeoutError()))
    with pytest.raises(TimeoutError):
        lease.acquire()
    lease.acquire_client.remove_pending_request.assert_called_once_with(future)
    assert not lease.owns_control()


@pytest.mark.parametrize('home', ['true', 'false'])
def test_vr_is_a_controller_ready_follower(home):
    from launch.actions import IncludeLaunchDescription
    from openarm_mit_common import launch_description
    context = LaunchContext()
    nodes = Mock(return_value=[])
    actions = launch_description(nodes, 'false').entities
    for action in actions:
        if isinstance(action, OpaqueFunction):
            context.launch_configurations['home'] = home
            assert action.execute(context) == []
        else:
            action.execute(context)
    deferred = nodes.call_args.kwargs['after_home']
    assert len(deferred) == 1 and isinstance(deferred[0], IncludeLaunchDescription)
    assert nodes.call_args.kwargs['home'] == (home == 'true')


@pytest.mark.parametrize('home_enabled', [False, True])
def test_hardware_activation_gates_spawner(monkeypatch, home_enabled):
    import openarm_mit_common as common

    monkeypatch.setattr(common, 'Node', lambda **kwargs: SimpleNamespace(**kwargs))
    monkeypatch.setattr(common, 'RegisterEventHandler', lambda handler: handler)
    monkeypatch.setattr(common, 'OnProcessExit', lambda target_action, on_exit: (target_action, on_exit))
    follower = object()
    nodes = common.control_nodes(1, robot_description('openarm_hardware/OpenArmHW'), 'impedance', home_enabled, after_home=[follower])
    (activation, hardware_ready), (spawner, controllers_ready) = nodes[:2]
    manager = next(n for n in nodes if getattr(n, 'executable', None) == 'ros2_control_node')
    assert manager.parameters[-1]['hardware_components_initial_state.inactive'] == activation.arguments == [
        'openarm_left_hardware_interface', 'openarm_right_hardware_interface']
    assert activation.executable == 'activate_hardware' and activation in nodes and spawner not in nodes
    ctx = SimpleNamespace(is_shutdown=False)
    ok = SimpleNamespace(returncode=0)
    assert hardware_ready(ok, ctx) == [spawner]
    with pytest.raises(RuntimeError, match='hardware activation'):
        hardware_ready(SimpleNamespace(returncode=1), ctx)
    if home_enabled:
        home, homed = nodes[2]
        assert controllers_ready(ok, ctx) == [home] and homed(ok, ctx) == [follower]
    else:
        assert controllers_ready(ok, ctx) == [follower]


@pytest.mark.parametrize('missing', [False, True])
def test_hardware_retries_only_inactive_side(monkeypatch, missing):
    from concurrent.futures import Future
    from lifecycle_msgs.msg import State
    import activate_hardware as hw

    node = Mock()
    clock = [10.]
    monkeypatch.setattr(hw, 'time', SimpleNamespace(monotonic=lambda: clock[0],
        sleep=lambda dt: clock.__setitem__(0, clock[0] + dt)))
    components = ['left', 'right']
    inactive = [SimpleNamespace(name=n, state=State(id=State.PRIMARY_STATE_INACTIVE)) for n in components]
    monkeypatch.setattr(hw.rclpy, 'spin_once', lambda *a, **kw:
                        node.create_subscription.call_args.args[2](SimpleNamespace(hardware_components=inactive)))
    monkeypatch.setattr(hw.rclpy, 'spin_until_future_complete', lambda *_a, **_kw: None)
    attempts = []
    def request(req):
        attempts.append(req.name)
        assert req.target_state.id == State.PRIMARY_STATE_ACTIVE
        ready = req.name == components[0] or (not missing and attempts.count(req.name) == 2)
        f = Future()
        f.set_result(SimpleNamespace(ok=ready, state=State(id=State.PRIMARY_STATE_ACTIVE if ready else State.PRIMARY_STATE_INACTIVE)))
        return f
    node.create_client.return_value.call_async.side_effect = request
    if missing:
        with pytest.raises(TimeoutError, match=components[1]):
            hw.activate(node, components)
        assert clock[0] == pytest.approx(12.)
    else:
        hw.activate(node, components)
        assert attempts.count(components[1]) == 2
    assert attempts.count(components[0]) == 1


def test_parking_refusal_waits_for_idle_and_retries_once():
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event
    from openarm_control_msgs.msg import ControlOwner
    from openarm_control_msgs.srv import AcquireControl
    from openarm_mit_bringup.motion_clients import ControlLease

    lease = ControlLease(Mock(), 'care_motion')
    waiting = Event()
    wait_for = lease.changed.wait_for
    def observe_wait(predicate, timeout):
        if not predicate():
            waiting.set()
        return wait_for(predicate, timeout)
    lease.changed.wait_for = observe_wait

    def acquire():
        if lease.observed is None:
            lease.observe(ControlOwner(parking=True))
            return AcquireControl.Response()
        assert not lease.observed.parking
        return AcquireControl.Response(granted=True, token='second')
    lease.acquire = Mock(side_effect=acquire)
    with ThreadPoolExecutor(max_workers=1) as executor:
        result = executor.submit(lease.acquire_after_parking)
        assert waiting.wait(1.)
        assert not result.done() and lease.acquire.call_count == 1
        lease.observe(ControlOwner())
        assert result.result(timeout=1.).granted and lease.acquire.call_count == 2


@pytest.mark.parametrize('parking_ended', [False, True])
def test_empty_denial_retries_only_after_observed_parking(parking_ended):
    from openarm_control_msgs.msg import ControlOwner
    from openarm_control_msgs.srv import AcquireControl
    from openarm_mit_bringup.motion_clients import ControlLease

    lease = ControlLease(Mock(), 'care_motion')
    replies = iter([False, True])
    def acquire():
        granted = next(replies)
        if not granted:
            if parking_ended:
                lease.observe(ControlOwner(parking=True))
            lease.observe(ControlOwner())
        return AcquireControl.Response(granted=granted)
    lease.acquire = Mock(side_effect=acquire)
    assert lease.acquire_after_parking().granted == parking_ended
    assert lease.acquire.call_count == (2 if parking_ended else 1)
