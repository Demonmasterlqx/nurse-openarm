from contextlib import ExitStack
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock
from xml.etree import ElementTree

from launch import LaunchContext
from launch.actions import OpaqueFunction
from launch.launch_description_sources import get_launch_description_from_python_launch_file
from launch.utilities import visit_all_entities_and_collect_futures
from launch_param_builder import load_xacro
from launch_ros.actions import Node
import pytest

from openarm_mit_bringup import openarm_mode, smoke_common

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "launch"))
from openarm_mit_common import launch_description

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))


@pytest.mark.parametrize("fake,plugin", [
    ("true", "mock_components/GenericSystem"), ("false", "openarm_hardware/OpenArmHW"),
])
def test_bringup_selects_seven_axes_per_side(fake, plugin):
    context = LaunchContext()
    context.launch_configurations["use_fake_hardware"] = fake
    nodes = Mock(return_value=[])
    for action in launch_description(nodes, "false").entities:
        action.execute(context)
    xacro, mappings, _ = nodes.call_args.args
    model = ElementTree.fromstring(load_xacro(xacro, mappings))
    assert len(model.findall("ros2_control")) == 2
    for side in ("left", "right"):
        control = model.find(f"ros2_control[@name='openarm_{side}_hardware_interface']")
        assert control.findtext("hardware/plugin") == plugin
        assert [joint.get("name") for joint in control.findall("joint")] == [
            f"openarm_{side}_joint{i}" for i in range(1, 8)
        ]
        if fake == "false":
            assert control.findtext("hardware/param[@name='hand']") == "false"


@pytest.mark.parametrize("camera", [None, "false"])
def test_bimanual_camera_switch(monkeypatch, camera):
    path = Path(__file__).resolve().parents[1] / "launch/openarm_mit.bimanual.launch.py"
    description = get_launch_description_from_python_launch_file(str(path))
    context = LaunchContext()
    context.launch_configurations["fusion_python"] = sys.executable
    if camera is not None:
        context.launch_configurations["camera"] = camera
    started = []
    monkeypatch.setattr(Node, "execute", lambda node, context: started.append(node.node_executable))
    visit_all_entities_and_collect_futures(description, context)
    sensors = {"head_camera", "thermal_camera", "thermal_fusion"}
    assert sensors.intersection(started) == (sensors if camera is None else set())
    assert "ros2_control_node" in started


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
    assert "home" not in context.launch_configurations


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


def test_homing_failure_cancels_submitted_goals(monkeypatch):
    import openarm_home

    node = Mock()
    required = [
        "joint_state_broadcaster",
        *(
            s + k
            for s in ("left", "right")
            for k in (
                "_mit_controller",
                "_joint_trajectory_controller",
            )
        ),
    ]
    controllers = [SimpleNamespace(name=name, state="active", is_chained=True) for name in required]
    monkeypatch.setattr(
        openarm_home, "wait", lambda _: SimpleNamespace(controller=controllers)
    )
    monkeypatch.setattr(openarm_home, "ActionClients", Mock())
    monkeypatch.setattr(openarm_home.rclpy, "create_node", Mock())
    switch = Mock()
    monkeypatch.setattr(openarm_home, "switch_mode", switch)
    move = Mock(side_effect=TimeoutError("Homing action result timed out"))
    monkeypatch.setattr(openarm_home, "move_home", move)
    controllers[-1].state = "inactive"
    with pytest.raises(RuntimeError, match="right_joint_trajectory_controller"):
        openarm_home.home(node, "gravity")
    move.assert_not_called()
    controllers[-1].state = "active"
    with pytest.raises(TimeoutError, match="Homing action result timed out"):
        openarm_home.home(node, "gravity")
    openarm_home.ActionClients.return_value.finish.assert_called_once_with()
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
        openarm_home.move_home(node, actions)
    actions.send_arm_goals.assert_not_called()


def test_home_waits_for_both_arms_after_tolerance_abort(monkeypatch):
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from openarm_mit_bringup.robot_model import JOINTS
    import openarm_home

    node, actions = Mock(), Mock()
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
    openarm_home.move_home(node, actions)
    right = actions.send_arm_goals.call_args.args[0][1].trajectory
    assert right.points[0].positions[1] == -0.136
    left_arm.poll.assert_called_once_with()
    assert right_arm.poll.call_count == 2


def test_homing_wait_stops_on_timeout(monkeypatch):
    import openarm_home

    ticket = Mock()
    ticket.poll.return_value = None
    clock = Mock()
    clock.monotonic.side_effect = [0.0, 0.0, 6.0]
    monkeypatch.setattr(openarm_home, "time", clock)
    with pytest.raises(TimeoutError):
        openarm_home.await_goals([ticket], 6.0)
    ticket.poll.assert_called_once_with()


def robot_description(plugin):
    hardware = ''.join(f'<ros2_control name="openarm_{side}_hardware_interface"><hardware><plugin>{plugin}'
                       '</plugin></hardware></ros2_control>' for side in ('left', 'right'))
    return {'robot_description': f'<robot>{hardware}</robot>'}


@pytest.mark.parametrize("real", [False, True])
def test_launch_configures_motion_controllers_without_homing(monkeypatch, real):
    import openarm_mit_common as common

    monkeypatch.setattr(common, "Node", lambda **kwargs: SimpleNamespace(**kwargs))
    monkeypatch.setattr(common, "RegisterEventHandler", lambda handler: handler)
    monkeypatch.setattr(common, "OnProcessExit", lambda target_action, on_exit: (target_action, on_exit))
    plugin = "openarm_hardware/OpenArmHW" if real else "mock_components/GenericSystem"
    follower = object()
    first, second, _, manager, *measurements, broadcaster = common.control_nodes(
        robot_description(plugin), "gravity", after_controllers=[follower])
    assert [n.executable for n in measurements] == (["measured_joint_states"] if real else [])
    context = SimpleNamespace(is_shutdown=False)
    ok = SimpleNamespace(returncode=0)
    assert broadcaster.arguments == ["joint_state_broadcaster", "-p", str(common.DESCRIPTION / "config/passive_wheels.yaml")]
    assert first[0] == broadcaster
    motion, ready = second
    assert first[1](ok, context) == [motion]
    assert ("--inactive" in motion.arguments) == real
    assert manager.parameters[-1]["left_mit_controller.node_options_args"][-1] == "initial_control_mode:=gravity"
    actions = ready(ok, context)
    assert actions[0] is follower
    assert [a.executable for a in actions[1:]] == (["drive_controllers"] if real else [])
    with pytest.raises(RuntimeError, match="spawner"):
        ready(SimpleNamespace(returncode=1), context)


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
    with pytest.raises(AssertionError, match='robot_state_publisher'):
        smoke_common.check_exits(before + crash + crash.replace('move_group', 'robot_state_publisher'), len(before), 0)


@pytest.mark.parametrize('outcome', ['late terminal', 'unconfirmed acceptance', 'unconfirmed terminal'])
def test_arm_admission_deadline_and_cleanup(monkeypatch, outcome):
    from concurrent.futures import Future
    from threading import Timer
    from time import monotonic_ns
    from rclpy.duration import Duration
    from rclpy.time import Time
    from openarm_mit_bringup import motion_clients

    def completed(value):
        f = Future()
        f.set_result(value)
        return f

    ctl = motion_clients.ActionClients.__new__(motion_clients.ActionClients)
    ctl.goals = []
    ctl.clock = Mock()
    ctl.clock.now.side_effect = lambda: Time(nanoseconds=monotonic_ns())
    canceled = SimpleNamespace(status=5)
    late, terminal = Future(), Future()
    left, right = Mock(accepted=True), Mock(accepted=True)
    left.get_result_async.return_value = Future()
    right.get_result_async.return_value = terminal
    left.cancel_goal_async.side_effect = lambda: left.get_result_async.return_value.set_result(canceled)
    ctl.arms = [Mock(), Mock()]
    ctl.arm_cancels = [Mock(), Mock()]
    ctl.arms[0].send_goal_async.return_value = completed(left)
    ctl.arms[1].send_goal_async.return_value = late
    with pytest.raises(TimeoutError):
        ctl.send_arm_goals([Mock(), Mock()], ctl.clock.now() + Duration(seconds=.35))

    def cancel_uuid(_):
        if outcome != 'unconfirmed acceptance':
            Timer(.02, lambda: late.set_result(right)).start()
        return completed(None)

    ctl.arm_cancels[1].call_async.side_effect = cancel_uuid
    if outcome == 'late terminal':
        right.cancel_goal_async.side_effect = lambda: Timer(.03, lambda: terminal.set_result(canceled)).start()
    wait = motion_clients.wait
    monkeypatch.setattr(motion_clients, 'wait', lambda f, timeout: wait(f, min(timeout, .18)))
    if outcome == 'late terminal':
        ctl.finish()
        assert terminal.done()
    else:
        with pytest.raises(TimeoutError):
            ctl.finish()
    left.cancel_goal_async.assert_called_once()
    goal_id = ctl.arm_cancels[1].call_async.call_args.args[0].goal_info.goal_id
    assert goal_id == ctl.arms[1].send_goal_async.call_args.kwargs['goal_uuid']
    if late.done():
        right.cancel_goal_async.assert_called_once()


def test_unanswered_arm_does_not_block_peer_cancel(monkeypatch):
    from concurrent.futures import Future
    from openarm_mit_bringup import motion_clients

    ctl = motion_clients.ActionClients.__new__(motion_clients.ActionClients)
    ctl.goals = []
    destinations = [Mock() for _ in range(2)]
    for cancel in destinations:
        action = Mock()
        action.send_goal_async.return_value = Future()
        ctl.submit(action, cancel, Mock())

    def timeout(_, seconds):
        assert all(cancel.call_async.called for cancel in destinations)
        raise TimeoutError('no acceptance')

    monkeypatch.setattr(motion_clients, 'wait', timeout)
    with pytest.raises(TimeoutError, match='no acceptance'):
        ctl.finish()
