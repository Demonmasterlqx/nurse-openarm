import numpy as np
import pytest

from openarm_care_motions.design import REST, design, frame
from openarm_care_motions.model import Model
from openarm_care_motions.motions import NAMES, load
from openarm_care_motions.motion_io import finger_events
from openarm_care_motions.safety import SafetyCheck
from openarm_care_motions.trajectory import ACTION_PROFILES, LIMITS, MIRROR, OPEN, SIDES, generate


@pytest.fixture(scope="module")
def model():
    return Model()


@pytest.fixture(scope="module")
def check(model):
    return SafetyCheck(model)


@pytest.mark.parametrize("name", NAMES)
def test_complete_motion(name, model, check):
    frames = load(name, model)
    for f in (frames[0], frames[-1]):
        np.testing.assert_array_equal(f["right"], REST)
        np.testing.assert_array_equal(f["left"], REST * MIRROR)
    path = generate(frames)
    q, v, a = path.sample(path.times)
    stopped = [f["stop"] for f in frames]
    np.testing.assert_allclose(v[stopped], 0, atol=1e-12)
    np.testing.assert_allclose(a[stopped], 0, atol=1e-12)
    profile = ACTION_PROFILES[name]
    print(name, profile, LIMITS[profile], check.validate(path, name))
    labels = np.array([f["label"] for f in frames])
    if name == "hug":
        welcome, embrace, hold = [
            path.times[labels == label].item() for label in ("welcome", "embrace", "hold")
        ]
        assert embrace - welcome >= 3
        assert hold - embrace == pytest.approx(3)
    if name == "salute":
        elbow = "openarm_right_link4"
        x, y, _ = model.fk(q[labels == "hold"], [elbow])[elbow][0, :3, 3]
        assert x > 0 and y < -0.1525
    if name == "wave":
        assert np.all(abs(v[labels == "center", 10]) > 0.1)
        assert np.all(abs(a[np.isin(labels, ["in", "out"]) & ~np.array(stopped), 10]) > 0.1)
        assert np.allclose(q[:, :7], q[:, 7:14] * MIRROR)
        assert sum(labels == "in") == 3
        frequency = 1 / np.diff(path.times[labels == "in"])
        assert np.all((frequency >= 0.7) & (frequency <= 1))
        for side in SIDES:
            tip = f"openarm_{side}_hand_tcp"
            y = model.fk(q, [tip])[tip][:, 1, 3]
            center = y[labels == "center"][0]
            offsets = y[np.isin(labels, ["in", "out"])] - center
            print(tip, "lateral excursion (m)", offsets.min(), offsets.max())
            assert offsets.min() <= -0.10 and offsets.max() >= 0.10


def test_reproduce_checked_in_data(model):
    assert design(model) == {name: load(name, model) for name in NAMES if name != "overstep"}


@pytest.mark.parametrize(
    "name,options",
    [
        ("handover", dict(side="left", reach=0.47, height=0.68)),
        ("salute", dict(side="left")),
        ("overstep", dict(side="left")),
        ("wave", dict(amplitude=0.35, cycles=8)),
    ],
)
def test_motion_parameters(name, options, model, check):
    frames = load(name, model, **options)
    path = generate(frames)
    check.validate(path, name)
    q = path.spline(path.times)
    if name in ("handover", "salute"):
        assert np.allclose(q[:, 7:14], REST)
    if name == "handover":
        tip = "openarm_left_hand_tcp"
        ps = model.fk(q, [tip])[tip]
        np.testing.assert_allclose(
            ps[3:5, :3, 3], [[0.37, 0.115, 0.68], [0.47, 0.115, 0.68]], atol=0.001
        )
        np.testing.assert_allclose(ps[4, :3, 2], [1, 0, 0], atol=0.001)
        wait = next(f["time"] for f in frames if f["label"] == "wait")
        release = next(f["time"] for f in frames if f["label"] == "release")
        events = [(t, v) for t, v in finger_events(path) if wait < t <= release]
        assert len(events) == 15 and events[-1][1] == [(0, OPEN)]
        assert np.all(np.diff([v[0][1] for _, v in events]) > 0)
    if name == "wave":
        swing = q[[f["label"] in ("in", "out") for f in frames], 10]
        assert len(swing) == 2 * options["cycles"]
        assert np.ptp(swing) == pytest.approx(2 * options["amplitude"])


@pytest.mark.parametrize("side", SIDES)
def test_overstep_shape(side, model):
    frames = load("overstep", model, side=side)
    path = generate(frames)
    times = {f["label"]: f["time"] for f in frames}
    assert path.times[-1] <= 14
    assert times["hold_over"] - times["over"] == pytest.approx(2)

    grid = path.grid()  # Includes every keyframe and the 20 ms samples.
    q = path.spline(grid)
    flat_side = "left" if side == "right" else "right"
    tips = [f"openarm_{s}_hand_tcp" for s in (flat_side, side)]
    flat, upright = model.fk(q, tips).values()
    # At the two symmetric rest frames the TCPs have equal X.
    assert np.all(upright[1:-1, 0, 3] < flat[1:-1, 0, 3])
    under, over = np.searchsorted(grid, [times["under"], times["over"]])
    assert flat[under, 2, 3] - upright[under, 2, 3] >= 0.06
    assert upright[over, 2, 3] - flat[over, 2, 3] >= 0.06
    hold_end = np.searchsorted(grid, times["hold_over"])
    assert np.allclose(q[over : hold_end + 1], q[over])
    push = upright[under : over + 1]
    assert np.all(push[:, 2, 2] >= np.cos(np.deg2rad(10)))
    assert np.all(push[:, 0, 0] >= np.cos(np.deg2rad(20)))
    assert np.linalg.norm(push[:, :2, 3] - push[0, :2, 3], axis=1).max() <= 0.03

    grippers = [OPEN, 0] if side == "left" else [0, OPEN]
    for f in frames:
        assert f["grippers"] == ([OPEN, OPEN] if f["label"] == "rest" else grippers)


def test_entry_and_speed_scale(model, check):
    frames = load("hug", model)
    start = np.r_[frames[2]["left"], frames[2]["right"], OPEN, OPEN]
    fast = generate(frames, current=start)
    assert fast.times[1] > 2
    check.validate(fast, "hug", entry=True)
    assert generate(frames, current=np.zeros(16)).times[1] == 2
    slow = generate(frames, 0.5, start)
    t = fast.grid()
    for order, (u, v) in enumerate(zip(fast.sample(t), slow.sample(2 * t))):
        np.testing.assert_allclose(u, v * 2**order, atol=1e-10)
    with pytest.raises(ValueError, match="speed_scale"):
        generate(frames, 1.1)


def test_crossed_forearms_collide(check):
    q = [0.5, 0, -1.0, 1.8, 0, 0, 0]
    path = generate([frame("crossed", t, q) for t in (0, 1)])
    with pytest.raises(ValueError, match="collision.*openarm_left_.*openarm_right_"):
        check.validate(path, "wave")


def test_unreachable_offer(model):
    with pytest.raises(ValueError, match="unreachable"):
        load("handover", model, reach=1.0)


def test_mirror_fk(model):
    q = np.array([0.4, 0.7, -0.3, 1.4, 0.5, -0.25, 0.6])
    names = [f"openarm_{s}_hand_tcp" for s in SIDES]
    left, right = model.fk(np.r_[q * MIRROR, q, OPEN, OPEN], names).values()
    reflect = np.diag([1, -1, 1, 1])
    np.testing.assert_allclose(left[0], reflect @ right[0] @ reflect, atol=1e-10)


@pytest.mark.parametrize("name", NAMES)
def test_plan_and_controlled_stop(name, model, check):
    from openarm_care_motions.executor import plan, stop_segment

    path = plan(model, check, name, "right", 1.0, np.r_[MIRROR * REST, REST, OPEN, OPEN], {}).path
    profile = ACTION_PROFILES[name]
    for t in np.linspace(path.times[1], path.times[-1], 25):
        stop = stop_segment(path, t, profile)
        for start, original in zip(stop.sample(0), path.sample(t)):
            np.testing.assert_allclose(start[:14], original[:14], atol=1e-10)
        duration = stop.times[-1]
        assert duration >= 0.3 and duration / 0.05 == pytest.approx(round(duration / 0.05))
        _, v, a = stop.sample(duration)
        np.testing.assert_allclose([v, a], 0, atol=1e-10)
        q, _, acc = stop.sample(np.linspace(0, duration, 501))
        assert abs(acc[:, :14]).max() <= LIMITS[profile].acceleration
        assert np.allclose(q[:, 14:], path.spline(t)[14:])


def completed(value):
    from concurrent.futures import Future

    f = Future()
    f.set_result(value)
    return f


@pytest.mark.parametrize(
    "condition,expected",
    [
        ("incomplete", "missing"),
        ("old", "stale"),
        ("moving", "moving"),
        ("moving_finger", "finger is moving"),
        ("changed", "segment start"),
        ("gravity", "impedance"),
        ("cancel", "canceled"),
    ],
)
def test_playback_preconditions(condition, expected, model, check):
    from threading import Event
    from unittest.mock import Mock
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from openarm_control_msgs.action import ExecuteCareMotion
    from openarm_care_motions.executor import CareMotionExecutor
    from openarm_care_motions.motion_io import Controllers
    from openarm_care_motions.trajectory import JOINTS, FINGERS

    motion = CareMotionExecutor.__new__(CareMotionExecutor)
    motion.model, motion.checker = model, check
    ctl = motion.controllers = Controllers.__new__(Controllers)
    ctl.modes = dict.fromkeys(SIDES, "impedance")
    ctl.send_arms = Mock()
    ctl.clock = Mock()
    ctl.clock.now.return_value = Time(seconds=1)
    msg = JointState(name=JOINTS + FINGERS, position=[0.0] * 16, velocity=[0.0] * 16)
    msg.header.stamp = ctl.clock.now().to_msg()
    cancel = Event()
    if condition == "gravity":
        ctl.modes["right"] = "gravity"
    if condition == "incomplete":
        msg.name.pop()
    if condition == "old":
        msg.header.stamp.sec = 0
    if condition == "moving":
        msg.velocity[2] = 0.06
    if condition == "moving_finger":
        msg.velocity[15] = 0.001
    if condition == "cancel":
        cancel.set()  # cancellation during acquisition, before run() starts
    ctl.node = Mock()

    def receive(kind, topic, callback, qos):
        if condition == "changed" and ctl.node.create_subscription.call_count == 2:
            msg.position[1] = 0.02
        callback(msg)
        return Mock()

    ctl.node.create_subscription.side_effect = receive
    code, message = motion.run(
        "salute", "right", 1.0, {}, lambda _: None, cancel.is_set, lambda: True
    )
    assert code != ExecuteCareMotion.Result.SUCCESS and expected in message
    ctl.send_arms.assert_not_called()


@pytest.mark.parametrize("outcome", ["late terminal", "unconfirmed acceptance", "unconfirmed terminal"])
def test_arm_admission_deadline_and_cleanup(model, monkeypatch, outcome):
    from concurrent.futures import Future
    from unittest.mock import Mock
    from threading import Timer
    import time
    from rclpy.duration import Duration
    from rclpy.time import Time
    from openarm_mit_bringup import motion_clients
    from openarm_care_motions.motion_io import Controllers

    path = generate(load("salute", model))
    ctl = Controllers.__new__(Controllers)
    ctl.goals = []
    ctl.clock = Mock()
    ctl.clock.now.side_effect = lambda: Time(nanoseconds=time.monotonic_ns())
    from types import SimpleNamespace
    canceled_result = SimpleNamespace(status=5)
    late, terminal = Future(), Future()
    left, right = Mock(accepted=True), Mock(accepted=True)
    left.get_result_async.return_value = Future()
    right.get_result_async.return_value = terminal
    left.cancel_goal_async.side_effect = lambda: left.get_result_async.return_value.set_result(canceled_result)
    ctl.arms = [Mock(), Mock()]
    ctl.arm_cancels = [Mock(), Mock()]
    ctl.arms[0].send_goal_async.return_value = completed(left)
    ctl.arms[1].send_goal_async.return_value = late
    start = ctl.clock.now() + Duration(seconds=0.35)
    with pytest.raises(TimeoutError):
        ctl.send_arms(path, start, lambda: True)
    # First UUID cancel sees UNKNOWN. Deliver acceptance only after that service call.
    def cancel_uuid(_):
        if outcome != "unconfirmed acceptance":
            Timer(.02, lambda: late.set_result(right)).start()
        return completed(None)
    ctl.arm_cancels[1].call_async.side_effect = cancel_uuid
    if outcome == 'late terminal':
        right.cancel_goal_async.side_effect = lambda: Timer(.03, lambda: terminal.set_result(canceled_result)).start()
    wait = motion_clients.wait
    monkeypatch.setattr(motion_clients, 'wait', lambda f, timeout: wait(f, min(timeout, .18)))
    lease = Mock()
    lease.release.side_effect = lambda: terminal.done()
    assert ctl.finish(lease) == (outcome == 'late terminal')
    assert lease.release.called == (outcome == 'late terminal')
    assert lease.abandon.called == (outcome != 'late terminal')
    left.cancel_goal_async.assert_called_once()
    canceled = ctl.arm_cancels[1].call_async.call_args.args[0].goal_info.goal_id
    assert canceled == ctl.arms[1].send_goal_async.call_args.kwargs['goal_uuid']
    if late.done():
        right.cancel_goal_async.assert_called_once()


def ticket(reply):
    from unittest.mock import Mock
    t = Mock()
    t.poll.return_value = reply
    t.terminal.return_value = reply is not None
    return t


@pytest.mark.parametrize("fault,segments", [("missed_offer", 1), ("stalled", 2), ("closed", 2), ("object", 3)])
def test_handover_release_gates_withdrawal(fault, segments, model, check):
    from threading import Event
    from unittest.mock import Mock
    from types import SimpleNamespace
    from action_msgs.msg import GoalStatus
    from rclpy.time import Time
    from openarm_control_msgs.action import ExecuteCareMotion
    from openarm_care_motions.executor import CareMotionExecutor

    motion = CareMotionExecutor.__new__(CareMotionExecutor)
    motion.model, motion.checker = model, check
    motion.node = Mock()
    ctl = motion.controllers = Mock()
    q = np.zeros(16)
    ctl.current_positions.side_effect = lambda **_: q.copy()
    stamp_ns = 0

    def now():
        nonlocal stamp_ns
        stamp_ns += 1_000_000_000
        return Time(nanoseconds=stamp_ns)

    motion.node.get_clock.return_value.now.side_effect = now

    def send(path, start, owns_control):
        q[:] = path.spline(path.times[-1])
        if fault == "missed_offer":
            q[8] += 0.1
        if fault == "object" and ctl.send_arms.call_count == 1:
            q[15] = .018
        if fault == "closed":
            q[15] = 0.0
        result = completed(
            SimpleNamespace(
                status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(error_code=0)
            )
        )
        return [ticket(result.result()) for _ in SIDES]

    ctl.send_arms.side_effect = send

    opening = []
    def finger(i, target):
        if ctl.send_arms.call_count == 2 and i == 1:
            opening.append(target)
        stalled = fault == "stalled" and ctl.send_arms.call_count == 2
        return ticket(
            SimpleNamespace(
                status=GoalStatus.STATUS_SUCCEEDED,
                result=SimpleNamespace(reached_goal=not stalled, stalled=stalled, position=0.012),
            )
        )

    ctl.finger.side_effect = finger
    code, _ = motion.run("handover", "right", 0.8, {}, lambda _: None, Event().is_set, lambda: True)
    if fault == "object":
        assert len(opening) > 1 and min(opening) >= .018 and opening[-1] == OPEN
        assert np.all(np.diff(opening) >= 0) and code == ExecuteCareMotion.Result.SUCCESS
        return
    assert code in (
        ExecuteCareMotion.Result.SAFETY_CHECK_FAILED,
        ExecuteCareMotion.Result.CONTROLLER_FAILED,
    )
    assert ctl.send_arms.call_count == segments
    if fault == "stalled":
        assert ctl.finger.call_args.args == (1, 0.012)
    if fault == "missed_offer":
        assert not any(c.args[0] == 1 and c.args[1] > 0.003 for c in ctl.finger.call_args_list)


def test_motion_terminal_result_survives_release_timeout(monkeypatch):
    from threading import RLock
    from unittest.mock import Mock
    from openarm_care_motions import action_server
    from openarm_control_msgs.action import ExecuteCareMotion
    from openarm_control_msgs.msg import MotionManagerState
    from openarm_control_msgs.srv import AcquireControl

    server = action_server.MotionServer.__new__(action_server.MotionServer)
    server.active = None
    server.lock, server.state = RLock(), MotionManagerState(state="idle")
    server.get_logger = Mock()
    states = []
    server.publish = lambda: states.append((server.state.state, server.active))
    server.get_parameters_by_prefix = Mock(return_value={})
    from openarm_mit_bringup import motion_clients

    server.motion = Mock()
    server.lease = motion_clients.ControlLease(Mock(), "care_motion")
    server.lease.request = Mock(
        return_value=completed(AcquireControl.Response(granted=True, token="lease"))
    )
    server.motion.controllers.finish.side_effect = lambda lease: lease.release()
    server.motion.run.return_value = (ExecuteCareMotion.Result.SUCCESS, "")
    handle = Mock(
        is_cancel_requested=False,
        request=ExecuteCareMotion.Goal(motion_name="hug", speed_scale=1.0),
    )

    def wait(f, _):
        if f is server.lease.release_client.call_async.return_value:
            assert states[-1] == ("executing", handle)
            raise TimeoutError("no release reply")
        return f.result()

    monkeypatch.setattr(motion_clients, "wait", wait)
    outcome = server.execute(handle)
    assert outcome.success and outcome.error_code == 0
    assert states[-1] == ("idle", None)
    assert server.lease.release_client.call_async.call_args.args[0].token == "lease"
    handle.succeed.assert_called_once()


def test_cancel_with_active_finger(model):
    from threading import Event
    from types import SimpleNamespace
    from unittest.mock import Mock
    from action_msgs.msg import GoalStatus
    from rclpy.time import Time
    from openarm_care_motions.executor import CareMotionExecutor, Plan

    motion = CareMotionExecutor.__new__(CareMotionExecutor)
    motion.controllers = ctl = Mock()
    motion.node = Mock()
    path = generate(load("salute", model), current=np.zeros(16))
    stamp = 0

    def now():
        nonlocal stamp
        stamp += 800_000_000
        return Time(nanoseconds=stamp)

    motion.node.get_clock.return_value.now.side_effect = now
    cancel = Event()
    handles = []

    def finger(i, target):
        pending = ticket(None)  # acceptance has not arrived when cancel is requested
        handles.append(pending)
        cancel.set()
        return pending

    ctl.finger.side_effect = finger
    result = completed(
        SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(error_code=0))
    )
    ctl.send_arms.return_value = [ticket(result.result()) for _ in SIDES]
    assert motion._play(
        path,
        Plan("salute", path, (("approach", 0, len(path.times) - 1),)),
        "approach",
        0.0,
        Time(),
        Time(),
        lambda _: None,
        cancel.is_set,
        lambda: True,
    )
    assert handles and all(h.cancel.called for h in handles)


def test_player_reports_manager_refusal(monkeypatch):
    from unittest.mock import Mock
    from openarm_care_motions import player
    from openarm_control_msgs.action import ExecuteCareMotion
    from types import SimpleNamespace

    node, action, handle = Mock(), Mock(), Mock(accepted=True)
    client = Mock(return_value=action)
    monkeypatch.setattr(player, "client", client)
    monkeypatch.setattr(player.rclpy, "spin_until_future_complete", Mock())
    action.send_goal_async.return_value = completed(handle)
    reply = ExecuteCareMotion.Result(
        success=False, error_code=ExecuteCareMotion.Result.NOT_OWNER, message="held by vr"
    )
    handle.get_result_async.return_value = completed(SimpleNamespace(result=reply))
    with pytest.raises(RuntimeError, match="held by vr"):
        player.play(node, "salute", 0.5, "left")
    client.assert_called_once_with(node, ExecuteCareMotion, "/openarm/execute_care_motion")
    (goal,) = action.send_goal_async.call_args.args
    assert (goal.motion_name, goal.side, goal.speed_scale) == ("salute", "left", 0.5)


def test_smoke_refuses_real_hardware_before_play(monkeypatch):
    from importlib.util import module_from_spec, spec_from_file_location
    from pathlib import Path
    from unittest.mock import Mock

    spec = spec_from_file_location(
        "care_smoke", Path(__file__).resolve().parents[1] / "scripts/smoke_motion.py"
    )
    smoke = module_from_spec(spec)
    spec.loader.exec_module(smoke)
    monkeypatch.setattr(smoke, "rclpy", Mock())
    monkeypatch.setattr(smoke, "arguments", Mock())
    monkeypatch.setattr(
        smoke, "require_fake_hardware", Mock(side_effect=RuntimeError("expected GenericSystem"))
    )
    play = Mock()
    monkeypatch.setattr(smoke, "play", play)
    with pytest.raises(RuntimeError, match="GenericSystem"):
        smoke.main()
    play.assert_not_called()


def test_wave_rejected_before_unstoppable_cancel():
    from openarm_care_motions.executor import plan
    # The nominal wave fits; stopping from its fastest swing overruns a +-45 deg wrist.
    narrow = Model()
    narrow.bounds[[5, 12]] = [-np.pi / 4, np.pi / 4]
    with pytest.raises(ValueError, match='cancel stop exceeds joint clearance'):
        plan(narrow, SafetyCheck(narrow), 'wave', '', 1.0, np.zeros(16), {'amplitude': .45, 'cycles': 3})


def test_online_collision_geometry_overrides_offline_model(monkeypatch, model):
    from copy import deepcopy
    from types import SimpleNamespace
    from unittest.mock import Mock
    from xml.etree import ElementTree as ET
    from openarm_mit_bringup import robot_model
    from openarm_care_motions import executor, motion_io
    from scipy.spatial.transform import Rotation
    root = deepcopy(model.root)
    links = ['openarm_body_link0', 'openarm_right_hand']
    poses = model.fk(np.zeros(16), links)
    box = deepcopy(root.find(f"link[@name='{links[0]}']/collision"))
    local = np.linalg.inv(poses[links[1]][0]) @ poses[links[0]][0] @ robot_model.origin(box.find('origin'))
    box.find('origin').set('xyz', ' '.join(map(str, local[:3, 3])))
    box.find('origin').set('rpy', ' '.join(map(str, Rotation.from_matrix(local[:3,:3]).as_euler('xyz'))))
    root.find(f"link[@name='{links[1]}']").append(box)
    monkeypatch.setattr(robot_model, 'wait_for_message', lambda *a, **k: (True, SimpleNamespace(data=ET.tostring(root))))
    monkeypatch.setattr(motion_io, 'Controllers', Mock())
    motion = executor.CareMotionExecutor(Mock())
    with pytest.raises(ValueError, match='collision'):
        motion.checker.check_collisions(np.zeros((1, 16)), [0])


def test_player_tracks_late_acceptance_through_cancel(monkeypatch):
    from concurrent.futures import Future
    from unittest.mock import Mock
    from openarm_care_motions import player
    action, node, handle = Mock(), Mock(), Mock(accepted=True)
    request, terminal = Future(), Future()
    action.send_goal_async.return_value = request
    handle.get_result_async.return_value = terminal
    monkeypatch.setattr(player, 'client', lambda *args: action)
    def spin(_, future, timeout_sec=None):
        if future is request and timeout_sec is None:
            node.create_client.return_value.call_async.assert_called_once()
            request.set_result(handle)
        if future is terminal:
            handle.cancel_goal_async.assert_called_once()
            terminal.set_result(None)
    monkeypatch.setattr(player.rclpy, 'spin_until_future_complete', spin)
    with pytest.raises(TimeoutError, match='acceptance'):
        player.play(node, 'salute', 1., 'right')
    assert terminal.done()


def test_unanswered_fingers_do_not_block_four_way_cancel(monkeypatch):
    from concurrent.futures import Future
    from unittest.mock import Mock
    from openarm_mit_bringup import motion_clients
    ctl = motion_clients.ActionClients.__new__(motion_clients.ActionClients)
    ctl.goals = []
    destinations = [Mock() for _ in range(4)]
    for cancel in destinations:
        action = Mock()
        action.send_goal_async.return_value = Future()
        ctl.submit(action, cancel, Mock())
    def timeout(_, seconds):
        assert all(cancel.call_async.called for cancel in destinations)
        raise TimeoutError('no acceptance')
    monkeypatch.setattr(motion_clients, 'wait', timeout)
    lease = Mock()
    assert not ctl.finish(lease)
    lease.abandon.assert_called_once()
    lease.release.assert_not_called()


@pytest.mark.parametrize('owner, expected', [('vr', 'NOT_OWNER'), ('', 'BUSY')])
def test_lease_refusal_distinguishes_owner_and_reservation(owner, expected):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from openarm_care_motions.action_server import MotionServer, Result

    server = Mock()
    server.lease.acquire_after_parking.return_value = SimpleNamespace(granted=False, current_owner=owner)
    request = SimpleNamespace(motion_name='salute', side='right', speed_scale=1.)
    code, _ = MotionServer.run(server, SimpleNamespace(request=request))
    assert code == getattr(Result, expected)
    server.motion.run.assert_not_called()
