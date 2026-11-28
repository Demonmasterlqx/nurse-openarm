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
    assert design(model) == {name: load(name, model) for name in NAMES}


@pytest.mark.parametrize(
    "name,options",
    [
        ("handover", dict(side="left", reach=0.47, height=0.68)),
        ("salute", dict(side="left")),
        ("wave", dict(amplitude=0.35, cycles=8)),
    ],
)
def test_motion_parameters(name, options, model, check):
    frames = load(name, model, **options)
    path = generate(frames)
    check.validate(path, name)
    q = path.spline(path.times)
    if name != "wave":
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


def test_arm_admission_deadline_and_late_acceptance(model):
    from concurrent.futures import Future
    from unittest.mock import Mock
    import time
    from rclpy.duration import Duration
    from rclpy.time import Time
    from openarm_care_motions.motion_io import Controllers

    path = generate(load("salute", model))
    ctl = Controllers.__new__(Controllers)
    ctl.clock = Mock()
    ctl.clock.now.side_effect = lambda: Time(nanoseconds=time.monotonic_ns())
    left, right = Mock(accepted=True), Mock(accepted=True)
    left.get_result_async.return_value = Future()

    def cancel_left():
        left.get_result_async.return_value.set_result(None)
        return completed(None)

    left.cancel_goal_async.side_effect = cancel_left
    late = Future()
    ctl.arms = [Mock(), Mock()]
    ctl.arm_cancels = [Mock(), Mock()]
    ctl.arms[0].send_goal_async.return_value = completed(left)
    ctl.arms[1].send_goal_async.return_value = late
    start = ctl.clock.now() + Duration(seconds=0.35)
    with pytest.raises(TimeoutError):
        ctl.send_arms(path, start, lambda: True)
    left.cancel_goal_async.assert_called_once()
    assert ctl.clock.now() < start
    for arm in ctl.arms:
        goal = arm.send_goal_async.call_args.args[0]
        assert goal.trajectory.header.stamp == start.to_msg()
        for tolerances, distance in ((goal.path_tolerance, 0.05), (goal.goal_tolerance, 0.01)):
            assert [t.name for t in tolerances] == goal.trajectory.joint_names
            assert all(t.position == distance for t in tolerances)
    canceled = ctl.arm_cancels[1].call_async.call_args.args[0].goal_info.goal_id
    assert canceled == ctl.arms[1].send_goal_async.call_args.kwargs["goal_uuid"]
    late.set_result(right)
    right.cancel_goal_async.assert_called_once()


def test_cleanup_dispatches_arms_and_finger_before_wait(monkeypatch):
    from concurrent.futures import Future
    from unittest.mock import Mock
    from openarm_mit_bringup import motion_clients

    handles = [Mock() for _ in range(3)]

    def timeout(*_):
        assert all(h.cancel_goal_async.called for h in handles)
        raise TimeoutError

    monkeypatch.setattr(motion_clients, "wait", timeout)
    with pytest.raises(TimeoutError):
        motion_clients.ActionClients.cancel_unfinished([(h, Future()) for h in handles])


@pytest.mark.parametrize("interruption", [TimeoutError, KeyboardInterrupt])
def test_late_finger_acceptance_is_canceled(monkeypatch, interruption):
    from concurrent.futures import Future
    from unittest.mock import Mock
    from openarm_mit_bringup import motion_clients

    ctl = motion_clients.ActionClients.__new__(motion_clients.ActionClients)
    ctl.fingers = [Mock()]
    ctl.finger_cancels = [Mock()]
    pending = Future()
    ctl.fingers[0].send_goal_async.return_value = pending
    monkeypatch.setattr(motion_clients, "wait", Mock(side_effect=interruption))
    with pytest.raises(interruption):
        ctl.finger(0, 0.044)
    handle = Mock(accepted=True)
    pending.set_result(handle)
    handle.cancel_goal_async.assert_called_once()


@pytest.mark.parametrize("fault,segments", [("missed_offer", 1), ("stalled", 2), ("closed", 2)])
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
        if fault == "closed":
            q[15] = 0.0
        result = completed(
            SimpleNamespace(
                status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(error_code=0)
            )
        )
        return [(Mock(), result)] * 2

    ctl.send_arms.side_effect = send

    def finger(i, target):
        stalled = fault == "stalled" and ctl.send_arms.call_count == 2
        return Mock(), completed(
            SimpleNamespace(
                status=GoalStatus.STATUS_SUCCEEDED,
                result=SimpleNamespace(reached_goal=not stalled, stalled=stalled, position=0.012),
            )
        )

    ctl.finger.side_effect = finger
    code, _ = motion.run("handover", "right", 0.8, {}, lambda _: None, Event().is_set, lambda: True)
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
    from concurrent.futures import Future
    from threading import Event
    from types import SimpleNamespace
    from unittest.mock import Mock
    from action_msgs.msg import GoalStatus
    from rclpy.time import Time
    from openarm_care_motions.executor import CareMotionExecutor, Plan
    from openarm_care_motions.motion_io import Controllers

    motion = CareMotionExecutor.__new__(CareMotionExecutor)
    motion.controllers = ctl = Mock()
    ctl.cancel_unfinished = Controllers.cancel_unfinished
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
        future, handle = Future(), Mock()

        def canceled():
            future.set_result(None)
            return completed(None)

        handle.cancel_goal_async.side_effect = canceled
        handles.append(handle)
        cancel.set()
        return handle, future

    ctl.finger.side_effect = finger
    result = completed(
        SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(error_code=0))
    )
    ctl.send_arms.return_value = [(Mock(), result)] * 2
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
    assert handles and all(h.cancel_goal_async.called for h in handles)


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
