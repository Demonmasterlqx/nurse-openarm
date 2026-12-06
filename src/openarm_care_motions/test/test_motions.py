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
        shoulder = "openarm_right_link2"
        _, shoulder_y, _ = model.fk(np.zeros(16), [shoulder])[shoulder][0, :3, 3]
        assert x > 0 and y < shoulder_y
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
            ps[3:5, :3, 3], [[0.37, 0.18, 0.68], [0.47, 0.18, 0.68]], atol=0.001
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
    assert path.times[-1] == pytest.approx(21.4)
    assert times["hold_under"] - times["under"] == pytest.approx(0.6)
    assert times["hold_over"] - times["over"] == pytest.approx(2)

    grid = path.grid()  # Includes every keyframe and the 20 ms samples.
    q = path.spline(grid)
    other_side = "left" if side == "right" else "right"
    tips = [f"openarm_{s}_hand_tcp" for s in (other_side, side)]
    other, active = model.fk(q, tips).values()
    under, over = np.searchsorted(grid, [times["under"], times["over"]])
    mirror_y = 1 if side == "right" else -1
    np.testing.assert_allclose(other[under, :3, 3], [0.375, mirror_y * 0.065, 1.005], atol=0.001)
    np.testing.assert_allclose(active[under, :3, 3], [0.386, -mirror_y * 0.058, 0.915], atol=0.001)
    assert active[under, 0, 0] >= np.cos(np.deg2rad(20))
    assert active[under, 2, 2] < 0
    np.testing.assert_allclose(other[over, :3, 3], [0.376, mirror_y * 0.055, 0.930], atol=0.001)
    np.testing.assert_allclose(active[over, :3, 3], [0.319, -mirror_y * 0.100, 1.039], atol=0.001)
    assert active[over, 0, 0] <= -np.cos(np.deg2rad(20))
    assert active[over, 2, 2] >= np.cos(np.deg2rad(10))
    for start, label in [(under, "hold_under"), (over, "hold_over")]:
        end = np.searchsorted(grid, times[label])
        assert np.allclose(q[start : end + 1], q[start])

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


def test_vehicle_collision(check):
    wheels = {f"{end}_{side}_wheel_link" for end in ("front", "rear") for side in SIDES}
    assert wheels | {"base_link", "rack_link"} <= set(check.links)
    q = [0, -0.19, 0, 0, 0, 0, 0]
    path = generate([frame("inward", t, q) for t in (0, 1)])
    with pytest.raises(ValueError, match="collision.*rack_link / openarm_left_"):
        check.validate(path, "wave")


def test_passive_wheel_fk(model):
    wheel = "front_left_wheel_link"
    q = np.zeros((2, 16))
    frames = model.fk(q, [model.root_link, wheel], passive={"front_left_wheel_joint": [0, np.pi / 2]})
    assert model.root_link == "base_footprint"
    np.testing.assert_array_equal(frames[model.root_link][0], np.eye(4))
    parked, turned = frames[wheel]
    np.testing.assert_allclose(turned[:3, 3], parked[:3, 3])
    np.testing.assert_allclose(turned[:3, 0], parked[:3, 1], atol=1e-12)


def test_unreachable_offer(model):
    with pytest.raises(ValueError, match="unreachable"):
        load("handover", model, reach=1.0)


def test_mirror_fk(model):
    q = np.array([0.4, 0.7, -0.3, 1.4, 0.5, -0.25, 0.6])
    names = [f"openarm_{s}_hand_tcp" for s in SIDES]
    left, right = model.fk(np.r_[q * MIRROR, q, OPEN, OPEN], names).values()
    reflect = np.diag([1.0, -1.0, 1.0, 1.0])
    # The CAD assembly is centred a few micrometres off base_footprint's Y origin.
    mounts = model.fk(np.zeros(16), [f"openarm_{s}_link0" for s in SIDES])
    assembly_reflection = reflect.copy()
    assembly_reflection[1, 3] = sum(p[0, 1, 3] for p in mounts.values())
    np.testing.assert_allclose(left[0], assembly_reflection @ right[0] @ reflect, atol=1e-9)


@pytest.mark.parametrize("name", NAMES)
def test_controlled_stop(name, model):
    from openarm_care_motions.executor import stop_segment

    path = generate(load(name, model))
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
