import numpy as np
import pytest

from openarm_care_motions.design import REST, design, frame
from openarm_care_motions.model import Model
from openarm_care_motions.motions import NAMES, load
from openarm_care_motions.player import finger_events
from openarm_care_motions.safety import SafetyCheck
from openarm_care_motions.trajectory import MIRROR, OPEN, SIDES, generate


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
    check.validate(path, name)
    if name == "hug":
        assert frames[2]["time"] - frames[1]["time"] >= 3
        assert frames[3]["time"] - frames[2]["time"] == 3
    if name == "wave":
        # Center crossings carry velocity; an extreme reverses with acceleration.
        assert np.all(abs(v[3:-2:2, 12]) > 0.1)
        assert np.all(abs(a[2:-1:2, 12]) > 0.1)
        assert np.allclose(q[:, :7], q[:, 7:14] * MIRROR)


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
            ps[2:4, :3, 3], [[0.37, 0.115, 0.68], [0.47, 0.115, 0.68]], atol=0.001
        )
        np.testing.assert_allclose(ps[3, :3, 2], [1, 0, 0], atol=0.001)
        events = [(t, v) for t, v in finger_events(path) if 16.5 < t <= 19.0]
        assert len(events) == 25 and events[-1][1] == [(0, OPEN)]
        assert np.all(np.diff([v[0][1] for _, v in events]) > 0)
    if name == "wave":
        assert len(frames) == 4 * 8 + 3
        assert np.isclose(q[:, 12].max() - q[:, 12].min(), 0.70)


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
        check.validate(path, "crossed")


def test_unreachable_offer(model):
    with pytest.raises(ValueError, match="unreachable"):
        load("handover", model, reach=1.0)


def test_mirror_fk(model):
    q = np.array([0.4, 0.7, -0.3, 1.4, 0.5, -0.25, 0.6])
    names = [f"openarm_{s}_hand_tcp" for s in SIDES]
    left, right = model.fk(np.r_[q * MIRROR, q, OPEN, OPEN], names).values()
    reflect = np.diag([1, -1, 1, 1])
    np.testing.assert_allclose(left[0], reflect @ right[0] @ reflect, atol=1e-10)
