from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from action_msgs.msg import GoalStatus
from openarm_control_msgs.msg import DriveState

from openarm_care_motions.executor import stop_segment
from openarm_care_motions.model import Model
from openarm_care_motions.safety import SafetyCheck
from openarm_care_motions.speech import GESTURES, PARKED, frames, validate
from openarm_care_motions.speech_guard import SpeechGuard
from openarm_care_motions.trajectory import MIRROR, SIDES, generate


@pytest.fixture(scope="module")
def check():
    return SafetyCheck(Model())


@pytest.mark.parametrize("name", GESTURES)
@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("parked", PARKED, ids=("home", "rest"))
def test_speech_envelope(check, name, side, parked):
    active = slice(0, 7) if side == "left" else slice(7, 14)
    passive = slice(7, 14) if side == "left" else slice(0, 7)
    tip = f"openarm_{side}_hand_tcp"
    for scale in (1.0, 0.8):
        path = generate(frames(name, side, parked), scale)
        metrics = validate(check, path, None)
        positions, speeds, accelerations = path.sample(path.grid(0.001))
        np.testing.assert_allclose(positions[[0, -1]], [parked, parked], atol=1e-12)
        assert abs(positions[:, passive] - parked[passive]).max() < 1e-12
        assert abs(positions[:, active] - parked[active]).max() <= 0.147
        assert abs(speeds).max() < 0.34 and abs(accelerations).max() < 1.51
        tips = check.model.fk(positions, [tip])[tip]
        offset = tips[:, :3, 3] - tips[0, :3, 3]
        excursion = np.linalg.norm(offset, axis=1).max()
        assert excursion < 0.04 and offset[:, 0].max() < 1e-9
        assert tips[:, 2, 2].max() < -0.9
        assert metrics["gap"] > 0.44
        print(name, side, scale, "travel", excursion, "peak", offset[abs(offset).sum(axis=1).argmax()], metrics)
        for instant in np.linspace(0, path.times[-1], 17):
            stop = stop_segment(path, instant, "near_person")
            stop_metrics = check.check_path(stop, "near_person", tcp_accel_limit=0.65)
            assert stop_metrics["gap"] > 0.43
            _, velocity, acceleration = stop.sample(stop.times[-1])
            np.testing.assert_allclose([velocity, acceleration], 0, atol=1e-10)

    for sign in (-1, 1):
        measured = parked + sign * 0.0099 * np.r_[MIRROR, np.ones(7)]
        body = generate(frames(name, side, measured))
        validate(check, body, None)
        np.testing.assert_allclose(body.spline(body.times[-1]), measured, atol=1e-12)


def test_no_entry_or_recovery_from_unparked_pose(check):
    start = PARKED[1].copy()
    start[3] += 0.011
    with pytest.raises(ValueError, match="parked"):
        frames("speech_ease", "left", start)
    body = generate(frames("speech_ease", "left", PARKED[1]))
    with pytest.raises(ValueError, match="reposition"):
        validate(check, body, body)


@pytest.mark.parametrize("side", SIDES)
def test_requires_two_fresh_confirmed_drives_and_idle_owners(monkeypatch, side):
    node, stop = Mock(), Mock()
    node.count_publishers.return_value = 0
    guard = SpeechGuard(node, stop)
    monkeypatch.setattr("openarm_care_motions.speech_guard.monotonic", lambda: 10.0)
    controllers = [
        SimpleNamespace(name=f"{arm}_{kind}_controller", state=SimpleNamespace(label="active"))
        for arm in SIDES for kind in ("mit", "joint_trajectory")
    ]
    guard.controllers(SimpleNamespace(controllers=controllers))
    for arm in SIDES:
        guard.mode(arm, SimpleNamespace(data="impedance"))
    enabled = DriveState(state=DriveState.ENABLED, requested_enable=True)
    other = "left" if side == "right" else "right"
    guard.drive(other, enabled)
    assert not guard.ready()
    for report in (
        DriveState(state=DriveState.DISABLED),
        DriveState(state=DriveState.UNCONFIRMED, requested_enable=True),
        DriveState(state=DriveState.ENABLED),
        DriveState(state=DriveState.ENABLED, requested_enable=True, unconfirmed_joints=["joint2"]),
    ):
        guard.drive(side, enabled)
        assert guard.ready()
        stop.reset_mock()
        guard.drive(side, report)
        stop.assert_called_once()
        assert not guard.ready()
    guard.drive(side, enabled)
    guard.vr("/vr/enable", SimpleNamespace(data=True))
    assert not guard.ready()
    guard.vr("/vr/enable", SimpleNamespace(data=False))
    guard.vr("/vr/active", SimpleNamespace(data=True))
    assert guard.taken_over() and not guard.ready()
    guard.vr("/vr/active", SimpleNamespace(data=False))
    guard.skill(SimpleNamespace(state="executing"))
    assert not guard.ready()
    guard.skill(SimpleNamespace(state="idle"))
    assert guard.ready()
    guard.action(side, SimpleNamespace(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
    assert guard.taken_over() and not guard.ready()
    guard.action(side, SimpleNamespace(status_list=[]))
    guard.mode(side, SimpleNamespace(data="gravity"))
    assert not guard.ready()
    guard.mode(side, SimpleNamespace(data="impedance"))
    guard.controllers(SimpleNamespace(controllers=controllers[:-1]))
    assert not guard.ready()
    guard.controllers(SimpleNamespace(controllers=controllers))
    assert guard.ready()
    monkeypatch.setattr("openarm_care_motions.speech_guard.monotonic", lambda: 10.26)
    guard.drive(other, enabled)
    assert not guard.ready()
