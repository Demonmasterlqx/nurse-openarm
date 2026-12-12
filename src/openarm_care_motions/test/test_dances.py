import numpy as np
import pytest
from scipy.io import wavfile

from openarm_care_motions.dances import DANCES, frames, vehicle
from openarm_care_motions.design import REST
from openarm_care_motions.executor import Playback, PlaybackUnconfirmed
from openarm_care_motions.safety import SafetyCheck
from openarm_care_motions.score import RATE, compose, write_score
from openarm_care_motions.trajectory import MIRROR, generate
from openarm_mit_bringup.motion_clients import common_start
from test_playback import Plant


@pytest.fixture(scope="module")
def safety():
    return SafetyCheck(vehicle())


@pytest.mark.parametrize("number", DANCES)
def test_score_and_motion_share_beats(number, safety, tmp_path):
    dance = DANCES[number]
    path = generate(frames(number))
    q, v, a = path.sample([0, path.times[-1]])
    np.testing.assert_array_equal(q, np.tile(np.r_[MIRROR * REST, REST], (2, 1)))
    np.testing.assert_allclose([v, a], 0, atol=1e-11)
    assert safety.check_path(path, "gesture", tcp_accel_limit=2.0)["contacts"] == 0
    rate, pcm = wavfile.read(write_score(number, tmp_path))
    duration = len(pcm) / rate
    if number == "02":
        assert duration == path.times[-1] == pytest.approx(20)
    else:
        assert 28 <= duration == path.times[-1] <= 32
    assert len(dance.markers) >= 3
    for beat, _ in dance.markers:
        at = dance.seconds(beat)
        assert (
            np.ptp(path.spline(np.linspace(at - 0.4, at + 0.4, 21))[:, :14], axis=0).max() > 0.001
        )
        assert np.abs(pcm[round(at * rate) : round((at + 0.1) * rate)]).max() > 1000
    if number in ("06", "08"):
        cutoff = 30 if number == "06" else 40
        assert not pcm[round((dance.seconds(cutoff) + 1.0) * rate) :].any()
    if number == "07":
        np.testing.assert_array_equal(pcm, compose(number))
        t = dance.seconds(np.arange(6, 18))
        np.testing.assert_allclose(
            path.spline(t)[:, 7:14], path.spline(t - dance.seconds(1))[:, :7] * MIRROR, atol=1e-12
        )
        t = dance.seconds(np.arange(21, 33))
        np.testing.assert_allclose(
            path.spline(t)[:, :7], path.spline(t - dance.seconds(1))[:, 7:14] * MIRROR, atol=1e-12
        )


def test_perform_taiji_is_safe_at_full_rate(safety):
    metrics = safety.check_path(generate(frames("02")), "gesture", tcp_accel_limit=2.0)
    assert metrics["proximal"] < 0.5
    assert metrics["acceleration"] < 1.0
    assert metrics["tcp_speed"] < 0.25
    assert metrics["tcp_acceleration"] < 0.5


def test_row_orders_tip_landmarks_and_acceleration_limit(safety):
    path = generate(frames("04"))
    q = path.spline(DANCES["04"].seconds(np.array([6, 8, 10, 12])))
    tip = "openarm_right_hand_tcp"
    xyz = vehicle().fk(q, [tip])[tip][:, :3, 3]
    assert xyz[0, 0] > xyz[2, 0] + 0.17 and xyz[3, 2] > xyz[1, 2] + 0.22
    with pytest.raises(ValueError, match="TCP acceleration"):
        safety.check_path(path, "gesture", tcp_accel_limit=0.1)


@pytest.mark.parametrize("arrives", [False, True])
def test_music_starts_only_at_measured_entry(arrives, monkeypatch):
    plant = Plant(monkeypatch)
    keys = frames("01")
    starts = []

    def schedule():
        start = common_start(plant.clock)
        starts.append(start)
        return start

    playback = Playback(plant, plant.updates.append, plant.canceled, schedule)
    if arrives:
        playback.run_profile(keys, "gesture", 1.0)
        assert [s.nanoseconds for s in starts] == [plant.commands[1][1]]
        published, start, entry = plant.commands[0]
        assert plant.commands[1][0] >= start + entry.times[-1] * 1e9 > published
    else:
        plant.after_entry = lambda sample: None
        with pytest.raises(PlaybackUnconfirmed):
            playback.run_profile(keys, "gesture", 1.0)
        assert not starts and len(plant.commands) == 1


def test_validate_measured_entry_and_body_before_dispatch(monkeypatch, safety):
    plant = Plant(monkeypatch)
    keys = frames("01")
    def validate(body, entry):
        for path in (entry, body):
            assert path.spline(0).shape == (14,)
            safety.check_path(path, "gesture", entry=path is entry, tcp_accel_limit=2.0)

    playback = Playback(plant, plant.updates.append, plant.canceled, validate=validate)
    playback.run_profile(keys, "gesture", 0.5)
    assert plant.commands[-1][2].times[-1] == 60
    pose = np.array([0.5, 0.0, -1.0, 1.8, 0.0, 0.0, 0.0])
    for key in keys:
        key.update(right=pose.tolist(), left=(pose * MIRROR).tolist())
    plant.commands.clear()
    with pytest.raises(ValueError, match="collision"):
        playback.run_profile(keys, "gesture", 1.0)
    assert not plant.commands


def test_missed_submission_deadline(monkeypatch):
    from types import SimpleNamespace
    from openarm_care_motions.motion_io import Controllers

    plant = Plant(monkeypatch)
    start = common_start(plant.clock)
    first, second = [], []
    io = SimpleNamespace(
        clock=plant.clock, arms=[SimpleNamespace(publish=dst.append) for dst in (first, second)]
    )
    plant.ns = start.nanoseconds + 1
    with pytest.raises(TimeoutError, match="common start deadline"):
        Controllers.send_arms(io, generate(frames("07")), start)
    assert not first and not second

    # Stall after the first publish. The second arm must only receive the immediate hold.
    def delay_first(message):
        first.append(message)
        plant.ns += 750_000_000

    io.arms[0].publish = delay_first
    plant.send_arms = lambda path, stamp: Controllers.send_arms(io, path, stamp)
    with pytest.raises(TimeoutError, match="common start deadline"):
        Playback(plant, plant.updates.append, plant.canceled).run_profile(frames("07"), "gesture", 1)
    assert len(first) == 2 and len(second) == 1
    assert first[0].header.stamp != first[1].header.stamp
    assert first[1].header.stamp.sec == first[1].header.stamp.nanosec == 0
    assert first[1].header == second[0].header


def test_recorder_cannot_substitute_for_controller():
    from types import SimpleNamespace
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from openarm_care_motions.motion_io import Controllers

    recorder = SimpleNamespace(node_name="dance_recorder", qos_profile=QoSProfile(depth=1))
    endpoints = {side: [recorder] for side in ("left", "right")}
    matched = 1
    io = SimpleNamespace(
        require_controllers=True,
        arms=[
            SimpleNamespace(
                topic_name=side,
                qos_profile=QoSProfile(depth=1),
                get_subscription_count=lambda: matched,
            )
            for side in endpoints
        ],
        node=SimpleNamespace(
            get_subscriptions_info_by_topic=endpoints.__getitem__,
            get_name=lambda: "dance_player",
            get_publishers_info_by_topic=lambda _: [
                SimpleNamespace(node_name="dance_player", qos_profile=QoSProfile(depth=1))
            ],
        ),
    )
    assert Controllers.missing_topics(io) == ["left", "right"]
    for side, readers in endpoints.items():
        readers.append(
            SimpleNamespace(
                node_name=f"{side}_joint_trajectory_controller", qos_profile=qos_profile_sensor_data
            )
        )
    assert Controllers.missing_topics(io) == ["left", "right"]
    matched = 2
    assert Controllers.missing_topics(io) == []
