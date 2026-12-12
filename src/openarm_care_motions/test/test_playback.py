"""Exercise the two topic publications and the measurement barrier with a virtual clock."""

from types import SimpleNamespace

import numpy as np
import pytest
from rclpy.time import Time

from openarm_care_motions import executor
from openarm_care_motions.dances import frames
from openarm_care_motions.motion_io import arm_messages
from openarm_care_motions.motions import load
from openarm_care_motions.trajectory import generate


class Plant:
    def __init__(self, monkeypatch, name="wave", speed=1.0):
        self.ns = 1_000_000_000
        self.clock = SimpleNamespace(now=lambda: Time(nanoseconds=self.ns))
        monkeypatch.setattr(executor, "monotonic", lambda: self.ns * 1e-9)
        self.commands, self.updates = [], []
        self.feedback_problem = "no fresh /joint_states"
        self.current = np.zeros(14)
        self.velocity = np.zeros(14)
        self.frames = load(name, side="left")
        self.name, self.speed = name, speed
        self.canceled = lambda: False
        self.after_entry = lambda sample: sample

    def missing_topics(self):
        return []

    def spin(self):
        self.ns += 10_000_000

    def observation(self, now):
        if not self.commands:
            return now, self.current, self.velocity
        sent, start, path = self.commands[-1]
        elapsed = (self.ns - (start or sent)) * 1e-9
        if elapsed < 0:
            return now, self.current, self.velocity
        t = min(elapsed, path.times[-1])
        self.current, v, _ = path.sample(t)
        self.velocity = v[:14]
        sample = now, self.current.copy(), self.velocity.copy()
        if len(self.commands) == 1 and elapsed >= path.times[-1]:
            return self.after_entry(sample)
        return sample

    def send_arms(self, path, start):
        msgs = list(arm_messages(path, start))
        assert len(msgs) == 2 and msgs[0].header == msgs[1].header
        assert all(len(m.joint_names) == 7 for m in msgs)
        self.commands.append((self.ns, start.nanoseconds, path))

    def run(self):
        executor.Playback(self, self.updates.append, self.canceled).run(
            self.frames, self.name, self.speed
        )


@pytest.mark.parametrize("fault", ["position", "speed", "no feedback", "early stamp"])
def test_single_arm_blocks_body_until_timeout(monkeypatch, fault):
    plant = Plant(monkeypatch, speed=0.5)

    def faulted(sample):
        stamp, q, v = sample
        if fault == "no feedback":
            return None
        if fault == "early stamp":
            stamp = Time(nanoseconds=plant.commands[0][1])
        if fault == "position":
            q[10] += 0.101
        if fault == "speed":
            v[10] = -0.101
        return stamp, q, v

    plant.after_entry = faulted
    with pytest.raises(
        executor.PlaybackUnconfirmed,
        match="openarm_right_joint4"
        if fault in ("position", "speed")
        else "fresh /joint_states",
    ):
        plant.run()
    (entry,) = plant.commands
    assert plant.ns * 1e-9 == pytest.approx(
        entry[1] * 1e-9 + entry[2].times[-1] + 1.0, abs=0.011
    )


def test_both_arms_confirm_entry_before_half_speed_body(monkeypatch):
    plant = Plant(monkeypatch, name="salute", speed=0.5)

    def delayed(sample):
        _, start, path = plant.commands[0]
        end = start + round(path.times[-1] * 1e9)
        sample[2][3] = 0.101 if plant.ns < end + 200_000_000 else 0.1
        return sample

    plant.after_entry = delayed
    plant.run()
    (_, start, entry), (published, body_start, body) = plant.commands
    assert published >= start + round(entry.times[-1] * 1e9) + 200_000_000
    assert body_start > published and body.times[-1] == pytest.approx(2 * plant.frames[-1]["time"])


def test_entry_can_remain_half_speed_when_body_is_full_rate(monkeypatch):
    plant = Plant(monkeypatch)
    playback = executor.Playback(plant, plant.updates.append, plant.canceled)
    playback.run_profile(frames("02"), "gesture", 1.0, entry_speed=0.5)
    (_, _, entry), (_, _, body) = plant.commands
    assert entry.times[-1] == pytest.approx(
        generate(frames("02")[:1], 0.5, plant.current, "gesture").times[-1]
    )
    assert body.times[-1] == pytest.approx(20)


def test_entry_boundary_and_body_motion_evidence(monkeypatch):
    plant = Plant(monkeypatch)
    first = plant.frames[0]
    plant.current[:] = first["left"] + first["right"]
    plant.current[2] += 0.1
    plant.velocity[13] = -0.1
    fixed = plant.current.copy()
    fixed[2] -= 0.1
    plant.observation = (
        lambda now: (now, fixed, np.zeros(14))
        if plant.commands
        else (now, plant.current, plant.velocity)
    )
    with pytest.raises(
        executor.PlaybackUnconfirmed, match="no measured left arm motion"
    ):
        plant.run()
    assert len(plant.commands) == 1 and len(plant.commands[0][2].times) == len(
        plant.frames
    )


@pytest.mark.parametrize("phase", [0, 1])
@pytest.mark.parametrize("delay", [-0.1, 0.7])
def test_cancel_replaces_future_or_running_phase(monkeypatch, phase, delay):
    plant = Plant(monkeypatch)
    plant.canceled = (
        lambda: len(plant.commands) > phase
        and plant.ns > plant.commands[phase][1] + delay * 1e9
    )
    with pytest.raises(executor.PlaybackCanceled):
        plant.run()
    assert len(plant.commands) == phase + 2 and plant.commands[-1][1] == 0
    assert plant.updates[-1].phase == "stopping"
    assert plant.commands[-1][2].spline(0).shape == (14,)
