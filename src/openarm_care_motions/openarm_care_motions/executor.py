"""Execute two separately timed trajectories through the controller topics."""

from dataclasses import dataclass
from itertools import count
from time import monotonic

import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from scipy.interpolate import BPoly

from openarm_mit_bringup.motion_clients import common_start
from openarm_mit_bringup.robot_model import POSE_TOLERANCE, STOPPED_SPEED
from .motion_io import finger_events
from .trajectory import ACTION_PROFILES, JOINTS, LIMITS, SIDES, Trajectory, generate

ENTRY_POSITION = 0.1  # rad
ENTRY_SPEED = 0.1  # rad/s
ARRIVAL_GRACE = 1.0  # seconds after the scheduled endpoint


def stop_segment(path: Trajectory, t: float, profile: str) -> Trajectory:
    """Controlled stop from the sampled state of `path` at time t.

    Match (q, v, a) at t for the 14 arm joints, ending at v = a = 0. Hold
    both fingers at their sampled positions and stop issuing finger targets.
    Choose the shortest 0.05 s increment (at least 0.3 s) that bounds peak
    acceleration by the greater of the profile limit and initial acceleration.
    """
    q, v, a = path.sample(t)
    v[14:] = a[14:] = 0
    limit = max(LIMITS[profile].acceleration, abs(a[:14]).max())
    # Cubic velocity blends v and a to zero. Its quadratic acceleration
    # takes its extrema at the endpoints and at most one interior vertex.
    for steps in count(6):
        duration = steps * 0.05
        linear = -6 * v / duration - 4 * a
        quadratic = 6 * v / duration + 3 * a
        vertex = np.clip(
            np.divide(
                -linear, 2 * quadratic, out=np.zeros_like(v), where=quadratic != 0
            ),
            0,
            1,
        )
        peak = abs(a + vertex * (linear + vertex * quadratic))
        if peak[:14].max() <= limit:
            end = q + duration * v / 2 + duration**2 * a / 12
            zero = np.zeros_like(v)
            times = np.array([0.0, duration])
            return Trajectory(
                times, BPoly.from_derivatives(times, [[q, v, a], [end, zero, zero]])
            )


@dataclass(frozen=True)
class Progress:
    phase: str
    progress: float
    elapsed: float


class PlaybackCanceled(Exception):
    pass


class PlaybackUnconfirmed(TimeoutError):
    pass


def arrival_error(measured, velocity, target, position_limit, speed_limit):
    error = abs(measured[:14] - target[:14])
    joint = np.argmax(error)
    if error[joint] > position_limit:
        return f"{JOINTS[joint]} position error {error[joint]:.4f} rad"
    joint = np.argmax(abs(velocity))
    if abs(velocity[joint]) > speed_limit:
        return f"{JOINTS[joint]} speed {velocity[joint]:.4f} rad/s"
    return ""


class Playback:
    def __init__(self, controllers, on_progress, canceled, on_body_start=None, validate=None):
        self.validate = validate
        self.on_body_start = on_body_start
        self.io = controllers
        self.report = on_progress
        self.canceled = canceled

    def run(self, frames, name, speed):
        self.run_profile(frames, ACTION_PROFILES[name], speed)

    def ready_sample(self):
        deadline = monotonic() + 5.0
        while True:
            if self.canceled():
                raise PlaybackCanceled("canceled before playback")
            missing = self.io.missing_topics()
            sample = self.io.observation(self.io.clock.now())
            if not missing and sample is not None:
                return sample
            if monotonic() >= deadline:
                if missing:
                    raise TimeoutError(f"no subscriber on {', '.join(missing)}")
                raise TimeoutError(f"{self.io.feedback_problem} before playback")
            self.io.spin()

    def run_profile(self, frames, profile, speed):
        self.profile = profile
        _, current, velocity = self.ready_sample()
        if self.validate is not None:
            frames = [dict(frame, grippers=current[14:].tolist()) for frame in frames]
        body = generate(frames, speed)
        self.last_positions = current
        first = body.spline(0)
        entry = None
        if arrival_error(current, velocity, first, ENTRY_POSITION, ENTRY_SPEED):
            entry = generate(frames[:1], speed, current, self.profile)
        if self.validate is not None:
            self.validate(body, entry)
        self.total = body.times[-1] + (entry.times[-1] if entry is not None else 0.0)
        self.origin = monotonic()
        if entry is not None:
            self.play_phase(entry, "entering", 0.0)
        self.play_phase(body, "executing", self.total - body.times[-1])

    def play_phase(self, path, phase, offset):
        if self.canceled():
            raise PlaybackCanceled("canceled before phase start")
        io = self.io
        if self.validate is not None:
            # Geometry checking can outlast feedback freshness. Recheck each phase's measured start.
            _, measured, velocity = self.ready_sample()
            expected = path.spline(0)
            reason = arrival_error(measured, velocity, expected, ENTRY_POSITION, ENTRY_SPEED)
            if reason or max(abs(measured[14:] - expected[14:])) > 0.0001:
                raise PlaybackUnconfirmed(
                    f"pose changed before {phase}: {reason or 'gripper aperture'}"
                )
        start = (
            self.on_body_start()
            if phase == "executing" and self.on_body_start is not None
            else common_start(io.clock)
        )
        duration = path.times[-1]
        end = start + Duration(seconds=duration)
        deadline = (
            monotonic() + (end - io.clock.now()).nanoseconds * 1e-9 + ARRIVAL_GRACE
        )
        if self.canceled():
            raise PlaybackCanceled("canceled before trajectory dispatch")
        try:
            io.send_arms(path, start)
        except TimeoutError:
            # Submission missed its deadline. Replace either pending arm at its measured pose.
            self.stop(path, 0.0, offset / self.total)
            raise
        events = iter(finger_events(path))
        event = next(events, None)
        target = path.spline(duration)
        # Every checked-in gesture returns to rest. Observe an excursion on each
        # moving arm so an ignored body cannot succeed merely by staying at rest.
        initial = path.spline(0)[:14].reshape(2, 7)
        excursion = abs(
            path.spline(path.times)[:, :14].reshape(-1, 2, 7) - initial
        ).max(axis=(0, 2))
        moved = (
            excursion <= POSE_TOLERANCE
            if phase == "executing"
            else np.ones(2, dtype=bool)
        )
        limits = (
            (ENTRY_POSITION, ENTRY_SPEED)
            if phase == "entering"
            else (POSE_TOLERANCE, STOPPED_SPEED)
        )
        next_report = 0.0
        reason = "no fresh /joint_states after scheduled endpoint"
        while monotonic() < deadline:
            now = io.clock.now()
            elapsed = (now - start).nanoseconds * 1e-9
            t = min(max(elapsed, 0.0), duration)
            progress = (offset + t) / self.total
            if self.canceled():
                self.stop(path, elapsed, progress)
                raise PlaybackCanceled("motion stopped")
            if monotonic() >= next_report:
                self.report(Progress(phase, progress, monotonic() - self.origin))
                next_report = monotonic() + 0.1
            while event is not None and elapsed >= event[0]:
                for side, value in event[1]:
                    io.finger(side, value)
                event = next(events, None)
            sample = io.observation(now)
            if sample is not None:
                stamp, q, v = sample
                self.last_positions = q
                if stamp >= start:
                    moved |= (
                        abs(q[:14].reshape(2, 7) - initial).max(axis=1) >= excursion / 2
                    )
                if stamp >= end and event is None:
                    reason = arrival_error(q, v, target, *limits)
                    if not reason and all(moved):
                        return
                    if not reason:
                        reason = (
                            f"no measured {SIDES[np.flatnonzero(~moved)[0]]} arm motion"
                        )
            elif now >= end:
                reason = f"{io.feedback_problem} after scheduled endpoint"
            io.spin()
        raise PlaybackUnconfirmed(f"{phase} timed out: {reason}")

    def stop(self, path, elapsed, progress):
        io = self.io
        sample = io.observation(io.clock.now())
        q = self.last_positions if sample is None else sample[1]
        if elapsed <= 0:
            # Replace a future start with a hold at the actual pose.
            times = np.array([0.0, 0.3])
            stop = Trajectory(times, BPoly.from_derivatives(times, [[q], [q]]))
        else:
            stop = stop_segment(path, min(elapsed, path.times[-1]), self.profile)
        start = io.clock.now()
        # A zero ROS header stamp means start immediately, even for a short stop.
        io.send_arms(stop, Time(clock_type=start.clock_type))
        for i, value in enumerate(q[14:]):
            io.finger(i, value)
        self.report(Progress("stopping", progress, monotonic() - self.origin))
        duration = stop.times[-1]
        end = start + Duration(seconds=duration)
        deadline = monotonic() + duration + ARRIVAL_GRACE
        target = stop.spline(duration)
        while monotonic() < deadline:
            sample = io.observation(io.clock.now())
            if sample is not None and sample[0] >= end:
                if not arrival_error(
                    sample[1], sample[2], target, POSE_TOLERANCE, STOPPED_SPEED
                ):
                    return
            io.spin()
        raise PlaybackUnconfirmed("stop sent; measured stop unconfirmed")
