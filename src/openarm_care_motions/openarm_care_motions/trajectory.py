"""Quintic Hermite splines. Columns: left J1–7, right J1–7, left/right fingers."""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import BPoly

from openarm_mit_bringup.robot_model import FINGERS as FINGERS, JOINTS as JOINTS, SIDES as SIDES

MIRROR = np.array([-1, -1, -1, 1, -1, -1, -1])
MARGIN = 0.05
HUG_GAP = 0.25
OPEN = 0.044
SAMPLE_PERIOD = 0.02
# Sums of the downstream URDF offsets to hand_tcp bound each Jacobian column.
TCP_RADII = np.array([0.6911, 0.6311, 0.56485, 0.4111, 0.3156, 0.1951, 0.1951])


@dataclass(frozen=True)
class MotionLimits:
    joint_velocity: np.ndarray
    acceleration: float
    tcp_speed: float


LIMITS = {
    "near_person": MotionLimits(np.tile([0.6] * 4 + [1.2] * 3, 2), 2.0, 0.25),
    "gesture": MotionLimits(np.tile([1.0] * 4 + [2.0] * 3, 2), 4.0, 0.5),
}
ACTION_PROFILES = {
    "hug": "near_person",
    "handover": "near_person",
    "salute": "gesture",
    "wave": "gesture",
    "overstep": "gesture",
}
SIDED = ("handover", "salute", "overstep")


@dataclass
class Trajectory:
    times: np.ndarray
    spline: BPoly

    def sample(self, t):
        return tuple(self.spline(t, nu=i) for i in range(3))

    def slowed(self, speed_scale):
        if not 0 < speed_scale <= 1:
            raise ValueError("speed_scale must be in (0, 1]")
        if speed_scale == 1:
            return self
        times = self.times / speed_scale
        # Bernstein coefficients describe the same path on each rescaled interval.
        return Trajectory(times, BPoly(self.spline.c, times))

    def grid(self, period=SAMPLE_PERIOD):
        return np.unique(np.r_[self.times, np.arange(0, self.times[-1], period)])


def generate(frames, speed_scale=1.0, current=None, profile="near_person"):
    q = np.array([f["left"] + f["right"] + f["grippers"] for f in frames], dtype=float)
    times = np.array([f["time"] for f in frames], dtype=float)
    stops = np.array([f["stop"] for f in frames])
    if current is not None:
        limits = LIMITS[profile]
        delta = abs(current[:14] - q[0, :14])
        # Peak first and second derivatives of 10u³ − 15u⁴ + 6u⁵ on [0, 1].
        entry = max(
            2.0,
            max(1.875 * delta / limits.joint_velocity),
            np.sqrt(10 / np.sqrt(3) * max(delta) / limits.acceleration),
            1.875 * max(delta.reshape(2, 7) @ TCP_RADII) / limits.tcp_speed,
        )
        times = np.r_[0.0, times + entry]
        q = np.vstack((current, q))
        stops = np.r_[True, stops]
    dt = np.diff(times)
    slope = np.diff(q, axis=0) / dt[:, None]
    v, a = np.zeros_like(q), np.zeros_like(q)
    for i in np.flatnonzero(~stops):
        before, after = slope[i - 1], slope[i]
        span = dt[i - 1] + dt[i]
        v[i] = np.where(before * after > 0, (before * dt[i] + after * dt[i - 1]) / span, 0.0)
        a[i] = 2 * (after - before) / span
    spline = BPoly.from_derivatives(times, np.stack((q, v, a), axis=1))
    return Trajectory(times, spline).slowed(speed_scale)
