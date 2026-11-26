"""Cartesian design targets in world metres and reproducible right-arm IK."""

import numpy as np
from scipy.optimize import least_squares

from .trajectory import MARGIN, MIRROR, OPEN

REST = np.array([0.08, 0.14, 0.0, 0.22, 0.0, 0.0, 0.0])
REACH, HEIGHT = 0.48, 0.66
AMPLITUDE, CYCLES = 0.16, 3


def solve(model, point, direction=None, normal=None, seed=(0.7, 1.1, 0.0, 1.7, 0.0, 0.0, 0.0)):
    tip = "openarm_right_hand_tcp"

    def errors(q):
        frame = model.fk(np.r_[np.zeros(7), q, 0.0, 0.0], [tip])[tip][0]
        return np.r_[
            10 * (frame[:3, 3] - point),
            frame[:3, 2] - direction if direction is not None else [],
            frame[:3, 0] - normal if normal is not None else [],
            0.012 * (q - seed),
        ]

    low, high = model.bounds[7:14].T
    q = least_squares(errors, seed, bounds=(low + 1.5 * MARGIN, high - 1.5 * MARGIN), ftol=1e-10).x
    error = errors(q)
    if np.linalg.norm(error[:3]) > 0.02 or np.linalg.norm(error[3:-7]) > 0.05:
        raise ValueError(f"unreachable TCP target {point} with requested orientation")
    return q


def frame(label, time, right, *, both=True, grip=OPEN, stop=True):
    return dict(
        label=label,
        time=round(time, 4),
        stop=stop,
        left=np.round(MIRROR * (right if both else REST), 6).tolist(),
        right=np.round(right, 6).tolist(),
        grippers=[OPEN, grip],
    )


def handover(model, reach, height):
    seed = np.array([0.3, 0.2, -0.3, 1.9, -0.1, -0.3, -0.7])
    pre, give = [
        solve(model, [x, -0.115, height], [1, 0, 0], [0, 0, 1], seed) for x in (reach - 0.10, reach)
    ]
    carry = solve(model, [0.20, -0.21, 0.15], seed=0.7 * REST + 0.3 * pre)
    lift = solve(model, [reach - 0.16, -0.18, height - 0.26], seed=0.35 * REST + 0.65 * pre)
    return [
        frame(label, t, pose, both=False, grip=g, stop=label not in ("carry", "lift"))
        for label, t, pose, g in (
            ("rest_holding", 0, REST, 0.0),
            ("carry", 1.86, carry, 0.0),
            ("lift", 4.19, lift, 0.0),
            ("present", 6.2, pre, 0.0),
            ("offer", 9.0, give, 0.0),
            ("wait", 10.0, give, 0.0),
            ("release", 11.5, give, OPEN),
            ("pause", 12.3, give, OPEN),
            ("back", 14.4, pre, OPEN),
            ("lift", 16.41, lift, OPEN),
            ("carry", 18.74, carry, OPEN),
            ("withdraw", 20.6, REST, OPEN),
            ("rest_holding", 21.8, REST, 0.0),
        )
    ]


def wave(model, amplitude, cycles):
    if not np.isfinite(amplitude) or amplitude <= 0 or cycles < 1:
        raise ValueError("wave amplitude and cycle count must be positive")
    center = solve(
        model,
        [0.14, -0.37, 0.935],
        [0, 0, 1],
        [-1, 0, 0],
        seed=[0.57, 0.63, 0.83, 1.85, 0.93, 0.42, 0.22],
    )
    swing = amplitude * np.array([0, 0, -1, 1, 0, 0.7, 0])
    outside = center - swing
    via = solve(model, [0.25, -0.33, 0.42], seed=(REST + outside) / 2)
    rise = 4.1
    frames = [
        frame("rest", 0, REST),
        frame("lift", rise / 2, via, stop=False),
        frame("raised", rise, outside),
    ]
    # Four equal phase intervals per half-turn; ease into and out of the oscillation.
    t = rise
    stretch = max(1.0, amplitude / AMPLITUDE)
    for half in range(2 * cycles):
        duration = 0.78 if half in (0, 2 * cycles - 1) else 0.70
        for step in range(1, 5):
            phase = (4 * half + step) % 8
            pose = center - swing * np.cos(phase * np.pi / 4)
            label = (
                "out",
                "outer_arc",
                "center",
                "inner_arc",
                "in",
                "inner_arc",
                "center",
                "outer_arc",
            )[phase]
            t += duration * stretch / 4
            frames.append(frame(label, t, pose, stop=half == 2 * cycles - 1 and step == 4))
    frames.extend([frame("lift", t + rise / 2, via, stop=False), frame("rest", t + rise, REST)])
    return frames


def design(model):
    welcome = solve(
        model,
        [0.30, -0.49, 0.65],
        np.array([0.8, -0.5, 0.3]) / np.linalg.norm([0.8, -0.5, 0.3]),
        seed=np.array([-0.1, 0.6, 0.8, 1.6, 0.0, 0.1, 0.0]),
    )
    embrace = solve(
        model,
        [0.38, -0.20, 0.65],
        [0.6, 0.8, 0],
        seed=np.array([0.7, 1.0, -0.4, 1.0, -0.6, 0.1, 1.4]),
    )
    tilt, slant = np.deg2rad([15, 20])
    salute = solve(
        model,
        [0.15, -0.09, 0.865],
        [np.sin(tilt) * np.sin(slant), np.cos(slant), np.cos(tilt) * np.sin(slant)],
        [-np.cos(tilt), 0, np.sin(tilt)],
        seed=[0.6, 1, 0.1, 1.9, 1, 0.1, 1],
    )
    welcome_via = solve(model, [0.29, -0.38, 0.30], seed=(REST + welcome) / 2)
    elbow_out = solve(model, [0.22, -0.28, 0.23], seed=0.7 * REST + 0.3 * salute)
    fold = solve(model, [0.28, -0.26, 0.66], seed=0.35 * REST + 0.65 * salute)
    return {
        "hug": [
            frame(label, t, q, stop=stop)
            for label, t, q, stop in (
                ("rest", 0, REST, True),
                ("elbow_out", 2.3, welcome_via, False),
                ("welcome", 4.6, welcome, True),
                ("embrace", 9.0, embrace, True),
                ("hold", 12.0, embrace, True),
                ("reopen", 15.4, welcome, True),
                ("elbow_out", 17.7, welcome_via, False),
                ("rest", 20.0, REST, True),
            )
        ],
        "handover": handover(model, REACH, HEIGHT),
        "salute": [
            frame(label, t, q, both=False, stop=stop)
            for label, t, q, stop in (
                ("rest", 0, REST, True),
                ("elbow_out", 1.12, elbow_out, False),
                ("fold", 2.21, fold, False),
                ("forehead", 3.4, salute, True),
                ("hold", 5.4, salute, True),
                ("fold", 6.59, fold, False),
                ("elbow_out", 7.68, elbow_out, False),
                ("rest", 8.8, REST, True),
            )
        ],
        "wave": wave(model, AMPLITUDE, CYCLES),
    }
