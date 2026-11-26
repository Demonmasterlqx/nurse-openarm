"""Cartesian design targets in world metres and reproducible right-arm IK."""

import numpy as np
from scipy.optimize import least_squares

from .trajectory import MARGIN, MIRROR, OPEN

REST = np.array([0.08, 0.14, 0.0, 0.22, 0.0, 0.0, 0.0])
REACH, HEIGHT = 0.48, 0.66
AMPLITUDE, CYCLES = 0.27, 3


def solve(model, point, direction, normal=None, seed=(0.7, 1.1, 0.0, 1.7, 0.0, 0.0, 0.0)):
    tip = "openarm_right_hand_tcp"

    def errors(q):
        frame = model.fk(np.r_[np.zeros(7), q, 0.0, 0.0], [tip])[tip][0]
        return np.r_[
            10 * (frame[:3, 3] - point),
            frame[:3, 2] - direction,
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
    lift = solve(
        model, [reach - 0.21, -0.17, height - 0.26], [np.sqrt(1 - 0.62**2), 0, -0.62], seed=pre
    )
    return [
        frame(label, t, pose, both=False, grip=g, stop=label not in ("lift", "lower"))
        for label, t, pose, g in (
            ("rest_holding", 0, REST, 0.0),
            ("lift", 6, lift, 0.0),
            ("present", 10.5, pre, 0.0),
            ("offer", 14.5, give, 0.0),
            ("wait", 16.5, give, 0.0),
            ("release", 19.0, give, OPEN),
            ("pause", 20.5, give, OPEN),
            ("back", 24.5, pre, OPEN),
            ("lower", 29.0, lift, OPEN),
            ("withdraw", 35.0, REST, OPEN),
            ("rest_holding", 37.5, REST, 0.0),
        )
    ]


def wave(center, amplitude, cycles):
    if not np.isfinite(amplitude) or amplitude <= 0 or cycles < 1:
        raise ValueError("wave amplitude and cycle count must be positive")
    frames = [frame("rest", 0, REST), frame("raised", 10, center)]
    for i in range(1, 4 * cycles + 1):
        q = np.array(center, dtype=float)
        phase = i % 4
        q[5] += (0, -amplitude, 0, amplitude)[phase]
        frames.append(
            frame(("center", "out", "center", "in")[phase], 10 + i * 1.10, q, stop=i == 4 * cycles)
        )
    frames.append(frame("rest", frames[-1]["time"] + 10, REST))
    return frames


def design(model):
    welcome = solve(
        model,
        [0.30, -0.49, 0.70],
        np.array([0.85, -0.5, 0.16]) / np.linalg.norm([0.85, -0.5, 0.16]),
    )
    embrace = solve(
        model, [0.43, -0.16, 0.69], np.array([0.38, 0.92, 0]) / np.linalg.norm([0.38, 0.92, 0])
    )
    salute = solve(model, [0.125, -0.09, 0.875], [0, 1, 0], [-np.sqrt(0.75), 0, 0.5])
    raised = solve(model, [0.11, -0.325, 0.945], [0, 0, 1], [-1, 0, 0])
    return {
        "hug": [
            frame(s, t, q)
            for s, t, q in (
                ("rest", 0, REST),
                ("welcome", 7.5, welcome),
                ("embrace", 17, embrace),
                ("hold", 20, embrace),
                ("reopen", 27, welcome),
                ("rest", 34.5, REST),
            )
        ],
        "handover": handover(model, REACH, HEIGHT),
        "salute": [
            frame(s, t, q, both=False)
            for s, t, q in (
                ("rest", 0, REST),
                ("forehead", 11.5, salute),
                ("hold", 13.5, salute),
                ("rest", 25, REST),
            )
        ],
        "wave": wave(raised, AMPLITUDE, CYCLES),
    }
