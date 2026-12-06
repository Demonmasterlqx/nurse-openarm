"""Cartesian design targets in base_footprint metres and reproducible right-arm IK."""

import numpy as np
from scipy.optimize import least_squares

from .trajectory import MARGIN, MIRROR, OPEN

REST = np.array([0.08, 0.14, 0.0, 0.22, 0.0, 0.0, 0.0])
REACH, HEIGHT = 0.48, 1.02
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
        solve(model, [x, -0.18, height], [1, 0, 0], [0, 0, 1], seed) for x in (reach - 0.10, reach)
    ]
    carry = solve(model, [0.20, -0.32, 0.43], seed=0.7 * REST + 0.3 * pre)
    lift = solve(model, [reach - 0.16, -0.27, (height + 0.43) / 2], seed=0.35 * REST + 0.65 * pre)
    return [
        frame(label, t, pose, both=False, grip=g, stop=label not in ("carry", "lift"))
        for label, t, pose, g in (
            ("rest_holding", 0, REST, 0.0),
            ("carry", 2.30, carry, 0.0),
            ("lift", 5.15, lift, 0.0),
            ("present", 7.6, pre, 0.0),
            ("offer", 10.4, give, 0.0),
            ("wait", 11.4, give, 0.0),
            ("release", 12.9, give, OPEN),
            ("pause", 13.7, give, OPEN),
            ("back", 15.8, pre, OPEN),
            ("lift", 18.25, lift, OPEN),
            ("carry", 21.10, carry, OPEN),
            ("withdraw", 23.4, REST, OPEN),
            ("rest_holding", 24.6, REST, 0.0),
        )
    ]


def wave(model, amplitude, cycles):
    if not np.isfinite(amplitude) or amplitude <= 0 or cycles < 1:
        raise ValueError("wave amplitude and cycle count must be positive")
    center = solve(
        model,
        [0.14, -0.47, 1.20],
        [0, 0, 1],
        [-1, 0, 0],
        seed=[0.57, 0.63, 0.83, 1.85, 0.93, 0.42, 0.22],
    )
    swing = amplitude * np.array([0, 0, -1, 1, 0, 0.7, 0])
    outside = center - swing
    via = solve(model, [0.25, -0.43, 0.69], seed=(REST + outside) / 2)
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


def overstep(model):
    # Solve both hands with the right chain, then reflect the supporting arm.
    raise_active = solve(
        model, [0.28, -0.64, 0.92], seed=[-0.41, 1.46, 0.59, 1.26, -0.55, 0.33, -0.73]
    )
    raise_other = solve(
        model, [0.52, -0.28, 0.88], seed=[1.01, 0.18, -0.16, 0.33, -0.64, -0.33, 0.73]
    )
    tilt = np.deg2rad(18)
    under = solve(
        model, [0.386, -0.058, 0.915], normal=[np.cos(tilt), 0, np.sin(tilt)],
        seed=[1.8, 0.4, -1.32, 1.14, 1.55, -0.71, -1.59],
    )
    upper_fist = solve(
        model, [0.375, -0.065, 1.005], [0, 0.23, 0.973],
        seed=[0.925, 0.064, -0.56, 0.646, 0.26, -0.345, 1.55],
    )
    over = solve(
        model, [0.319, -0.10, 1.039], [-0.152, 0.048, 0.987], [-0.980, 0.120, -0.157],
        seed=[0.69, 0, -0.133, 1.25, -0.01, -0.23, 1.47],
    )
    lower_fist = solve(
        model, [0.376, -0.055, 0.930], [0.3, 0.21, -0.93],
        seed=[1.92, 0.37, -1.43, 1.15, -1.46, 0.77, 1.57],
    )
    frames = []
    for label, time, active, other in (
        ("rest", 0, REST, REST),
        ("raise", 3.3, raise_active, raise_other),
        ("under", 7.6, under, upper_fist),
        ("hold_under", 8.2, under, upper_fist),
        ("over", 13, over, lower_fist),
        ("hold_over", 15, over, lower_fist),
        ("raise", 18.1, raise_active, raise_other),
        ("rest", 21.4, REST, REST),
    ):
        f = frame(label, time, active, stop=label != "raise")
        f["left"] = np.round(MIRROR * other, 6).tolist()
        f["grippers"][0] = OPEN if label == "rest" else 0.0
        frames.append(f)
    return frames


def design(model):
    welcome = solve(
        model,
        [0.30, -0.57, 0.93],
        np.array([0.8, -0.5, 0.3]) / np.linalg.norm([0.8, -0.5, 0.3]),
        seed=np.array([-0.1, 0.6, 0.8, 1.6, 0.0, 0.1, 0.0]),
    )
    embrace = solve(
        model,
        [0.38, -0.20, 0.93],
        [0.6, 0.8, 0],
        seed=np.array([0.7, 1.0, -0.4, 1.0, -0.6, 0.1, 1.4]),
    )
    tilt, slant = np.deg2rad([15, 20])
    salute = solve(
        model,
        [0.16, -0.18, 1.13],
        [np.sin(tilt) * np.sin(slant), np.cos(slant), np.cos(tilt) * np.sin(slant)],
        [-np.cos(tilt), 0, np.sin(tilt)],
        seed=[0.32, 1.30, 0.50, 2.15, 0.86, 0.71, 0.44],
    )
    welcome_via = solve(model, [0.29, -0.46, 0.57], seed=(REST + welcome) / 2)
    elbow_out = solve(model, [0.22, -0.38, 0.50], seed=0.7 * REST + 0.3 * salute)
    fold = solve(model, [0.28, -0.36, 0.925], seed=0.35 * REST + 0.65 * salute)
    return {
        "hug": [
            frame(label, t, q, stop=stop)
            for label, t, q, stop in (
                ("rest", 0, REST, True),
                ("elbow_out", 2.65, welcome_via, False),
                ("welcome", 5.3, welcome, True),
                ("embrace", 10.3, embrace, True),
                ("hold", 13.3, embrace, True),
                ("reopen", 17.5, welcome, True),
                ("elbow_out", 20.15, welcome_via, False),
                ("rest", 22.8, REST, True),
            )
        ],
        "handover": handover(model, REACH, HEIGHT),
        "overstep": overstep(model),
        "salute": [
            frame(label, t, q, both=False, stop=stop)
            for label, t, q, stop in (
                ("rest", 0, REST, True),
                ("elbow_out", 1.25, elbow_out, False),
                ("fold", 2.47, fold, False),
                ("forehead", 3.8, salute, True),
                ("hold", 5.8, salute, True),
                ("fold", 7.13, fold, False),
                ("elbow_out", 8.35, elbow_out, False),
                ("rest", 9.6, REST, True),
            )
        ],
        "wave": wave(model, AMPLITUDE, CYCLES),
    }
