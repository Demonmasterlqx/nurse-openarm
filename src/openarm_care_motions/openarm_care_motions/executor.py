"""Cancellable execution of one care motion.

Two layers with different coupling:

    plan(), stop_segment()   pure: numpy + existing trajectory/motions/safety,
                             no rclpy, unit-testable without ROS
    CareMotionExecutor       ROS: JTC and gripper action clients created once
                             and reused for every motion

player.py (CLI) and action_server.py both drive CareMotionExecutor; neither
contains its own goal-sending code any more.
"""

import time
from collections.abc import Callable
from dataclasses import dataclass
from itertools import count
from threading import Event

import numpy as np
from scipy.interpolate import BPoly

from .model import Model
from .motions import load
from .safety import SafetyCheck
from .trajectory import ACTION_PROFILES, LIMITS, SIDES, Trajectory, generate


@dataclass(frozen=True)
class Plan:
    name: str
    nominal: Trajectory  # speed_scale 1, checked
    path: Trajectory  # nominal.slowed(speed_scale), what is sent


def plan(
    model: Model,
    checker: SafetyCheck,
    name: str,
    side: str,
    speed_scale: float,
    current: np.ndarray,
    options: dict,
) -> Plan:
    """load(name, model, side=side, **options) -> generate(current, profile)
    -> checker.validate(nominal, name, entry=True) -> slowed(speed_scale).

    Same steps as the old player.play(); raises what those raise.
    `current` is the 16-vector JOINTS + FINGERS from /joint_states.
    """
    frames = load(name, model, side=side, **options)
    nominal = generate(frames, current=current, profile=ACTION_PROFILES[name])
    checker.validate(nominal, name, entry=True)
    return Plan(name, nominal, nominal.slowed(speed_scale))


def stop_segment(path: Trajectory, t: float, profile: str) -> Trajectory:
    """Controlled stop from the sampled state of `path` at time t.

    Match (q, v, a) at t for the 14 arm joints, ending at v = a = 0. Hold
    both fingers at their sampled positions and stop issuing finger targets.
    Duration is the smallest multiple of 0.05 s, at least 0.3 s, that
    keeps peak joint acceleration within LIMITS[profile]. The stop point is
    whatever that segment reaches; it is not pulled back to a keyframe.
    The segment starts at t, so it can replace the running goal seamlessly.
    """
    q, v, a = path.sample(t)
    v[14:] = a[14:] = 0
    if abs(a[:14]).max() > LIMITS[profile].acceleration:
        raise ValueError("initial acceleration exceeds the stopping limit")
    # Cubic velocity blends v and a to zero. Its quadratic acceleration
    # takes its extrema at the endpoints and at most one interior vertex.
    for steps in count(6):
        duration = steps * 0.05
        linear = -6 * v / duration - 4 * a
        quadratic = 6 * v / duration + 3 * a
        vertex = np.clip(
            np.divide(-linear, 2 * quadratic, out=np.zeros_like(v), where=quadratic != 0),
            0,
            1,
        )
        peak = abs(a + vertex * (linear + vertex * quadratic))
        if peak[:14].max() <= LIMITS[profile].acceleration:
            end = q + duration * v / 2 + duration**2 * a / 12
            zero = np.zeros_like(v)
            times = np.array([0.0, duration])
            return Trajectory(times, BPoly.from_derivatives(times, [[q, v, a], [end, zero, zero]]))


@dataclass(frozen=True)
class Progress:
    phase: str  # entering | executing | stopping
    progress: float
    elapsed: float


class CareMotionExecutor:
    """Owns the ROS clients; runs one motion at a time.

    __init__: require_kinematics; create both JTC FollowJointTrajectory clients
    and both GripperCommand clients once, wait for them (5 s), build Model and
    SafetyCheck once.

    run(): plan from the latest /joint_states, send both arm goals with one
    shared start stamp 0.75 s ahead, stream finger targets at 10 Hz as before,
    report Progress at 10 Hz via on_progress (phase "entering" until the entry
    segment ends, then "executing"). Arm acceptance is checked for both sides
    before anything else is sent; a single rejected side cancels the other.

    cancel(): may be called from another thread while run() is active. Sends
    stop_segment() as a new goal on both JTCs (preempting the running goals),
    stops sending finger targets, reports phase "stopping", and makes run()
    return CANCELED after both stop goals succeed. The motors stay enabled and
    holding; cancel never disables them.

    run() returns (error_code, message) with ExecuteCareMotion.Result codes.
    Plan/safety errors -> SAFETY_CHECK_FAILED (ValueError, RuntimeError from
    validate); controller failure -> CONTROLLER_FAILED; overrun of
    duration + 7 s -> TIMEOUT.
    """

    def __init__(self, node) -> None:
        from .motion_io import Controllers, require_kinematics

        self.node = node
        self.model = Model()
        require_kinematics(node, self.model)
        self.controllers = Controllers(node)
        self.checker = SafetyCheck(self.model)
        self._cancel = Event()

    def run(
        self,
        name: str,
        side: str,
        speed_scale: float,
        options: dict,
        on_progress: Callable[[Progress], None],
    ) -> tuple[int, str]:
        from openarm_control_msgs.action import ExecuteCareMotion

        self._cancel.clear()
        codes = ExecuteCareMotion.Result
        try:
            current = self.controllers.current_positions()
            try:
                motion = plan(self.model, self.checker, name, side, speed_scale, current, options)
            except RuntimeError as exc:
                return codes.SAFETY_CHECK_FAILED, str(exc)
            if self._cancel.is_set():
                return codes.CANCELED, "canceled before playback"
            stopped = self._play(motion, on_progress)
            return (codes.CANCELED, "motion stopped") if stopped else (codes.SUCCESS, "")
        except ValueError as exc:
            return codes.SAFETY_CHECK_FAILED, str(exc)
        except TimeoutError as exc:
            return codes.TIMEOUT, str(exc)
        except RuntimeError as exc:
            return codes.CONTROLLER_FAILED, str(exc)

    def _play(self, motion, on_progress):
        from action_msgs.msg import GoalStatus
        from control_msgs.action import FollowJointTrajectory
        from rclpy.duration import Duration

        from .motion_io import finger_events

        path = motion.path
        now = self.node.get_clock().now
        start = now() + Duration(seconds=0.75)
        arms = self.controllers.send_arms(path, start)
        events = iter(finger_events(path))
        event = next(events)
        grips = {}
        deadline = time.monotonic() + path.times[-1] + 7.0
        next_report = 0.0
        stopping = False
        try:
            while True:
                clock = time.monotonic()
                if clock > deadline:
                    raise TimeoutError("motion completion timed out")
                stamp = now()
                elapsed = max(0.0, (stamp - start).nanoseconds * 1e-9)
                t = min(elapsed, path.times[-1])
                if self._cancel.is_set() and not stopping:
                    stopping = True
                    progress = t / path.times[-1]
                    on_progress(Progress("stopping", progress, elapsed))
                    stop = stop_segment(path, t, ACTION_PROFILES[motion.name])
                    arms = self.controllers.send_arms(stop, stamp)
                    deadline = clock + stop.times[-1] + 7.0
                    event = None
                if clock >= next_report:
                    if stopping:
                        phase = "stopping"
                    else:
                        progress = t / path.times[-1]
                        phase = "entering" if t < path.times[1] else "executing"
                    on_progress(Progress(phase, progress, elapsed))
                    next_report = clock + 0.1
                for i, (_, future) in enumerate(arms):
                    if future.done():
                        r = future.result()
                        if (
                            r.status != GoalStatus.STATUS_SUCCEEDED
                            or r.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL
                        ):
                            raise RuntimeError(
                                f"{SIDES[i]} trajectory failed: {r.result.error_string}"
                            )
                for i, future in list(grips.items()):
                    if future.done():
                        r = future.result()
                        if r.status != GoalStatus.STATUS_SUCCEEDED or not (
                            r.result.reached_goal or r.result.stalled
                        ):
                            raise RuntimeError(f"{SIDES[i]} finger command failed: {r.result}")
                        del grips[i]
                if event and stamp >= start and t >= event[0]:
                    for i, target in event[1]:
                        grips[i] = self.controllers.finger(i, target)
                    event = next(events, None)
                if not event and not grips and all(f.done() for _, f in arms):
                    if not stopping:
                        on_progress(Progress("executing", 1.0, elapsed))
                        self.playback = start, path, [f.result() for _, f in arms]
                    return stopping
                time.sleep(0.01)
        finally:
            self.controllers.cancel_unfinished(arms)

    def cancel(self) -> None:
        self._cancel.set()
