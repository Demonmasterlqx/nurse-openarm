"""Plan and execute one cancellable v1 care motion."""

import time
from collections.abc import Callable
from dataclasses import dataclass
from itertools import count

import numpy as np
from scipy.interpolate import BPoly

from openarm_mit_bringup.robot_model import Model, online_model
from .motions import load
from .safety import SafetyCheck
from .trajectory import ACTION_PROFILES, LIMITS, SIDES, Trajectory, generate


@dataclass(frozen=True)
class Plan:
    name: str
    path: Trajectory
    segments: tuple[tuple[str, int, int], ...]


def plan(
    model: Model,
    checker: SafetyCheck,
    name: str,
    side: str,
    speed_scale: float,
    current: np.ndarray,
    options: dict,
) -> Plan:
    frames = load(name, model, side=side, **options)
    nominal = generate(frames, current=current, profile=ACTION_PROFILES[name])
    checker.validate(nominal, name, entry=True)
    # The entry point precedes the named frames. At each handover boundary
    # both arms are at rest; the following segment is not queued in the JTC.
    starts = [("approach", 0)]
    if name == "handover":
        barriers = {"wait": "open", "release": "withdraw"}
        starts.extend(
            (barriers[f["label"]], i) for i, f in enumerate(frames, 1) if f["label"] in barriers
        )
    ends = [i for _, i in starts[1:]] + [len(frames)]
    segments = tuple((stage, a, b) for (stage, a), b in zip(starts, ends))
    path = nominal.slowed(speed_scale)
    # Slowing preserves the spatial sampling grid; compute each stop at actual speed.
    samples = nominal.grid() / speed_scale
    for group in np.array_split(samples, (len(samples) + 31) // 32):
        positions, stamps = [], []
        for t in group:
            stop = stop_segment(path, t, ACTION_PROFILES[name])
            grid = stop.grid()
            q = stop.spline(grid)
            checker.check_stop_bounds(q, entry=t < path.times[1])
            positions.append(q)
            stamps.append(t + grid)
        checker.check_collisions(np.concatenate(positions), np.concatenate(stamps))
    return Plan(name, path, segments)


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
    def __init__(self, node) -> None:
        from .motion_io import Controllers

        self.node = node
        self.model = online_model(node)
        if "openarm_left_hand_tcp" not in self.model.chains:
            raise ValueError("care motions require the v1 parallel grippers and hand TCPs")
        self.controllers = Controllers(node)
        self.checker = SafetyCheck(self.model)

    def run(
        self,
        name: str,
        side: str,
        speed_scale: float,
        options: dict,
        on_progress: Callable[[Progress], None],
        is_canceled: Callable[[], bool],
        owns_control: Callable[[], bool],
    ) -> tuple[int, str]:
        from openarm_control_msgs.action import ExecuteCareMotion
        from openarm_mit_bringup.motion_clients import common_start, LeaseLost
        from openarm_mit_bringup.robot_model import FINGER_TOLERANCE, POSE_TOLERANCE

        codes = ExecuteCareMotion.Result
        try:
            self.controllers.require_impedance()
            current = self.controllers.current_positions(check_fingers=True)
            try:
                motion = plan(self.model, self.checker, name, side, speed_scale, current, options)
            except RuntimeError as exc:
                return codes.SAFETY_CHECK_FAILED, str(exc)
            for stage, a, b in motion.segments:
                times = motion.path.times[a : b + 1] - motion.path.times[a]
                path = Trajectory(times, BPoly(motion.path.spline.c[:, a:b], times))
                measured = self.controllers.current_positions(check_fingers=(stage == "approach"))
                first = path.spline(0)
                if max(abs(measured[:14] - first[:14])) > POSE_TOLERANCE:
                    raise ValueError("measured arm pose differs from segment start")
                if stage == "approach" and max(abs(measured[14:] - first[14:])) > FINGER_TOLERANCE:
                    raise ValueError("measured finger pose differs from planned start")
                if stage == "open":
                    finger = SIDES.index(side) + 14
                    coeff = path.spline.c.copy()
                    target = path.spline(path.times[-1])[finger]
                    if measured[finger] > target:
                        raise ValueError("measured opening exceeds handover target")
                    # At this barrier the hand is at rest. The release spline has zero
                    # endpoint derivatives, so its Bernstein weights are monotone.
                    coeff[:3, :, finger] = measured[finger]
                    path = Trajectory(times, BPoly(coeff, times))
                    grid = path.grid()
                    self.checker.check_collisions(path.spline(grid), grid)
                if stage == "withdraw":
                    finger = SIDES.index(side) + 14
                    if abs(measured[finger] - first[finger]) > FINGER_TOLERANCE:
                        raise RuntimeError(f"{side} finger did not open at delivery pose")
                self.controllers.require_impedance()
                if not owns_control():
                    return codes.NOT_OWNER, "control lease lost"
                if is_canceled():
                    return codes.CANCELED, "canceled before segment start"
                start = common_start(self.node.get_clock())
                if stage == "approach":
                    origin = start
                if self._play(
                    path,
                    motion,
                    stage,
                    motion.path.times[a],
                    start,
                    origin,
                    on_progress,
                    is_canceled,
                    owns_control,
                    opening_finger=SIDES.index(side) if stage == "open" else None,
                ):
                    return codes.CANCELED, "motion stopped"
            return codes.SUCCESS, ""
        except ValueError as exc:
            return codes.SAFETY_CHECK_FAILED, str(exc)
        except TimeoutError as exc:
            return codes.TIMEOUT, str(exc)
        except LeaseLost as exc:
            return codes.NOT_OWNER, str(exc)
        except RuntimeError as exc:
            return codes.CONTROLLER_FAILED, str(exc)

    def _play(
        self, path, motion, stage, offset, start, origin, on_progress, is_canceled, owns_control,
        opening_finger=None
    ):
        from action_msgs.msg import GoalStatus
        from control_msgs.action import FollowJointTrajectory
        from openarm_mit_bringup.motion_clients import LeaseLost
        from .motion_io import POSE_TOLERANCE, finger_events

        now = self.node.get_clock().now
        total = motion.path.times[-1]
        arms = self.controllers.send_arms(path, start, owns_control)
        events = iter(finger_events(path))
        if stage == "withdraw":
            next(events)  # Opening has already been measured at the barrier.
        event = next(events, None)
        if opening_finger is not None:
            event = (0., [event[1][opening_finger]])
        grips = {}
        deadline = time.monotonic() + path.times[-1] + 7.0
        next_report = 0.0
        stopping = False
        while True:
            clock = time.monotonic()
            if clock > deadline:
                raise TimeoutError("motion completion timed out")
            if not owns_control():
                raise LeaseLost("control lease lost")
            self.controllers.require_impedance()
            stamp = now()
            elapsed = max(0.0, (stamp - start).nanoseconds * 1e-9)
            since_start = max(0.0, (stamp - origin).nanoseconds * 1e-9)
            t = min(elapsed, path.times[-1])
            if is_canceled() and not stopping:
                if stamp < start:
                    return True
                stopping = True
                progress = (offset + t) / total
                on_progress(Progress("stopping", progress, since_start))
                stop = stop_segment(path, t, ACTION_PROFILES[motion.name])
                for grip in grips.values():
                    grip.cancel()
                arms = self.controllers.send_arms(stop, None, owns_control)
                grips.clear()
                deadline = clock + stop.times[-1] + 7.0
                event = None
            if clock >= next_report:
                if stopping:
                    label = "stopping"
                else:
                    progress = (offset + t) / total
                    label = "entering" if offset + t < motion.path.times[1] else "executing"
                on_progress(Progress(label, progress, since_start))
                next_report = clock + 0.1
            for i, ticket in enumerate(arms):
                r = ticket.poll()
                if r is not None:
                    if (
                        r.status != GoalStatus.STATUS_SUCCEEDED
                        or r.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL
                    ):
                        raise RuntimeError(
                            f"{SIDES[i]} trajectory failed: {r.result.error_string}"
                        )
            for i, ticket in list(grips.items()):
                r = ticket.poll()
                if r is not None:
                    if stage == "open" and r.result.stalled and not r.result.reached_goal:
                        # A terminal stalled goal still drives its last target. Hold the
                        # measured opening before returning control to the manager.
                        if owns_control():
                            grips[i] = self.controllers.finger(i, r.result.position)
                        raise RuntimeError(f"{SIDES[i]} finger stalled while opening")
                    if r.status != GoalStatus.STATUS_SUCCEEDED or not (
                        r.result.reached_goal or r.result.stalled
                    ):
                        raise RuntimeError(f"{SIDES[i]} finger command failed: {r.result}")
                    del grips[i]
            if event and stamp >= start and t >= event[0] and all(i not in grips for i, _ in event[1]):
                if stage == "open":
                    measured = self.controllers.current_positions()
                    if max(abs(measured[:14] - path.spline(t)[:14])) > POSE_TOLERANCE:
                        raise RuntimeError("arms moved away from delivery pose")
                for i, target in event[1]:
                    if is_canceled() or not owns_control():
                        break
                    grips[i] = self.controllers.finger(i, target)
                else:
                    event = next(events, None)
            if not event and not grips and all(ticket.terminal() for ticket in arms):
                if not stopping:
                    on_progress(
                        Progress("executing", (offset + path.times[-1]) / total, since_start)
                    )
                return stopping
            time.sleep(0.01)
