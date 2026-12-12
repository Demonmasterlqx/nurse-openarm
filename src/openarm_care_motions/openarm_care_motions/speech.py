"""Small, single-arm offsets from a measured parked pose. Never enter a pose."""

import select
import sys
from time import monotonic

import numpy as np
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor

from .design import REST
from .executor import Playback, PlaybackCanceled, PlaybackUnconfirmed, arrival_error
from .model import Model
from .motion_io import Controllers
from .safety import SafetyCheck
from .speech_guard import SpeechGuard
from .trajectory import MIRROR, SIDES


GESTURES = {
    "speech_beat": (0.62, 0.00, 0.76, [-0.077, 0.019, 0, 0.100, 0.010, 0.006, -0.010]),
    "speech_open": (0.81, 0.14, 0.94, [-0.061, 0.053, 0.025, 0.080, 0.146, -0.025, -0.025]),
    "speech_ease": (0.82, 0.18, 1.02, [-0.075, -0.037, -0.032, 0.095, -0.085, 0.030, -0.020]),
}
PARKED = (np.zeros(14), np.r_[REST * MIRROR, REST])
PARK_TOLERANCE = 0.01
START_SPEED = 0.02


def frames(name, side, start):
    if not any(abs(start - pose).max() <= PARK_TOLERANCE for pose in PARKED):
        raise ValueError("speech requires both arms parked at home or rest")
    outward, hold, release, offset = GESTURES[name]
    peak = start.copy()
    if side == "left":
        peak[:7] += MIRROR * offset
    else:
        peak[7:] += offset

    def key(label, time, pose):
        return dict(label=label, time=time, stop=True, left=pose[:7].tolist(), right=pose[7:].tolist())

    keys = [key("start", 0, start), key(name, outward, peak)]
    if hold:
        keys.append(key("settle", outward + hold, peak))
    keys.append(key("return", outward + hold + release, start))
    return keys


def validate(check, body, entry):
    if entry is not None:
        raise ValueError("speech cannot reposition the arms")
    metrics = check.check_path(body, "near_person", tcp_accel_limit=0.45)
    if metrics["gap"] < 0.40 or metrics["tcp_speed"] > 0.10:
        raise ValueError("speech clearance or TCP speed outside envelope")
    tips = [f"openarm_{side}_hand_tcp" for side in SIDES]
    for pose in check.model.fk(body.spline(body.grid()), tips).values():
        displacement = pose[:, :3, 3] - pose[0, :3, 3]
        if (np.linalg.norm(displacement, axis=1).max() > 0.04
                or displacement[:, 0].max() > 1e-6 or pose[:, 2, 2].max() > -0.9):
            raise ValueError("speech hand path outside the parked workspace")
    return metrics


def play_speech(node, speed, report, canceled, stop):
    check = SafetyCheck(Model())
    print('{"ready":true}', flush=True)
    while not select.select([sys.stdin], [], [], 0.2)[0]:
        if stop.is_set():
            raise PlaybackCanceled("speech standby ended")
    lease = sys.stdin.readline()
    if not lease or canceled():
        raise PlaybackCanceled("speech playback ended before startup")
    name, side, expires = lease.split()
    deadline = float(expires)
    if name not in GESTURES or side not in SIDES or not 0 < deadline - monotonic() <= 3.0:
        raise PlaybackCanceled("invalid or expired speech playback lease")
    with SingleThreadedExecutor(context=node.context) as executor:
        executor.add_node(node)
        lost = dispatched = False

        def interrupt():
            nonlocal lost
            lost = True

        guard = SpeechGuard(node, interrupt)
        io = Controllers(node, executor, require_controllers=True)

        def refresh():
            for _ in node.subscriptions:
                executor.spin_once(timeout_sec=0)

        def owns_topics():
            for publisher in io.arms:
                writers = node.get_publishers_info_by_topic(publisher.topic_name)
                if [w.node_name for w in writers if w.node_name != "openarm_vr_ik"] != [node.get_name()]:
                    return False
            return True

        def stopping():
            if not dispatched:
                return canceled() or lost or monotonic() >= deadline
            if not guard.ready() or io.observation(io.clock.now()) is None:
                refresh()
            if guard.taken_over():
                raise PlaybackUnconfirmed("another controller owns the arms")
            if canceled():
                reason = "playback lease revoked"
            elif lost or not guard.ready():
                reason = "drive or controller interlock"
            elif io.observation(io.clock.now()) is None:
                reason = io.feedback_problem
            else:
                return False
            node.get_logger().info(f"Stopping speech: {reason}")
            if not owns_topics():
                raise PlaybackUnconfirmed("another trajectory publisher is present at stop")
            return True

        while not guard.ready():
            if stopping():
                raise PlaybackCanceled("speech window closed before drive confirmation")
            io.spin()

        def start():
            nonlocal dispatched
            refresh()
            if not owns_topics():
                raise PlaybackCanceled("another trajectory publisher is present")
            sample = io.observation(io.clock.now())
            if sample is None or arrival_error(sample[1], sample[2], initial, 0.003, START_SPEED):
                raise PlaybackCanceled("speech start changed during validation")
            if stopping() or not guard.ready():
                raise PlaybackCanceled("speech permission withdrawn")
            dispatched = True
            return io.clock.now() + Duration(seconds=0.25)

        player = Playback(io, report, stopping, start, lambda body, entry: validate(check, body, entry))
        _, initial, velocity = player.ready_sample()
        if abs(velocity).max() > START_SPEED:
            raise PlaybackCanceled("arms are moving")
        try:
            player.run_profile(frames(name, side, initial), "near_person", speed)
        except (TimeoutError, RuntimeError, ValueError) as exc:
            if dispatched:
                raise PlaybackUnconfirmed(str(exc)) from exc
            raise
