"""Play one checked v1 gesture on the bimanual trajectory controllers."""

import argparse
from threading import Thread

import rclpy
from rclpy.executors import SingleThreadedExecutor

from openarm_control_msgs.action import ExecuteCareMotion

from .design import AMPLITUDE, CYCLES, HEIGHT, REACH
from .executor import CareMotionExecutor
from .motion_io import finger_events as finger_events
from .motion_io import positions as positions
from .motions import NAMES
from .trajectory import SIDES


def play(node, name, speed, options):
    motion = CareMotionExecutor(node)
    spin = SingleThreadedExecutor()
    spin.add_node(node)
    thread = Thread(target=spin.spin)
    thread.start()
    try:
        options = options.copy()
        code, message = motion.run(
            name, options.pop("side", "right"), speed, options, lambda _: None
        )
        if code != ExecuteCareMotion.Result.SUCCESS:
            raise RuntimeError(message)
        return motion.playback
    finally:
        spin.shutdown()
        thread.join()


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motion", choices=NAMES)
    parser.add_argument("--speed-scale", type=float, default=1.0)
    parser.add_argument("--side", choices=SIDES, default="right")
    parser.add_argument("--reach", type=float, default=REACH, help="handover TCP x in world metres")
    parser.add_argument(
        "--height", type=float, default=HEIGHT, help="handover TCP z in world metres"
    )
    parser.add_argument(
        "--amplitude",
        type=float,
        default=AMPLITUDE,
        help="wave forearm half-amplitude at J4 in rad",
    )
    parser.add_argument("--cycles", type=int, default=CYCLES)
    return vars(parser.parse_args())


def main():
    args = arguments()
    name = args.pop("motion")
    rclpy.init()
    node = rclpy.create_node("care_motion_player")
    try:
        play(node, name, args.pop("speed_scale"), args)
        print(f"{name} succeeded")
    except (ValueError, RuntimeError, TimeoutError) as exc:
        raise SystemExit(f"{name} failed: {exc}") from None
    finally:
        node.destroy_node()
        rclpy.shutdown()
