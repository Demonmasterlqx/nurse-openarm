"""Play one v1 care motion through the arm and gripper command topics."""

import argparse
from dataclasses import asdict
import json
import select
import signal
import sys
from threading import Event

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from .design import AMPLITUDE, CYCLES, HEIGHT, REACH
from .executor import Playback, PlaybackCanceled, PlaybackUnconfirmed
from .motion_io import Controllers
from .motions import NAMES, load
from .trajectory import SIDED, SIDES


def play(node, name, speed, side, on_progress=lambda _: None, canceled=lambda: False):
    options = {}
    defaults = {
        "wave": {"amplitude": AMPLITUDE, "cycles": CYCLES},
        "handover": {"height": HEIGHT, "reach": REACH},
    }
    for key, default in defaults.get(name, {}).items():
        options[key] = node.declare_parameter(f"{name}.{key}", default).value
    frames = load(name, side=side, **options)
    with SingleThreadedExecutor(context=node.context) as executor:
        executor.add_node(node)
        Playback(Controllers(node, executor), on_progress, canceled).run(
            frames, name, speed
        )


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motion", choices=NAMES)
    parser.add_argument("--speed-scale", type=float, default=1.0)
    parser.add_argument("--side", choices=SIDES)
    parser.add_argument(
        "--json", action="store_true", help="emit JSON lines; stdin EOF requests stop"
    )
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not 0 < args.speed_scale <= 1:
        parser.error("--speed-scale must be in (0, 1]")
    if args.motion in SIDED:
        args.side = args.side or "right"
    elif args.side:
        parser.error(f"--side applies only to {', '.join(SIDED)}")
    else:
        args.side = ""
    return args


def main():
    args = arguments()
    stop = Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("care_motion_player")

    def canceled():
        return stop.is_set() or (
            args.json and bool(select.select([sys.stdin], [], [], 0)[0])
        )

    def report(update):
        if args.json:
            print(json.dumps(asdict(update)), flush=True)

    try:
        play(node, args.motion, args.speed_scale, args.side, report, canceled)
        code, message = "ok", ""
    except PlaybackCanceled as exc:
        code, message = "canceled", str(exc)
    except PlaybackUnconfirmed as exc:
        code, message = "unconfirmed", str(exc)
    except (TimeoutError, RuntimeError, ValueError) as exc:
        code, message = "failed", str(exc)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if args.json:
        print(json.dumps(dict(result=code, message=message)), flush=True)
    else:
        print(
            f"{args.motion}: {message or 'succeeded'}",
            file=sys.stdout if code == "ok" else sys.stderr,
        )
    return 0 if code == "ok" else 1
