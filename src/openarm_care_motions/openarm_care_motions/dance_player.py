"""Play one numbered dance or the whole program against the common ROS clock."""

import argparse
from contextlib import ExitStack
import errno
import json
from pathlib import Path
import signal
import socket
import sys
from tempfile import TemporaryDirectory
from threading import Event, Thread
from time import monotonic

from gi.repository import GLib
import rclpy
from std_srvs.srv import Trigger
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from .dance_audio import ScorePlayer
from .dances import DANCES, frames
from .executor import Playback, PlaybackCanceled
from .model import Model
from .motion_io import Controllers
from .safety import SafetyCheck
from .score import write_score


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dance", choices=[*sorted(DANCES), "all", "stop"])
    parser.add_argument("--speed-scale", choices=(0.5, 1.0), type=float, default=1.0)
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--headless-audio", action="store_true", help="clocked PCM test sink")
    output.add_argument("--device", default="default", help="ALSA playback device")
    parser.add_argument("--scores", type=Path, help="directory to retain the generated WAV files")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    numbers = sorted(DANCES) if args.dance == "all" else [args.dance]
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("dance_stop" if args.dance == "stop" else "dance_player")
    clock = node.get_clock()

    def log(event, **fields):
        print(
            json.dumps(
                dict(event=event, id=number, ros_ns=clock.now().nanoseconds, **fields),
                ensure_ascii=False,
            ),
            flush=True,
        )

    number = args.dance
    resources = ExitStack()
    try:
        if args.dance == "stop":
            client = node.create_client(Trigger, "/dance_show/stop")
            if not client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("no running dance player")
            reply = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, reply, timeout_sec=15.0)
            if not reply.done() or not reply.result().success:
                raise RuntimeError("stop request unconfirmed")
            log("stop_requested")
            return 0

        def request_stop(_, response):
            stop.set()
            response.success = True
            return response

        # An abstract Unix address has one owner across local processes, even during ROS discovery.
        owner = resources.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM))
        try:
            owner.bind(f"\0openarm-dance-{node.context.get_domain_id()}")
        except OSError as exc:
            if exc.errno == errno.EADDRINUSE:
                raise RuntimeError("another dance player owns this ROS domain") from exc
            raise
        stop_node = rclpy.create_node("dance_stop_service")
        resources.callback(stop_node.destroy_node)
        stop_node.create_service(Trigger, "/dance_show/stop", request_stop)
        listener = SingleThreadedExecutor(context=node.context)
        listener.add_node(stop_node)
        worker = Thread(target=listener.spin)
        worker.start()
        resources.callback(worker.join)
        resources.callback(listener.shutdown)
        if node.get_parameter("use_sim_time").value:
            raise ValueError("dance playback requires the running system ROS clock")
        check = SafetyCheck(Model())

        def validate(body, entry):
            if entry is not None:
                check.check_path(entry, "gesture", entry=True, tcp_accel_limit=2.0)
            metrics = check.check_path(body, "gesture", tcp_accel_limit=2.0)
            log("validated", **metrics)

        with TemporaryDirectory() as tmp, SingleThreadedExecutor(context=node.context) as executor:
            executor.add_node(node)
            io = Controllers(node, executor, require_controllers=True)
            directory = args.scores or Path(tmp)
            directory.mkdir(parents=True, exist_ok=True)
            prepared = {}
            for number in numbers:
                executor.spin_once(timeout_sec=0.0)
                if stop.is_set():
                    raise PlaybackCanceled("canceled during preparation")
                keys = frames(number)
                prepared[number] = (keys, write_score(number, directory, args.speed_scale))
                log(
                    "prepared",
                    speed_scale=args.speed_scale,
                    duration_s=keys[-1]["time"] / args.speed_scale,
                )
            for number in numbers:
                dance = DANCES[number]
                keys, wav = prepared[number]
                audio = ScorePlayer(
                    wav,
                    args.device,
                    args.headless_audio,
                    clock,
                    [(dance.seconds(b) / args.speed_scale, label) for b, label in dance.markers],
                    log,
                )
                fault = None
                approach_logged = False

                def canceled():
                    nonlocal fault
                    try:
                        audio.poll()
                    except RuntimeError as exc:
                        fault = exc
                    if stop.is_set() or fault:
                        audio.close()
                        return True
                    return False

                def report(update):
                    nonlocal approach_logged
                    if update.phase == "entering" and not approach_logged:
                        approach_logged = True
                        log("approach", progress=update.progress, elapsed=update.elapsed)
                    if update.phase == "stopping":
                        audio.close()
                        log("arm_stop_sent")

                try:
                    log(
                        "begin",
                        title=dance.title,
                        headless_audio=args.headless_audio,
                        speed_scale=args.speed_scale,
                    )
                    entry_speed = 0.5 if number == "02" else args.speed_scale
                    Playback(io, report, canceled, audio.start, validate).run_profile(
                        keys, "gesture", args.speed_scale, entry_speed
                    )
                    deadline = monotonic() + 0.5
                    while not audio.done:
                        if canceled():
                            raise PlaybackCanceled("stopped after arm arrival")
                        if monotonic() >= deadline:
                            raise RuntimeError("audio EOS missing after arm arrival")
                        io.spin()
                    log("complete")
                except PlaybackCanceled:
                    if fault:
                        raise fault
                    raise
                finally:
                    audio.close()
    except (GLib.Error, OSError, RuntimeError, ValueError, PlaybackCanceled) as exc:
        log("failed" if not isinstance(exc, PlaybackCanceled) else "canceled", message=str(exc))
        return 1
    finally:
        resources.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0
