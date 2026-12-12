"""Check topic playback, arrival timeout and Ctrl+C on two GenericSystems."""

import json
import signal
import subprocess
from pathlib import Path

from ament_index_python.packages import get_package_prefix
import numpy as np
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from openarm_care_motions.trajectory import JOINTS, SIDES
from openarm_mit_bringup.robot_model import joint_values
from openarm_mit_bringup.smoke_common import run_smoke, until, wait_for_chain


def check(node):
    wait_for_chain(node)
    observations, commands = [], {s: [] for s in (*SIDES, "disconnected")}
    player = (
        Path(get_package_prefix("openarm_care_motions"))
        / "lib/openarm_care_motions/care_motion_player"
    )

    def observe(msg):
        observations.append(
            (
                Time.from_msg(msg.header.stamp).nanoseconds,
                joint_values(msg.name, msg.position, JOINTS),
                joint_values(msg.name, msg.velocity, JOINTS),
            )
        )

    node.create_subscription(
        JointState, "/joint_states", observe, qos_profile_sensor_data
    )

    def record(side, forward=None):
        def callback(msg, info):
            commands[side].append((msg, info["source_timestamp"]))
            if forward is not None:
                forward.publish(msg)

        return callback

    # The relay is the player's only arm subscriber. It records the first command
    # even if the physical JTC is discovered before the test observer.
    remaps = []
    for side in SIDES:
        command = f"/{side}_joint_trajectory_controller/joint_trajectory"
        relay = f"/care_test/{side}"
        forward = node.create_publisher(JointTrajectory, command, 10)
        node.create_subscription(JointTrajectory, relay, record(side, forward), 10)
        until(
            node,
            f"waiting for {side} JTC",
            lambda: forward.get_subscription_count() > 0,
        )
        remaps.extend(["-r", f"{command}:={relay}"])
    node.create_subscription(
        JointTrajectory, "/disconnected_arm", record("disconnected"), 10
    )

    def run(*args, interrupt=False, disconnected=False):
        for log in commands.values():
            log.clear()
        observations.clear()
        routes = remaps.copy()
        if disconnected:
            routes[-1] = routes[-1].split(":=")[0] + ":=/disconnected_arm"
        with subprocess.Popen(
            [player, *args, "--ros-args", *routes],
            stdin=subprocess.PIPE if "--json" in args else None,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        ) as process:
            try:
                if interrupt:

                    def running():
                        if not commands["left"]:
                            return False
                        stamp = commands["left"][0][0].header.stamp
                        return (
                            node.get_clock().now() - Time.from_msg(stamp)
                        ).nanoseconds > 500_000_000

                    until(node, "waiting for playback", running)
                    if process.stdin:
                        process.stdin.close()
                    else:
                        process.send_signal(signal.SIGINT)
                until(
                    node,
                    "waiting for player result",
                    lambda: process.poll() is not None,
                    timeout=40,
                )
                output = process.stdout.read()
                print(output, flush=True)
                return process.returncode, output
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    process.wait(timeout=5)

    code, output = run("wave", interrupt=True)
    assert code and "motion stopped" in output
    assert all(
        len(commands[s]) == 2 and len(commands[s][0][0].points) == 2 for s in SIDES
    )

    code, output = run("wave", disconnected=True)
    assert code and "entering timed out: openarm_right_joint" in output
    assert (
        len(commands["left"]) == len(commands["disconnected"]) == 1
        and not commands["right"]
    )

    code, output = run("salute", "--side", "left")
    assert code == 0, output
    arms = [commands[s] for s in SIDES]
    assert all(len(c) == 2 for c in arms), [[len(m.points) for m, _ in c] for c in arms]
    for (left, _), (right, _) in zip(*arms):
        assert left.header.stamp == right.header.stamp
    entry = arms[0][0][0]
    assert len(entry.points) == 2
    end = (
        Time.from_msg(entry.header.stamp)
        + Duration.from_msg(entry.points[-1].time_from_start)
    ).nanoseconds
    body_sent = min(c[1][1] for c in arms)
    target = np.concatenate([c[0][0].points[-1].positions for c in arms])
    assert any(
        end <= stamp <= body_sent and max(abs(q - target)) <= 0.1 and max(abs(v)) <= 0.1
        for stamp, q, v in observations
    )

    code, output = run("salute", "--speed-scale", "0.5", interrupt=True)
    assert code and "motion stopped" in output
    for side in SIDES:
        (body, _), (stop, _) = commands[side]
        assert len(body.points) > 2 and len(stop.points) == 2
    code, output = run("wave", "--json", interrupt=True)
    events = [json.loads(line) for line in output.splitlines()]
    assert code and events[-1]["result"] == "canceled"
    assert all(len(commands[side]) == 2 for side in SIDES)
    print(
        "PASS: one-sided timeout, measured salute entry, Ctrl+C and JSON stdin stop",
        flush=True,
    )


if __name__ == "__main__":
    run_smoke(
        "openarm_mit.bimanual.launch.py",
        193,
        __doc__,
        check,
        launch_args=["vr_ik:=false", "camera:=false"],
    )
