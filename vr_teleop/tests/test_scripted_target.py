# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from unittest.mock import Mock

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from std_msgs.msg import Bool

from openarm_vr_ik.mapping import Gripper, SIDES
from openarm_vr_ik.scripted_target import ScriptedTarget
from test_model_consistency import kin_for, V1_XML


def test_circle_restarts_at_first_measurement_after_each_engagement(monkeypatch):
    node = ScriptedTarget.__new__(ScriptedTarget)
    node.kin = kin_for(V1_XML)
    node.feedback_sub = None
    monkeypatch.setattr(node, "subscribe_joint_states", Mock())
    monkeypatch.setattr(node, "destroy_subscription", Mock())
    node.grippers = {s: Gripper(0.044, 0.044) for s in SIDES}
    node.targets = {s: Mock() for s in SIDES}
    clock = Mock()
    clock.now.return_value.to_msg.return_value = Time()
    monkeypatch.setattr(ScriptedTarget, "get_clock", lambda self: clock)
    now = Mock(return_value=1.0)
    monkeypatch.setattr("openarm_vr_ik.scripted_target.time.monotonic", now)
    q = np.zeros((2, 8))
    for angle in (0.3, 0.8):
        node.engagement(Bool(data=False))
        node.measurement(q.copy())
        node.tick()
        node.engagement(Bool(data=True))
        node.measured_at = now.return_value - 0.01
        node.measurement(q.copy())
        assert node.starts is None
        node.measured_at = now.return_value
        q[:, 3] = angle
        q[:, 7] = angle * 0.04
        node.measurement(q.copy())
        now.return_value += 1.5  # Quarter circle after the new measurement.
        node.tick()
        for side, pose in zip(SIDES, node.kin.fk_bimanual(*q)):
            msg = node.targets[side].publish.call_args.args[0]
            p = msg.pose.position
            np.testing.assert_allclose([p.x, p.y, p.z], pose[:3] + [0.008, 0.008, 0])
            phase = np.arccos(1 - 2 * angle * 0.04 / 0.044)
            np.testing.assert_allclose(
                msg.gripper, 0.022 * (1 - np.cos(phase + np.pi / 2))
            )


def test_smoke_detects_idle_transition_reference_gap_and_late_hold():
    from check_scripted import check_loss_delay, check_tracking

    refs = {s: [0.04, 0.09, 0.15] for s in SIDES}
    with pytest.raises(AssertionError, match="left tracking"):
        check_tracking([(0.0, True), (0.1, False), (0.11, True)], refs, [], 0.0, 0.2)
    with pytest.raises(AssertionError, match="reference gap"):
        check_tracking([(0.0, True)], {"right": [0.05]}, [], 0.0, 0.2)
    check_tracking([(0.0, True)], refs, [-0.1], 0.0, 0.2)
    with pytest.raises(AssertionError, match="JTC cancel"):
        check_tracking([(0.0, True)], refs, [0.1], 0.0, 0.2)
    with pytest.raises(AssertionError, match="lost source"):
        check_loss_delay(5.0, 5.25)


def test_smoke_checks_hardware_before_enabling_or_launching(monkeypatch, tmp_path):
    import check_scripted

    node = Mock()
    monkeypatch.setattr(
        check_scripted,
        "wait_for_chain",
        Mock(side_effect=RuntimeError("expected GenericSystem")),
    )
    launch = Mock()
    monkeypatch.setattr(check_scripted.subprocess, "Popen", launch)
    with pytest.raises(RuntimeError, match="GenericSystem"):
        check_scripted.check(node, tmp_path / "script.log", "v1.0")
    node.create_publisher.assert_not_called()
    launch.assert_not_called()


def test_hold_requires_applied_arm_and_gripper_references():
    from check_scripted import adopted_hold

    arms = {"ik": [(1.0, [0.1]), (1.1, [0.1])], "gateway": [(1.2, [0.3])]}
    fingers = {"ik": [(1.1, 0.04)], "gateway": [(1.2, 0.03)]}
    states = [(1.21, [0.3], 0.2), (1.22, [0.3], 0.0)]
    grips = [(1.21, 0.03, 0.05)]
    assert adopted_hold(1.05, arms, fingers, states, grips) is None
    grips.append((1.25, 0.03, 0.03))
    assert adopted_hold(1.05, arms, fingers, states, grips) == 1.25


def test_ik_hold_cannot_mask_missing_gateway_gripper():
    from check_scripted import adopted_hold

    arms = {"ik": [(1.0, [0.1]), (1.1, [0.1])], "gateway": [(1.2, [0.1])]}
    fingers = {"ik": [(1.1, 0.04)], "gateway": [(0.5, 0.04)]}
    states = [(1.22, [0.1], 0.0)]
    grips = [(1.22, 0.04, 0.04)]
    assert adopted_hold(1.05, arms, fingers, states, grips) == 1.22
    assert adopted_hold(1.05, arms, fingers, states, grips, ("gateway",)) is None
    fingers["gateway"].append((1.20, 0.04))
    assert adopted_hold(1.05, arms, fingers, states, grips, ("gateway",)) == 1.22


def test_action_does_not_write_on_late_grant(monkeypatch):
    import check_scripted

    client = Mock()
    monkeypatch.setattr(check_scripted, "ActionClient", Mock(return_value=client))
    clock = Mock()
    clock.monotonic.side_effect = [1.0, 6.01]
    monkeypatch.setattr(check_scripted, "time", clock)
    monkeypatch.setattr(check_scripted, "result", Mock(return_value=Mock(granted=True)))
    with pytest.raises(TimeoutError, match="lease expired before goal"):
        check_scripted.check_action(Mock(), [(1.0, np.zeros((2, 8)))])
    client.send_goal_async.assert_not_called()


def test_observer_distinguishes_identical_points_and_cancel_all():
    import signal
    import subprocess
    import time
    from pathlib import Path

    from action_msgs.srv import CancelGoal
    from ament_index_python.packages import get_package_prefix
    import rclpy
    from rclpy.qos import QoSProfile
    from rclpy.service_introspection import ServiceIntrospectionState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init()
    gateway = rclpy.create_node("command_gateway")
    ik = rclpy.create_node("openarm_vr_ik")
    service = (
        "/right_joint_trajectory_controller/follow_joint_trajectory/_action/cancel_goal"
    )
    topic = "/right_joint_trajectory_controller/joint_trajectory"
    pubs = [n.create_publisher(JointTrajectory, topic, 10) for n in (ik, gateway)]
    client = gateway.create_client(CancelGoal, service)
    client.configure_introspection(
        gateway.get_clock(), QoSProfile(depth=10), ServiceIntrospectionState.CONTENTS
    )
    ik.create_service(CancelGoal, service, lambda req, res: res)
    seen = {w: [] for w in ("ik", "gateway", "cancel")}
    for name in seen:
        gateway.create_subscription(
            Time if name == "cancel" else JointTrajectory,
            f"/vr_command_observer/right/{name}",
            seen[name].append,
            10,
        )
    executable = (
        Path(get_package_prefix("openarm_vr_ik")) / "lib/openarm_vr_ik/observe_commands"
    )
    observer = subprocess.Popen([executable])
    try:
        end = time.monotonic() + 8
        point = JointTrajectoryPoint(positions=[0.3] * 7)
        msg = JointTrajectory(points=[point])
        executor = rclpy.get_global_executor()
        executor.add_node(ik)
        executor.add_node(gateway)
        next_send = 0
        while time.monotonic() < end and not all(seen.values()):
            if time.monotonic() >= next_send:
                if seen["gateway"] and seen["cancel"]:
                    pubs[0].publish(msg)
                else:
                    assert not seen["ik"], "gateway hold counted as IK motion"
                    pubs[1].publish(msg)
                    if client.service_is_ready():
                        client.call_async(CancelGoal.Request())
                next_send = time.monotonic() + 0.1
            executor.spin_once(timeout_sec=0.02)
        assert all(seen.values()) and client.service_is_ready()
        assert all(seen[w][-1].points == [point] for w in ("ik", "gateway"))
    finally:
        observer.send_signal(signal.SIGINT)
        observer.wait(timeout=5)
        ik.destroy_node()
        gateway.destroy_node()
        rclpy.shutdown()
