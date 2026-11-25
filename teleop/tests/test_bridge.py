# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pyarrow as pa
import pytest

from openarm_webxr_teleop.mapping import Gripper
from openarm_webxr_teleop.ros2_bridge import Bridge


def test_seed_ik_once_before_releasing_target_ticks(monkeypatch):
    ticks = {"type": "INPUT", "id": "tick", "value": pa.array([])}
    ready = {"type": "INPUT", "id": "ik_status", "value": pa.array(["ready"])}
    feedback = np.arange(16).reshape(2, 8)
    bridge = Mock(measured=None, previous={})
    bridge.command.side_effect = bridge.previous.__setitem__
    result = pa.array([0.0] * 8)
    samples = iter([feedback, feedback, None, feedback, feedback + 1, feedback + 2])
    monkeypatch.setattr(
        "rclpy.spin_once",
        lambda node, timeout_sec: setattr(node, "measured", next(samples)),
    )

    class Flow(list):
        send_output = Mock()

    flow = Flow(
        [
            ticks,
            ready,
            ticks,
            dict(ready, id="source_status"),
            ticks,
            ticks,
            ticks,
            {"type": "INPUT", "id": "position_right", "value": result},
            ticks,
            {"type": "STOP"},
        ]
    )
    Bridge.run(bridge, flow, lambda: False)
    bridge.command.assert_called_once_with("right", result)
    outputs = [args.args for args in flow.send_output.call_args_list]
    assert [name for name, value in outputs] == ["position", "tick", "tick"]
    np.testing.assert_array_equal(outputs[0][1], feedback.ravel())


def test_first_command_uses_measurement_and_rejects_ik_jump():
    start = np.array([0.22, 0.13, -0.19, 0.6, 0.13, 0.03, -0.09, 0])
    limits = np.array([2.0, 2.0, 3.14, 3.14, 6.3, 6.3, 6.3])
    arm, finger = Mock(), Mock()
    bridge = SimpleNamespace(
        measured=np.stack([start, -start]),
        previous={},
        last_time={},
        limits=limits,
        moving=set(),
        arm={"right": arm},
        finger={"right": finger},
        grippers={"right": Gripper(-np.pi / 4, -0.7854)},
    )
    value = pa.array([{"qpos": [10.0] * 7 + [-2.0]}])
    Bridge.command(bridge, "right", value)
    reference = arm.publish.call_args.args[0]
    np.testing.assert_allclose(reference.positions, start[:7] + 0.002 * limits)
    np.testing.assert_allclose(reference.velocities, limits)
    assert not reference.accelerations
    assert finger.publish.call_args.args[0].data[0] == pytest.approx(-0.7854)
    with pytest.raises(ValueError, match="eight finite"):
        Bridge.command(bridge, "right", pa.array([np.nan] * 8))
    arm.publish.assert_called_once()
