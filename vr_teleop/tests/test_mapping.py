# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import numpy as np
import pytest

from openarm_webxr_teleop.mapping import Gripper, limit_reference


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("prismatic", [False, True])
def test_gripper(sign, prismatic):
    endpoint = 0.044 if prismatic else sign * 0.7854
    ik_open = 0.044 if prismatic else sign * np.pi / 4
    gripper = Gripper(ik_open, endpoint)
    for fraction in (0, 0.25, 0.5, 1):
        position = fraction * endpoint
        q = fraction * ik_open
        assert gripper.to_ros(q) == pytest.approx(position)
        assert gripper.to_ik(position) == pytest.approx(q)
    assert gripper.to_ros(-0.2 * ik_open) == 0
    assert gripper.to_ros(2 * ik_open) == endpoint
    assert gripper.to_ik(2 * endpoint) == pytest.approx(gripper.ik_open)


@pytest.mark.parametrize("dt", [0.002, 0.005, 10.0])
def test_position_and_velocity_limits(dt):
    previous = np.array([0.6, -0.1, 0.7])
    limits = np.array([2.0, 3.14, 6.3])
    step = min(dt, 0.01)
    target = previous + [5.0, -12.0, step]
    q, v = limit_reference(previous, target, dt, limits)
    np.testing.assert_allclose(q, previous + step * np.array([2, -3.14, 1]))
    np.testing.assert_allclose(v, (q - previous) / dt)
