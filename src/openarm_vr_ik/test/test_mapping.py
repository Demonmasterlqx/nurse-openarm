# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import numpy as np
import pytest

from openarm_vr_ik.mapping import Gripper, limit_reference


@pytest.mark.parametrize(
    "fraction, expected", [(-0.2, 0.0), (0.0, 0.0), (0.5, 0.5), (2.0, 1.0)]
)
def test_gripper(fraction, expected):
    gripper = Gripper(ik_open=0.044, ros_open=0.04)
    assert gripper.to_ros(fraction * gripper.ik_open) == pytest.approx(
        expected * gripper.ros_open
    )
    assert gripper.to_ik(fraction * gripper.ros_open) == pytest.approx(
        expected * gripper.ik_open
    )


@pytest.mark.parametrize(
    "dt,horizon,step", [(0.002, 0.01, 0.002), (0.005, 0.001, 0.001), (10.0, 0.1, 0.01)]
)
def test_position_steps_respect_elapsed_time_and_jtc_horizon(dt, horizon, step):
    previous = np.array([0.6, -0.1, 0.7])
    limits = np.array([2.0, 3.14, 6.3])
    target = previous + [5.0, -12.0, step]
    q = limit_reference(previous, target, dt, limits, horizon)
    np.testing.assert_allclose(q, previous + step * np.array([2, -3.14, 1]))
