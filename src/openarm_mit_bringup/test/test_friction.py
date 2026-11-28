# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import sys

import numpy as np
from openarm_mit_bringup.friction_analysis import fit_velocity, friction, summarize_static
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from friction_calibration import Calibration, HALF_RATED, scan_range


def test_signed_fit_with_known_parameters_and_offset():
    speeds = np.array([-.4, -.24, -.12, -.06, -.03, .03, .06, .12, .24, .4])
    p = (.32, 52., .16, -.08)
    groups = {float(v): [(v, friction(v, *p) + e) for e in (-.01, .01) * 5] for v in speeds}
    result = fit_velocity(groups)
    assert list(result['coefficients'].values()) == pytest.approx(p)
    assert result['rmse_Nm'] < 1e-9
    assert fit_velocity({v: [(0., 0.)] * 10 for v in speeds})['coefficients'] is None


def test_directional_breakaway_removes_bias():
    events = [dict(direction=d, onset=True, torque_Nm=.1 + d * .4, error_rad=d * .02)
              for d in (1, -1) * 3]
    result = summarize_static(events)
    assert result['breakaway_Nm'] == pytest.approx(.4)
    assert result['static_error_rad'] == pytest.approx(.02 / np.arctanh(.9))
    assert summarize_static(events[:2])['breakaway_Nm'] is None


def test_range_clips_joint2_and_refuses_homed_elbow():
    assert scan_range(0., -3.316, .1745, .3) == pytest.approx((-.3, .0745))
    with pytest.raises(ValueError):
        scan_range(0., 0., 2.4435, .3)


@pytest.mark.parametrize('axis,torque,error', [(0, 10., 0.), (14, 0., .151), (15, 0., -.081)])
def test_guards_include_unselected_arm_and_gripper(axis, torque, error):
    from types import SimpleNamespace
    state = SimpleNamespace(index=6, q=[0.] * 16, start=[0.] * 16, command=0., tau=[0.] * 16)
    state.q[axis], state.tau[axis] = error, torque
    assert len(HALF_RATED) == 16
    with pytest.raises(RuntimeError, match='tracking error'):
        Calibration.guard(state)


def test_gripper_measurement_uses_loaded_friction_without_arm_writes(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock
    import friction_calibration as calibration
    from rclpy import init, shutdown

    init()
    args = SimpleNamespace(joint='gripper', side='right', output=tmp_path, yes=True)
    arm, gripper = Mock(), Mock()
    clients = Mock(side_effect=[arm, gripper])
    monkeypatch.setattr(calibration, 'AsyncParameterClient', clients)
    node = Calibration(args)
    try:
        assert [c.args[1] for c in clients.call_args_list] == ['/right_mit_controller', '/right_gripper_controller']
        node.mock = True
        node.origin = node.lo = node.hi = 0.
        node.q, node.speeds = [0.] * 16, []
        for name in ('connect', 'tick', 'guard', 'snapshot', 'dwell', 'publish'):
            monkeypatch.setattr(node, name, Mock())
        node.set_scales = Mock()
        value = SimpleNamespace(double_value=0.38)
        arm.get_parameters.return_value = SimpleNamespace(values=[SimpleNamespace(double_value=1.)])
        gripper.get_parameters.return_value = SimpleNamespace(values=[value])
        node.param_result = lambda reply: reply
        with pytest.raises(ValueError, match='grippers:=right'):
            calibration.run(node, args)
        value.double_value = 0.
        measurements = Mock()
        measurements.return_value.gripper.return_value = {}
        monkeypatch.setattr(calibration, 'Measurements', measurements)
        monkeypatch.setattr(calibration, 'fit_velocity', lambda _: {'status': 'test'})
        monkeypatch.setattr(calibration, 'plot_results', Mock())
        calibration.run(node, args)
        node.set_scales.assert_not_called()
        assert all(c.args == (['friction_breakaway'],) for c in gripper.get_parameters.call_args_list)
        assert all(c.args == (['gravity_scale'],) for c in arm.get_parameters.call_args_list)
        arm.set_parameters_atomically.assert_not_called()
        assert 'friction_breakaway: 0.0' in (tmp_path / 'right_gripper.yaml').read_text()
    finally:
        node.destroy_node()
        shutdown()
