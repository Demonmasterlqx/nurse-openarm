# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("flow", ["webxr", "webxr_camera", "camera_preview"])
def test_webxr_inputs(flow):
    path = ROOT / "vr_teleop/dataflows" / f"{flow}.yaml"
    nodes = {n["id"]: n for n in yaml.safe_load(path.read_text())["nodes"]}
    assert {"ik", "ros2-bridge"}.isdisjoint(nodes)
    assert all(n["path"] != "dora-openarm-ik" for n in nodes.values())
    tick = nodes["webxr"]["inputs"]["tick"]
    assert "--quit-button" not in nodes["webxr"]["args"]
    if "camera" in nodes:
        assert nodes["camera"]["inputs"]["session"] == "webxr/status"
    if path.stem == "camera_preview":
        assert tick == {"source": "dora/timer/millis/2", "queue_size": 1}
        assert nodes["webxr"]["outputs"] == ["status"]
        assert "vr-ros2-pub" not in nodes
        return
    assert tick == {"source": "dora/timer/millis/10", "queue_size": 1}
    assert "--batch-inputs" in nodes["webxr"]["args"]
    pub = nodes["vr-ros2-pub"]
    assert "teleop_state" in pub["outputs"]
    assert nodes["webxr"]["inputs"]["teleop_state"] == {
        "source": "vr-ros2-pub/teleop_state",
        "queue_size": 1,
    }
    assert pub["path"] == "openarm-vr-ros2-pub"
    assert set(nodes["webxr"]["outputs"]) == {
        "status",
        "tracking_frame",
        "button_changes",
    }
    assert pub["inputs"] == {
        "status": {"source": "webxr/status", "queue_size": 1},
        "tracking_frame": {"source": "webxr/tracking_frame", "queue_size": 1},
        "button_changes": {"source": "webxr/button_changes", "queue_size": 10},
    }


def test_ik_parameters():
    config = ROOT / "src/openarm_vr_ik/config/ik.yaml"
    params = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    assert params["limit_velocity"]
    assert not params["enabled"]
    assert params["tick_hz"] == 100.0
