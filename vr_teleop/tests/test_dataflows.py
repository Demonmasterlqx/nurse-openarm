# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("version", ["v1", "v2"])
def test_webxr_inputs(version):
    for path in (ROOT / "vr_teleop/dataflows" / version).glob("*.yaml"):
        nodes = {n["id"]: n for n in yaml.safe_load(path.read_text())["nodes"]}
        assert {"ik", "ros2-bridge"}.isdisjoint(nodes)
        assert all(n["path"] != "dora-openarm-ik" for n in nodes.values())
        tick = nodes["webxr"]["inputs"]["tick"]
        assert (tick["source"], tick["queue_size"]) == ("dora/timer/millis/2", 1)
        assert "--quit-button" not in nodes["webxr"]["args"]
        if "camera" in nodes:
            assert nodes["camera"]["inputs"]["session"] == "webxr/status"
        if path.stem == "camera_preview":
            assert nodes["webxr"]["outputs"] == ["status"]
            assert "vr-ros2-pub" not in nodes
            continue
        pub = nodes["vr-ros2-pub"]
        assert "teleop_state" in pub["outputs"]
        assert nodes["webxr"]["inputs"]["teleop_state"] == {
            "source": "vr-ros2-pub/teleop_state",
            "queue_size": 1,
        }
        assert pub["path"] == "openarm-vr-ros2-pub"
        assert pub["args"] == f"--ros-args -p arm_type:={version}.0"
        inputs = [
            "status",
            "pose_reference",
            "pose_world",
            "controller_left",
            "controller_right",
            "target_left",
            "target_right",
            "button_a",
            "button_b",
            "button_x",
            "button_y",
            *(
                f"{axis}_{side}"
                for side in ("left", "right")
                for axis in ("joystick_x", "joystick_y", "grip")
            ),
        ]
        outputs = [name.replace("target_", "pose_") for name in inputs]
        assert set(outputs) <= set(nodes["webxr"]["outputs"])
        for name, output in zip(inputs, outputs):
            binding = pub["inputs"][name]
            assert binding["source"] == f"webxr/{output}"
            assert binding["queue_size"] == (10 if name == "button_b" else 1)


@pytest.mark.parametrize("version", ["v1", "v2"])
def test_ik_parameters(version):
    config = ROOT / "src/openarm_vr_ik/config" / f"{version}.yaml"
    params = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    assert params["mode"] == "bimanual" and params["limit_velocity"]
    assert not params["enabled"]
    assert params["tick_hz"] == 100.0
    if version == "v1":
        assert params["xml"].endswith("/models/openarm_v1_bimanual.xml")
        assert params["origin_frame"] == "arm_origin"
