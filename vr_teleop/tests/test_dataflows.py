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
        assert nodes["webxr"]["inputs"]["tick"] == {
            "source": "dora/timer/millis/2",
            "queue_size": 1,
        }
        assert "--quit-button" not in nodes["webxr"]["args"]
        if "camera" in nodes:
            assert nodes["camera"]["inputs"] == {"session": "webxr/status"}
        if path.stem == "camera_preview":
            assert nodes["webxr"]["outputs"] == ["status"]
            assert "vr-ros2-pub" not in nodes
            continue
        pub = nodes["vr-ros2-pub"]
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
        assert set(nodes["webxr"]["outputs"]) == set(outputs)
        assert pub["inputs"] == {
            name: {
                "source": f"webxr/{output}",
                "queue_size": 10 if name == "button_b" else 1,
            }
            for name, output in zip(inputs, outputs)
        }


@pytest.mark.parametrize("version", ["v1", "v2"])
def test_ik_parameters(version):
    config = ROOT / "src/openarm_vr_ik/config" / f"{version}.yaml"
    params = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    expected = dict(
        mode="bimanual",
        tick_hz=500.0,
        max_iters=1,
        damping=0.1,
        posture_cost=0.0,
        lm_damping=0.01,
        limit_velocity=True,
        enabled=True,
        target_timeout=0.1,
        time_from_start=0.01,
    )
    if version == "v1":
        expected.update(
            xml="$(find-pkg-share openarm_vr_ik)/models/openarm_v1_bimanual.xml",
            frame_right="right_ee_control_point",
            frame_left="left_ee_control_point",
            origin_frame="arm_origin",
            keyframe="home",
            ik_open_angle=0.044,
        )
    else:
        expected.update(ik_open_angle=0.7853981633974483)
    assert params == expected
