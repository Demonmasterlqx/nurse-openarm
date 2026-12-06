# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import sys
from importlib import reload
from pathlib import Path
from unittest.mock import AsyncMock, Mock

from dora_openarm_webxr import main as webxr


def test_camera_view_preserves_hand_mapping(monkeypatch, tmp_path):
    views = Path(__file__).resolve().parents[1] / "config/views"
    monkeypatch.chdir(tmp_path)
    poses = []
    for file, view in [("none.yaml", "none"), ("camera.yaml", "mono")]:
        reload(webxr)  # Startup applies YAML overrides to module-level defaults.
        outputs = ["status"] if view == "mono" else ["tracking_frame"]
        dora_node = Mock()
        dora_node.node_config.return_value = {"outputs": outputs}
        monkeypatch.setattr(webxr.dora, "Node", lambda: dora_node)
        monkeypatch.setattr(webxr, "_main_async", AsyncMock())
        monkeypatch.setattr(
            sys,
            "argv",
            [
                "webxr",
                "--view-configuration-file",
                str(views / file),
                "--tls-certificate-file",
                "test.crt",
                "--tls-key-file",
                "test.key",
            ],
        )
        webxr.main()
        assert webxr._HAND_OUTPUTS == (view == "none")
        config = webxr.video.view_configuration()
        assert config["view"] == view and "pose" not in config
        poses.append(
            (
                webxr._POSE_MODE,
                tuple(webxr._FRAME_OFFSET_CELL),
                tuple(webxr._NECK_PIVOT_OFFSET),
            )
        )
    assert poses[0] == poses[1]
    reload(webxr)
