# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import sys
from importlib import reload
from pathlib import Path
from unittest.mock import AsyncMock, Mock

from dora_openarm_webxr import main as webxr


def test_camera_view_preserves_hand_mapping(monkeypatch, tmp_path):
    dataflows = Path(__file__).resolve().parents[1] / "dataflows"
    monkeypatch.chdir(tmp_path)
    poses = []
    for file, view in [("view_none.yaml", "none"), ("view_camera.yaml", "mono")]:
        reload(webxr)  # Startup applies YAML overrides to module-level defaults.
        monkeypatch.setattr(webxr.dora, "Node", Mock())
        monkeypatch.setattr(webxr, "_main_async", AsyncMock())
        monkeypatch.setattr(
            sys,
            "argv",
            [
                "webxr",
                "--view-configuration-file",
                str(dataflows / file),
                "--tls-certificate-file",
                "test.crt",
                "--tls-key-file",
                "test.key",
            ],
        )
        webxr.main()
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
