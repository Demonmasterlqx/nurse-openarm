# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
import shlex
from pathlib import Path

import pytest
import yaml
from openarm_control import register_common_args


@pytest.mark.parametrize("version", ["v1", "v2"])
def test_ik_arguments_match_across_flows(version):
    directory = Path(__file__).resolve().parents[1] / "dataflows" / version
    model = argparse.ArgumentParser()
    register_common_args(model)
    # Compare the YAML settings even when an explicit value equals the CLI default.
    model.set_defaults(**dict.fromkeys(vars(model.parse_args([]))))
    ik_args = {}
    for flow in directory.glob("*.yaml"):
        nodes = {node["id"]: node for node in yaml.safe_load(flow.read_text())["nodes"]}
        if "ik" in nodes:
            ik_args[flow.name] = shlex.split(nodes["ik"]["args"])
        if "scripted" in nodes:
            scripted, _ = model.parse_known_args(
                shlex.split(nodes["scripted"].get("args", ""))
            )
            ik_model, _ = model.parse_known_args(ik_args[flow.name])
            assert scripted == ik_model, flow.name

    webxr_args = ik_args["webxr.yaml"]
    for name, args in ik_args.items():
        assert args == webxr_args, name
