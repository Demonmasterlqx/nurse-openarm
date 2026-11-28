"""Calibration bringup without VR publishers, with optional unloaded gripper friction."""

from pathlib import Path
import sys

from launch_param_builder import load_xacro

sys.path.insert(0, str(Path(__file__).parent))
from openarm_mit_common import control_nodes, launch_description


def launch_nodes(version, xacro, mappings, control_mode, home, grippers):
    if version != 1:
        raise ValueError("friction calibration requires v1")
    return control_nodes(
        version, {"robot_description": load_xacro(xacro, mappings)}, control_mode, home, grippers
    )


def generate_launch_description():
    return launch_description(launch_nodes, rviz_default="false", calibration=True)
