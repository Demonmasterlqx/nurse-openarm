"""Calibration bringup without VR publishers."""

from pathlib import Path
import sys

from launch_param_builder import load_xacro

sys.path.insert(0, str(Path(__file__).parent))
from openarm_mit_common import control_nodes, launch_description


def launch_nodes(xacro, mappings, control_mode):
    return control_nodes(
        {"robot_description": load_xacro(xacro, mappings)}, control_mode
    )


def generate_launch_description():
    return launch_description(launch_nodes, rviz_default="false", calibration=True)
