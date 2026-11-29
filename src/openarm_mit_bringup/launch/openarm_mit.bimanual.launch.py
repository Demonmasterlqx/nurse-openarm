# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import sys

from launch_param_builder import load_xacro

sys.path.insert(0, str(Path(__file__).parent))
from openarm_mit_common import DESCRIPTION, control_nodes, launch_description, rviz_node


def launch_nodes(version, xacro_path, mappings, control_mode, after_controllers):
    robot = {'robot_description': load_xacro(xacro_path, mappings)}
    return control_nodes(version, robot, control_mode, after_controllers=after_controllers) + [rviz_node(DESCRIPTION / 'rviz/bimanual.rviz', [])]


def generate_launch_description():
    return launch_description(launch_nodes, rviz_default='false')
