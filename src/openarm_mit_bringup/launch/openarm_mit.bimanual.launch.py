# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import sys

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_param_builder import load_xacro
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, str(Path(__file__).parent))
from openarm_mit_common import DESCRIPTION, control_nodes, launch_description, rviz_node


def launch_nodes(xacro_path, mappings, control_mode, after_controllers):
    robot = {'robot_description': load_xacro(xacro_path, mappings)}
    return control_nodes(robot, control_mode, after_controllers=after_controllers) + [
        rviz_node(DESCRIPTION / 'rviz/vehicle.rviz', [])
    ]


def generate_launch_description():
    description = launch_description(launch_nodes, rviz_default='false')
    description.add_action(DeclareLaunchArgument(
        'camera', default_value='true', choices=['true', 'false'],
        description='Start the RGB and thermal cameras and thermal fusion',
    ))
    description.add_action(IncludeLaunchDescription(
        [FindPackageShare('openarm_thermal_fusion'), '/launch/head_sensors.launch.py'],
        condition=IfCondition(LaunchConfiguration('camera')),
    ))
    return description
