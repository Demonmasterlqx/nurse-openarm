# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import sys

from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_path

sys.path.insert(0, str(Path(__file__).parent))
from openarm_mit_common import BRINGUP_CONFIG, control_nodes, launch_description, rviz_node

sys.path.insert(0, str(get_package_share_path('openarm_bimanual_moveit_config') / 'launch'))
from openarm_moveit_launch import build_config


def launch_nodes(_xacro_path, mappings, control_mode, after_controllers):
    moveit = build_config(mappings, BRINGUP_CONFIG / 'moveit_controllers.yaml')
    parameters = [moveit.to_dict()]
    return control_nodes(moveit.robot_description, control_mode, after_controllers=[
        *after_controllers,
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=parameters),
        rviz_node(moveit.package_path / 'config/moveit.rviz', parameters),
    ])


def generate_launch_description():
    return launch_description(launch_nodes, rviz_default='true')
