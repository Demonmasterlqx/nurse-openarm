# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import sys

from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

sys.path.insert(0, str(Path(__file__).parent))
from openarm_mit_common import BRINGUP_CONFIG, control_nodes, launch_description, rviz_node


def launch_nodes(version, xacro_path, mappings, control_mode, after_controllers):
    config = Path('config') / f'openarm_v{version}.0'
    moveit = (
        MoveItConfigsBuilder('openarm', package_name='openarm_bimanual_moveit_config')
        .robot_description(file_path=xacro_path, mappings=mappings)
        .robot_description_semantic(file_path=config / 'openarm_bimanual.srdf')
        .robot_description_kinematics(file_path=config / 'kinematics.yaml')
        .joint_limits(file_path=config / 'joint_limits.yaml')
        .pilz_cartesian_limits(file_path=config / 'pilz_cartesian_limits.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .trajectory_execution(file_path=BRINGUP_CONFIG / 'moveit_controllers.yaml')
        .to_moveit_configs()
    )
    # Jazzy expands the preset once. Both control nodes receive the same XML as move_group.
    parameters = [moveit.to_dict()]
    return control_nodes(version, moveit.robot_description, control_mode, after_controllers=[
        *after_controllers,
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=parameters),
        rviz_node(moveit.package_path / config / 'moveit.rviz', parameters),
    ])


def generate_launch_description():
    return launch_description(launch_nodes, rviz_default='true')
