# Copyright 2025 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, str(Path(__file__).parent))
from openarm_moveit_launch import build_config


def launch_nodes(context):
    mappings = {key: LaunchConfiguration(key).perform(context) for key in (
        'use_fake_hardware', 'left_can_interface', 'right_can_interface', 'can_fd')}
    moveit = build_config(mappings)
    params = [moveit.to_dict()]
    return [
        GroupAction([IncludeLaunchDescription(
            str(get_package_share_path('openarm_bringup') / 'launch/openarm.bimanual.launch.py'),
            launch_arguments={'rviz': 'false', 'arm_prefix': '', **mappings}.items(),
        )]),
        Node(package='moveit_ros_move_group', executable='move_group', parameters=params, output='screen'),
        Node(package='rviz2', executable='rviz2', parameters=params,
             arguments=['-d', str(moveit.package_path / 'config/moveit.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_fake_hardware', default_value='true'),
        DeclareLaunchArgument('right_can_interface', default_value='can0'),
        DeclareLaunchArgument('left_can_interface', default_value='can1'),
        DeclareLaunchArgument('can_fd', default_value='true'),
        DeclareLaunchArgument('robot_controller', default_value='joint_trajectory_controller',
                              choices=['forward_position_controller', 'joint_trajectory_controller']),
        DeclareLaunchArgument('runtime_config_package', default_value='openarm_bringup'),
        DeclareLaunchArgument('controllers_file', default_value='openarm_bimanual_moveit_controllers.yaml'),
        DeclareLaunchArgument('arm_prefix', default_value='',
                              description='Retained for compatibility. The MoveIt demo uses the root namespace.'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=launch_nodes),
    ])
