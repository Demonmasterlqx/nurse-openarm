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

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    wheels = get_package_share_path('nursing_openarm_model') / 'config/passive_wheels.yaml'
    return LaunchDescription([
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '-p', str(wheels)]),
        Node(package='controller_manager', executable='spawner', arguments=[
            'left_joint_trajectory_controller', 'right_joint_trajectory_controller',
            'left_gripper_controller', 'right_gripper_controller']),
    ])
