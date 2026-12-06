# Copyright 2025 Enactic, Inc.
# Copyright 2024 Stogl Robotics Consulting UG (haftungsbeschränkt)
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
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def launch_nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    model = get_package_share_path('nursing_openarm_model')
    mappings = {key: arg(key) for key in (
        'use_fake_hardware', 'left_can_interface', 'right_can_interface', 'can_fd')}
    description = xacro.process_file(
        model / 'urdf/nursing_openarm.ros2_control.xacro', mappings=mappings).toxml()
    controllers = (get_package_share_path(arg('runtime_config_package')) / 'config' /
                   'controllers' / arg('controllers_file'))
    namespace = arg('arm_prefix').strip('/')
    manager = f'/{namespace}/controller_manager' if namespace else '/controller_manager'
    controller = arg('robot_controller')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, output='screen',
             parameters=[{'robot_description': description}]),
        Node(package='controller_manager', executable='ros2_control_node',
             namespace=namespace, output='both', parameters=[str(controllers)]),
        Node(package='controller_manager', executable='spawner', namespace=namespace,
             arguments=['joint_state_broadcaster', '-c', manager,
                        '-p', str(model / 'config/passive_wheels.yaml')]),
        Node(package='controller_manager', executable='spawner', namespace=namespace,
             arguments=[f'left_{controller}', f'right_{controller}',
                        'left_gripper_controller', 'right_gripper_controller', '-c', manager]),
        Node(package='rviz2', executable='rviz2', namespace=namespace,
             arguments=['-d', str(model / 'rviz/vehicle.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_fake_hardware', default_value='true'),
        DeclareLaunchArgument(
            'robot_controller', default_value='joint_trajectory_controller',
            choices=['forward_position_controller', 'joint_trajectory_controller']),
        DeclareLaunchArgument('runtime_config_package', default_value='openarm_bringup'),
        DeclareLaunchArgument('controllers_file',
                              default_value='openarm_bimanual_controllers.yaml'),
        DeclareLaunchArgument('arm_prefix', default_value=''),
        DeclareLaunchArgument('right_can_interface', default_value='can0'),
        DeclareLaunchArgument('left_can_interface', default_value='can1'),
        DeclareLaunchArgument('can_fd', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=launch_nodes),
    ])
