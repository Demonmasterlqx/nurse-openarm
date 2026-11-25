# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


ARM_PRESETS = {
    alias: f"v{version}/default_bimanual"
    for version in (1, 2)
    for prefix in ("", "openarm_")
    for alias in (f"{prefix}v{version}.0", f"{prefix}v{version}0", f"{prefix}v{version}_0")
}


def launch_nodes(context):
    description = get_package_share_path("openarm_description")
    config = get_package_share_path("openarm_mit_controller") / "config"
    preset = ARM_PRESETS[LaunchConfiguration("arm_type").perform(context)]
    mappings = {name: LaunchConfiguration(name).perform(context) for name in
                ("use_fake_hardware", "left_can_interface", "right_can_interface", "can_fd")}
    robot = xacro.process_file(str(description / "urdf/openarm.urdf.xacro"),
                               mappings=dict(mappings, robot_preset=preset, ros2_control="true"))
    controllers = config / "openarm_bimanual_mit_controllers.yaml"
    names = ["joint_state_broadcaster", "left_mit_controller", "right_mit_controller",
             "left_joint_trajectory_controller", "right_joint_trajectory_controller",
             "left_gripper_controller", "right_gripper_controller"]
    # The Jazzy spawner loads, configures and activates each name before the next.
    params = []
    if preset.startswith("v1/"):
        params += ["-p", str(config / "openarm_v1_tips.yaml")]
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot.toxml()}]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[str(controllers)], output="screen"),
        Node(package="controller_manager", executable="spawner", arguments=names + params,
             output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(description / "rviz/bimanual.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("arm_type", default_value="v2.0", choices=list(ARM_PRESETS)),
        DeclareLaunchArgument("use_fake_hardware", default_value="true"),
        DeclareLaunchArgument("right_can_interface", default_value="can0"),
        DeclareLaunchArgument("left_can_interface", default_value="can1"),
        DeclareLaunchArgument("can_fd", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=launch_nodes),
    ])
