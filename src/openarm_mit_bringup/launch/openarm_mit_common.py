# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ARM_VERSIONS = {
    alias: version
    for version in (1, 2)
    for prefix in ("", "openarm_")
    for alias in (
        f"{prefix}v{version}.0",
        f"{prefix}v{version}0",
        f"{prefix}v{version}_0",
    )
}
BRINGUP_CONFIG = get_package_share_path("openarm_mit_bringup") / "config"
DESCRIPTION = get_package_share_path("openarm_description")


def launch_description(nodes, rviz_default):
    def setup(context):
        version = ARM_VERSIONS[LaunchConfiguration("arm_type").perform(context)]
        mappings = {
            name: LaunchConfiguration(name).perform(context)
            for name in (
                "use_fake_hardware",
                "left_can_interface",
                "right_can_interface",
                "can_fd",
            )
        }
        mappings.update(
            robot_preset=f"v{version}/default_bimanual", ros2_control="true"
        )
        return nodes(version, DESCRIPTION / "urdf/openarm.urdf.xacro", mappings)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "arm_type", default_value="v2.0", choices=list(ARM_VERSIONS)
            ),
            DeclareLaunchArgument("use_fake_hardware", default_value="true"),
            DeclareLaunchArgument("right_can_interface", default_value="can0"),
            DeclareLaunchArgument("left_can_interface", default_value="can1"),
            DeclareLaunchArgument("can_fd", default_value="true"),
            DeclareLaunchArgument("rviz", default_value=rviz_default),
            OpaqueFunction(function=setup),
        ]
    )


def control_nodes(version, robot_description):
    names = [
        "joint_state_broadcaster",
        "left_mit_controller",
        "right_mit_controller",
        "left_joint_trajectory_controller",
        "right_joint_trajectory_controller",
        "left_gripper_controller",
        "right_gripper_controller",
    ]
    if version == 1:
        names.extend(["-p", str(BRINGUP_CONFIG / "openarm_v1_tips.yaml")])
    forward = [f"{side}_gripper_forward_controller" for side in ("left", "right")]
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[robot_description],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="screen",
            parameters=[
                robot_description,
                str(BRINGUP_CONFIG / "openarm_bimanual_mit_controllers.yaml"),
            ],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=names,
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=[*forward, "--inactive"],
        ),
    ]


def rviz_node(config, parameters):
    return Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(config)],
        parameters=parameters,
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
