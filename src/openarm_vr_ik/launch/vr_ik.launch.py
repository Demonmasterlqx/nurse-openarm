# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = get_package_share_path("openarm_vr_ik") / "config/ik.yaml"
    common = dict(
        package="openarm_vr_ik",
        output="screen",
        additional_env={"OPENBLAS_NUM_THREADS": "1"},
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "ik", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "scripted", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "input_source",
                choices=["webxr", "scripted"],
                default_value=IfElseSubstitution(
                    LaunchConfiguration("scripted"), "scripted", "webxr"
                ),
            ),
            Node(
                executable="ik_node",
                parameters=[
                    params,
                    {"input_source": LaunchConfiguration("input_source")},
                ],
                condition=IfCondition(LaunchConfiguration("ik")),
                **common,
            ),
            Node(
                executable="scripted_target",
                parameters=[params],
                condition=IfCondition(LaunchConfiguration("scripted")),
                **common,
            ),
        ]
    )
