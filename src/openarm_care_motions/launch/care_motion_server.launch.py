from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="openarm_care_motions",
                executable="care_motion_server",
                output="screen",
            ),
        ]
    )
