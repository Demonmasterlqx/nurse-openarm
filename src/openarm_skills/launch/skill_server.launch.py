from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="openarm_skills", executable="skill_server", output="screen"),
    ])
