from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_fake_hardware", default_value="false"),
        DeclareLaunchArgument(
            "serial_port", default_value="/dev/ttyOpnenArmFacePort"
        ),
        DeclareLaunchArgument("startup_delay", default_value="2.0"),
        Node(
            package="openarm_face",
            executable="openarm_face_node",
            output="screen",
            parameters=[{
                "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
                "serial_port": LaunchConfiguration("serial_port"),
                "startup_delay": ParameterValue(
                    LaunchConfiguration("startup_delay"), value_type=float
                ),
            }],
        ),
    ])
