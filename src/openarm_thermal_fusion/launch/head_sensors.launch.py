from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package = 'openarm_thermal_fusion'
    calibration = get_package_share_path(package) / 'config/thermal_calibration.yaml'
    python = Path.home() / 'openarm/src/openarm_thermal_fusion/.venv/bin/python'
    return LaunchDescription([
        DeclareLaunchArgument('fusion', default_value='true'),
        DeclareLaunchArgument('fusion_python', default_value=str(python)),
        DeclareLaunchArgument('calibration_file', default_value=str(calibration)),
        DeclareLaunchArgument('device', default_value='GPU'),
        Node(package=package, executable='thermal_fusion', output='screen',
             prefix=LaunchConfiguration('fusion_python'), condition=IfCondition(LaunchConfiguration('fusion')),
             parameters=[{'device': LaunchConfiguration('device'),
                          'calibration_file': LaunchConfiguration('calibration_file')}]),
    ])
