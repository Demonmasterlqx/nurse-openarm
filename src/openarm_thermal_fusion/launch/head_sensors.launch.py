from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package = 'openarm_thermal_fusion'
    calibration = get_package_share_path(package) / 'config/thermal_calibration.yaml'
    python = Path.home() / 'openarm/src/openarm_thermal_fusion/.venv/bin/python'
    return LaunchDescription([
        DeclareLaunchArgument('serial', default_value='CP0T963000FC'),
        DeclareLaunchArgument('width', default_value='1280'),
        DeclareLaunchArgument('height', default_value='720'),
        DeclareLaunchArgument('fps', default_value='30'),
        DeclareLaunchArgument('fusion', default_value='true'),
        DeclareLaunchArgument('fusion_python', default_value=str(python)),
        DeclareLaunchArgument('calibration_file', default_value=str(calibration)),
        DeclareLaunchArgument('device', default_value='GPU'),
        Node(package='openarm_head_camera', executable='head_camera', output='screen',
             parameters=[{'serial': ParameterValue(LaunchConfiguration('serial'), value_type=str),
                          **{name: ParameterValue(LaunchConfiguration(name), value_type=int)
                             for name in ('width', 'height', 'fps')}}]),
        Node(package='openarm_thermal_camera', executable='thermal_camera', output='screen'),
        Node(package=package, executable='thermal_fusion', output='screen',
             prefix=LaunchConfiguration('fusion_python'), condition=IfCondition(LaunchConfiguration('fusion')),
             parameters=[{'device': LaunchConfiguration('device'),
                          'calibration_file': LaunchConfiguration('calibration_file')}]),
    ])
