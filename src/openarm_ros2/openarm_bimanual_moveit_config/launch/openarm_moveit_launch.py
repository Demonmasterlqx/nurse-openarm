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

from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch


# All accepted arm_type values
VALID_ARM_TYPES = {
    "v1.0", "v10", "v1_0", "openarm_v1.0", "openarm_v10", "openarm_v1_0",
    "v2.0", "v20", "v2_0", "openarm_v2.0", "openarm_v20", "openarm_v2_0",
}


def resolve_arm_config(arm_type_str: str) -> tuple[str, str]:
    """
    Resolve folder name and xacro file name from arm_type.
    Accepts: v1.0, v10, v1_0, openarm_v1.0, openarm_v10, openarm_v1_0 (and v2.0 variants)
    Raises ValueError if arm_type is not recognized.
    """
    if arm_type_str not in VALID_ARM_TYPES:
        raise ValueError(
            f"Invalid arm_type: '{arm_type_str}'. "
            f"Please specify openarm_v1.0 or openarm_v2.0."
        )
    if any(x in arm_type_str for x in ("1.0", "10", "1_0")):
        return "openarm_v1.0", "openarm_v10.urdf.xacro"
    return "openarm_v2.0", "openarm_v20.urdf.xacro"


def build_config(arm_type, hardware_args):
    folder, xacro = resolve_arm_config(arm_type)
    config = Path('config') / folder
    description = get_package_share_path('openarm_description') / 'assets/robot' / folder / 'urdf' / xacro
    moveit = (
        MoveItConfigsBuilder('openarm', package_name='openarm_bimanual_moveit_config')
        .robot_description(file_path=description, mappings={
            'arm_type': arm_type, 'bimanual': 'true', 'ros2_control': 'true', **hardware_args,
        })
        .robot_description_semantic(file_path=config / 'openarm_bimanual.srdf')
        .robot_description_kinematics(file_path=config / 'kinematics.yaml')
        .joint_limits(file_path=config / 'joint_limits.yaml')
        .trajectory_execution(file_path=config / 'moveit_controllers.yaml')
        .pilz_cartesian_limits(file_path=config / 'pilz_cartesian_limits.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    )
    return moveit, moveit.package_path / config / 'moveit.rviz'


def standalone_launch(generator):
    def setup(context):
        arm_type = LaunchConfiguration('arm_type').perform(context)
        moveit, rviz = build_config(arm_type, {'use_fake_hardware': 'true'})
        actions = generator(moveit).entities
        if generator is generate_moveit_rviz_launch:
            actions.insert(0, DeclareLaunchArgument('rviz_config', default_value=str(rviz)))
        return actions

    return LaunchDescription([
        DeclareLaunchArgument('arm_type', default_value='v1.0', choices=sorted(VALID_ARM_TYPES)),
        OpaqueFunction(function=setup),
    ])
