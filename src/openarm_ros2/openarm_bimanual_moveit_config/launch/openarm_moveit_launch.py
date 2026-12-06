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

from ament_index_python.packages import get_package_share_path
from moveit_configs_utils import MoveItConfigsBuilder


MODEL = get_package_share_path('nursing_openarm_model')
CONTROL_DESCRIPTION = MODEL / 'urdf/nursing_openarm.ros2_control.xacro'


def build_config(mappings, controllers='config/moveit_controllers.yaml'):
    return (
        MoveItConfigsBuilder('nursing_openarm_model', package_name='openarm_bimanual_moveit_config')
        .robot_description(file_path=CONTROL_DESCRIPTION, mappings=mappings)
        .planning_scene_monitor(publish_robot_description_semantic=True)
        .trajectory_execution(file_path=controllers)
        .pilz_cartesian_limits()
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    )


def standalone_launch(generator):
    return generator(build_config({'use_fake_hardware': 'true'}))
