# Copyright 2026 Enactic, Inc.
# Adapted for the nursing robot by linge, 2026.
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

"""MuJoCo configuration for the nursing robot's bimanual solver."""

import mujoco
from ament_index_python.packages import get_package_share_path

from openarm_vr_ik.mapping import SIDES
from .geometry.poses import read_ee_pose, relative_pose
from .joint_resolver import JointResolver

ARM_JOINT_VELOCITY_LIMITS_RAD_S = [2.0, 2.0, 3.14, 3.14, 6.3, 6.3, 6.3]


class ArmSetup:
    sides = SIDES
    origin_name = "arm_origin"
    frame_names = {side: f"{side}_ee_control_point" for side in SIDES}

    def __init__(self):
        path = get_package_share_path("openarm_vr_ik") / "models/nursing_openarm.xml"
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        mujoco.mj_forward(self.model, self.data)
        self.joint_resolver = JointResolver(self.model)
        self.origin_id = self.model.site(self.origin_name).id
        self.frame_ids = {
            side: self.model.site(name).id for side, name in self.frame_names.items()
        }

    def read_ee_pose(self, side):
        origin = read_ee_pose(self.data, self.origin_id, "site")
        hand = read_ee_pose(self.data, self.frame_ids[side], "site")
        return relative_pose(origin, hand)

    def driver_qpos_to_mujoco(self, values, *, base_qpos):
        qpos = base_qpos.copy()
        for i, side in enumerate(SIDES):
            self.joint_resolver.set_qpos(qpos, values[7 * i : 7 * (i + 1)], side)
        return qpos
