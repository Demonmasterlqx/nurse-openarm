# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""MuJoCo indices for the two seven-axis arms and their parallel fingers."""

import numpy as np

from openarm_vr_ik.mapping import JOINTS, SIDES


class JointResolver:
    def __init__(self, model):
        self.qpos = {}
        self.dofs = {}
        for side in SIDES:
            joints = [
                model.joint(name)
                for name in (*JOINTS[side], f"openarm_{side}_finger_joint2")
            ]
            self.qpos[side] = np.array([joint.qposadr[0] for joint in joints])
            self.dofs[side] = np.array([joint.dofadr[0] for joint in joints[:7]])

    def arm_qpos_indices(self, side):
        return self.qpos[side][:7]

    def arm_dof_indices(self, side):
        return self.dofs[side]

    def set_qpos(self, qpos, values, side):
        indices = self.qpos[side]
        qpos[indices[:8]] = values
        qpos[indices[8]] = values[7]

    def get_driver(self, qpos, side):
        indices = self.qpos[side]
        return qpos[indices[:7]], qpos[indices[7]]
