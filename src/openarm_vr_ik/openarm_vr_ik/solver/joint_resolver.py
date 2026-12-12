# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""MuJoCo indices for the two seven-axis arms."""

import numpy as np

from openarm_vr_ik.mapping import JOINTS, SIDES


class JointResolver:
    def __init__(self, model):
        self.qpos = {}
        self.dofs = {}
        for side in SIDES:
            joints = [model.joint(name) for name in JOINTS[side]]
            self.qpos[side] = np.array([joint.qposadr[0] for joint in joints])
            self.dofs[side] = np.array([joint.dofadr[0] for joint in joints])

    def arm_qpos_indices(self, side):
        return self.qpos[side]

    def arm_dof_indices(self, side):
        return self.dofs[side]

    def set_qpos(self, qpos, values, side):
        qpos[self.qpos[side]] = values
