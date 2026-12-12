# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import PyKDL as kdl
from ament_index_python.packages import get_package_share_path
from openarm_vr_ik.mapping import JOINTS, SIDES
from openarm_vr_ik.solver import ArmSetup, Kinematics
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]


def load_urdf():
    package = get_package_share_path("nursing_openarm_model")
    return ElementTree.parse(package / "urdf/nursing_openarm.urdf").getroot()


def vector(text):
    return kdl.Vector(*map(float, text.split()))


def kdl_chain(urdf, link):
    parents = {j.find("child").get("link"): j for j in urdf.findall("joint")}
    path = []
    while link != "base_footprint":
        joint = parents[link]
        path.append(joint)
        link = joint.find("parent").get("link")
    chain = kdl.Chain()
    for joint in reversed(path):
        origin = joint.find("origin")
        frame = kdl.Frame(
            kdl.Rotation.RPY(*map(float, origin.get("rpy").split())),
            vector(origin.get("xyz")),
        )
        if joint.get("type") == "fixed":
            axis = kdl.Joint(kdl.Joint.Fixed)
        else:
            axis = kdl.Joint(
                joint.get("name"),
                frame.p,
                frame.M * vector(joint.find("axis").get("xyz")),
                kdl.Joint.RotAxis,
            )
        chain.addSegment(kdl.Segment(joint.find("child").get("link"), axis, frame))
    return chain


def shoulder_midpoint(urdf):
    positions = []
    for side in SIDES:
        shoulder = kdl.Frame()
        chain = kdl_chain(urdf, f"openarm_{side}_link0")
        solver = kdl.ChainFkSolverPos_recursive(chain)
        assert solver.JntToCart(kdl.JntArray(0), shoulder) == 0
        positions.append(list(shoulder.p))
    return np.mean(positions, axis=0)


class UrdfArm:
    def __init__(self, urdf, side):
        self.chain = kdl_chain(urdf, f"openarm_{side}_hand")
        self.solver = kdl.ChainFkSolverPos_recursive(self.chain)
        self.midpoint = shoulder_midpoint(urdf)
        self.limits = np.array(
            [
                [
                    float(urdf.find(f"joint[@name='{n}']/limit").attrib[k])
                    for k in ("lower", "upper")
                ]
                for n in JOINTS[side]
            ]
        )

    def fk(self, q):
        joints = kdl.JntArray(7)
        for i in range(7):
            joints[i] = q[i]
        frame = kdl.Frame()
        assert self.solver.JntToCart(joints, frame) == 0
        x, y, z, w = frame.M.GetQuaternion()
        return np.r_[list(frame.p) - self.midpoint, w, x, y, z]


def kin_for():
    return Kinematics(ArmSetup())


def test_generated_model_is_reproducible(tmp_path):
    generated = tmp_path / "nursing_openarm.xml"
    subprocess.run(
        [
            sys.executable,
            ROOT / "vr_teleop/scripts/build_mjcf.py",
            "--output",
            generated,
        ],
        check=True,
    )
    installed = get_package_share_path("openarm_vr_ik") / "models/nursing_openarm.xml"
    assert generated.read_bytes() == installed.read_bytes()


def test_model_consistency():
    rng = np.random.default_rng(192)
    urdf = load_urdf()
    kin = kin_for()
    model = kin.setup.model
    assert model.nu == 14
    wheels = {f"{end}_{side}_wheel_joint" for end in ("front", "rear") for side in SIDES}
    assert {model.joint(i).name for i in range(model.njnt)} == wheels | set(JOINTS["right"] + JOINTS["left"])
    for side in SIDES:
        arm = UrdfArm(urdf, side)
        np.testing.assert_allclose(
            kin.setup.data.site("arm_origin").xpos, arm.midpoint, atol=1e-12
        )
        for name, bounds in zip(JOINTS[side], arm.limits, strict=True):
            np.testing.assert_array_equal(model.joint(name).range, bounds)
            ctrl = name.removeprefix("openarm_") + "_ctrl"
            np.testing.assert_array_equal(model.actuator(ctrl).ctrlrange, bounds)
        errors = []
        for q in rng.uniform(*arm.limits.T, size=(200, 7)):
            actual = kin.fk(side, q)
            expected = arm.fk(q)
            rotations = Rotation.from_quat(
                np.stack([actual[3:], expected[3:]]), scalar_first=True
            )
            errors.append(
                [
                    np.linalg.norm(actual[:3] - expected[:3]) * 1000,
                    np.rad2deg((rotations[0].inv() * rotations[1]).magnitude()),
                ]
            )
        mm, degrees = np.max(errors, axis=0)
        print(f"{side} n=200 max translation={mm:.7f} mm, rotation={degrees:.7f} deg")
        assert mm < 0.001 and degrees < 0.0001
