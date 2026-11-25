# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
import subprocess
from xml.etree import ElementTree

import numpy as np
import PyKDL as kdl
from ament_index_python.packages import get_package_share_path
from openarm_control import Kinematics, register_common_args, setup_from_args
from scipy.spatial.transform import Rotation

from openarm_webxr_teleop.mapping import JOINTS, SIDES


def load_urdf():
    xacro = get_package_share_path("openarm_description") / "urdf/openarm.urdf.xacro"
    xml = subprocess.check_output(
        [
            "xacro",
            str(xacro),
            "robot_preset:=v2/default_bimanual",
            "ros2_control:=true",
            "use_fake_hardware:=true",
        ]
    )
    return ElementTree.fromstring(xml)


def vector(text):
    return kdl.Vector(*map(float, text.split()))


class UrdfArm:
    def __init__(self, urdf, side):
        joints = {j.find("child").get("link"): j for j in urdf.findall("joint")}
        link = f"openarm_{side}_ee_base_link"
        path = []
        while link != "openarm_body_link0":
            joint = joints[link]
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
        self.solver = kdl.ChainFkSolverPos_recursive(chain)
        self.chain = chain
        self.limits = np.array(
            [
                [
                    float(urdf.find(f"joint[@name='{n}']/limit").get(k))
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
        # arm_origin is the midpoint between the two shoulder base mount frames.
        return np.array([frame.p.x(), frame.p.y(), frame.p.z() - 0.697, w, x, y, z])


def test_model_consistency():
    urdf = load_urdf()
    parser = argparse.ArgumentParser()
    register_common_args(parser)
    kin = Kinematics(setup_from_args(parser.parse_args([])))
    rng = np.random.default_rng(192)
    maxima = []
    for side in SIDES:
        arm = UrdfArm(urdf, side)
        limits = np.array([kin.setup.model.joint(n).range for n in JOINTS[side]])
        lo = np.maximum(limits[:, 0], arm.limits[:, 0])
        hi = np.minimum(limits[:, 1], arm.limits[:, 1])
        errors = []
        for q in rng.uniform(lo, hi, (200, 8)):
            actual = kin.fk(side, q)
            expected = arm.fk(q)
            delta = actual[:3] - expected[:3]
            rotations = Rotation.from_quat(
                np.stack([actual[3:], expected[3:]])[:, [1, 2, 3, 0]]
            )
            degrees = np.rad2deg((rotations[0].inv() * rotations[1]).magnitude())
            errors.append([*delta, np.linalg.norm(delta) * 1000, degrees])
        maximum = np.max(errors, axis=0)
        limit_error = np.abs(limits - arm.limits).max()
        print(
            f"{side} n=200 max translation={maximum[3]:.6f} mm, rotation={maximum[4]:.6f} deg, max limit delta={limit_error:.8g} rad; mean xyz delta (mm)={np.mean(errors, axis=0)[:3] * 1000}"
        )
        maxima.append([maximum[3], maximum[4], limit_error])
    translation_mm, rotation_deg, limit_delta = np.max(maxima, axis=0)
    assert limit_delta == 0, maxima
    assert rotation_deg < 0.5, maxima
    # MJCF shoulder mounts sit 1 mm outward from the URDF (measured max 1.000027 mm).
    assert translation_mm < 2.0, maxima
