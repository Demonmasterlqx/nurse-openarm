# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import argparse
import subprocess
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import PyKDL as kdl
from ament_index_python.packages import get_package_share_path
from openarm_control import Kinematics, register_common_args, setup_from_args
from openarm_vr_ik.feedback import ArmNode, kinematics_from_description
from openarm_vr_ik.mapping import JOINTS, SIDES
from scipy.spatial.transform import Rotation


V1_XML = (
    Path(__file__).resolve().parents[2]
    / "src/openarm_vr_ik/models/openarm_v1_bimanual.xml"
)
MODEL_CASES = (
    ("v1.0", V1_XML, "hand"),
    ("v2.0", None, "ee_base_link"),
)


def load_urdf(arm_type):
    xacro = get_package_share_path("openarm_description") / "urdf/openarm.urdf.xacro"
    xml = subprocess.check_output(
        [
            "xacro",
            str(xacro),
            f"robot_preset:={arm_type.split('.')[0]}/default_bimanual",
            "ros2_control:=true",
            "use_fake_hardware:=true",
        ]
    )
    return ElementTree.fromstring(xml)


def vector(text):
    return kdl.Vector(*map(float, text.split()))


class UrdfArm:
    def __init__(self, urdf, side, tip):
        joints = {j.find("child").get("link"): j for j in urdf.findall("joint")}
        by_name = {j.get("name"): j for j in urdf.findall("joint")}
        link = f"openarm_{side}_{tip}"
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
        self.chain = chain
        self.solver = kdl.ChainFkSolverPos_recursive(chain)
        self.limits = np.array(
            [
                [float(by_name[n].find("limit").get(k)) for k in ("lower", "upper")]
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
        return np.array([frame.p.x(), frame.p.y(), frame.p.z() - 0.697, w, x, y, z])


def model_args(xml):
    parser = argparse.ArgumentParser()
    register_common_args(parser)
    return parser.parse_args([] if xml is None else ["--xml", str(xml)])


def kin_for(xml):
    return Kinematics(setup_from_args(model_args(xml)))


def test_generated_v1_limits_match_urdf():
    model = kin_for(V1_XML).setup.model
    urdf = load_urdf("v1.0")
    for side in SIDES:
        for name in JOINTS[side][:7]:
            limit = urdf.find(f"joint[@name='{name}']/limit")
            bounds = [float(limit.attrib[k]) for k in ("lower", "upper")]
            np.testing.assert_array_equal(model.joint(name).range, bounds)
            actuator = model.actuator(name.removeprefix("openarm_") + "_ctrl")
            np.testing.assert_array_equal(actuator.ctrlrange, bounds)


def test_model_consistency():
    rng = np.random.default_rng(192)
    for arm_type, xml, tip in MODEL_CASES:
        urdf = load_urdf(arm_type)
        kin = kinematics_from_description(model_args(xml), urdf)
        maxima = []
        for side in SIDES:
            arm = UrdfArm(urdf, side, tip)
            model_limits = np.array(
                [kin.setup.model.joint(n).range for n in JOINTS[side]]
            )
            for name, bounds in zip(JOINTS[side][:7], arm.limits[:7]):
                actuator = name.removeprefix("openarm_") + "_ctrl"
                np.testing.assert_array_equal(kin.setup.model.actuator(actuator).ctrlrange, bounds)
            lo = np.maximum(model_limits[:, 0], arm.limits[:, 0])
            hi = np.minimum(model_limits[:, 1], arm.limits[:, 1])
            errors = []
            for q in rng.uniform(lo, hi, (200, 8)):
                actual = kin.fk(side, q)
                expected = arm.fk(q)
                delta = actual[:3] - expected[:3]
                rotations = Rotation.from_quat(
                    np.stack([actual[3:], expected[3:]])[:, [1, 2, 3, 0]]
                )
                degrees = np.rad2deg((rotations[0].inv() * rotations[1]).magnitude())
                errors.append([np.linalg.norm(delta) * 1000, degrees])
            translation, rotation = np.max(errors, axis=0)
            limit_error = np.abs(model_limits - arm.limits).max()
            print(
                f"{arm_type} {side} n=200 max translation={translation:.6f} mm, "
                f"rotation={rotation:.6f} deg, max limit delta={limit_error:.8g}"
            )
            maxima.append([translation, rotation, limit_error])
        translation_mm, rotation_deg, limit_delta = np.max(maxima, axis=0)
        assert limit_delta == 0, (arm_type, maxima)
        assert translation_mm < (1.0 if arm_type == "v1.0" else 2.0), (
            arm_type,
            maxima,
        )
        assert rotation_deg < 0.5, (arm_type, maxima)


def test_direct_v2_gripper_uses_mjcf_endpoint(monkeypatch):
    from std_msgs.msg import String

    subs = {}
    node = ArmNode.__new__(ArmNode)
    monkeypatch.setattr(node, "parameter", lambda name, default: default)
    monkeypatch.setattr(
        node,
        "create_subscription",
        lambda typ, topic, cb, qos: subs.update({topic: cb}),
    )
    node.configure_feedback(model_args(None))
    subs["/robot_description"](
        String(data=ElementTree.tostring(load_urdf("v2.0"), encoding="unicode"))
    )
    for s, sign in zip(SIDES, (-1, 1)):
        np.testing.assert_allclose(
            node.grippers[s].to_ros(sign * np.pi / 8), sign * 0.7854 / 2, rtol=1e-5
        )
