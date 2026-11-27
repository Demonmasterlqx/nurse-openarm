#!/usr/bin/env python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Build the v1 IK model from the installed default bimanual preset."""

import argparse
import subprocess
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_path
from scipy.spatial.transform import Rotation


SIDES = ("right", "left")


def numbers(values):
    return " ".join(f"{value:.15g}" for value in values)


def generate(urdf):
    links = {link.get("name"): link for link in urdf.findall("link")}
    children = {}
    for joint in urdf.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)

    model = ET.Element("mujoco", model="openarm_v1_bimanual")
    # Uppercase denotes extrinsic rotations, matching URDF's fixed-axis RPY.
    ET.SubElement(model, "compiler", angle="radian", eulerseq="XYZ")
    world = ET.SubElement(model, "worldbody")
    equality = ET.SubElement(model, "equality")
    actuators = ET.SubElement(model, "actuator")

    def add_link(parent, name, **pose):
        body = ET.SubElement(parent, "body", name=name, **pose)
        inertial = links[name].find("inertial")
        if inertial is not None:
            origin = inertial.find("origin")
            rotation = Rotation.from_euler(
                "xyz", np.fromstring(origin.get("rpy"), sep=" ")
            ).as_matrix()
            tensor = inertial.find("inertia")
            xx, yy, zz, xy, xz, yz = (
                float(tensor.get(key))
                for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
            )
            matrix = rotation @ [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]] @ rotation.T
            ET.SubElement(
                body,
                "inertial",
                pos=origin.get("xyz"),
                mass=inertial.find("mass").get("value"),
                fullinertia=numbers(
                    [*matrix.diagonal(), matrix[0, 1], matrix[0, 2], matrix[1, 2]]
                ),
            )
        return body

    def add_chain(parent, joint, side):
        name = joint.find("child").get("link")
        origin = joint.find("origin")
        body = add_link(parent, name, pos=origin.get("xyz"), euler=origin.get("rpy"))
        if joint.get("type") != "fixed":
            joint_name = joint.get("name")
            kind = {"prismatic": "slide", "revolute": "hinge"}[joint.get("type")]
            limit = joint.find("limit")
            bounds = f"{limit.get('lower')} {limit.get('upper')}"
            ET.SubElement(
                body,
                "joint",
                name=joint_name,
                type=kind,
                axis=joint.find("axis").get("xyz"),
                range=bounds,
            )
            mimic = joint.find("mimic")
            if mimic is None:
                actuator = (
                    joint_name.removeprefix("openarm_").replace(
                        "finger_joint1", "finger1"
                    )
                    + "_ctrl"
                )
                ET.SubElement(
                    actuators,
                    "position",
                    name=actuator,
                    joint=joint_name,
                    ctrlrange=bounds,
                )
            else:
                ET.SubElement(
                    equality,
                    "joint",
                    joint1=joint_name,
                    joint2=mimic.get("joint"),
                    polycoef=f"{mimic.get('offset')} {mimic.get('multiplier')} 0 0 0",
                )
        if name == f"openarm_{side}_hand":
            ET.SubElement(body, "site", name=f"{side}_ee_control_point")
        for child in children.get(name, []):
            add_chain(body, child, side)

    base = add_link(world, "openarm_body_link0")
    mounts = {j.find("child").get("link"): j for j in children[base.get("name")]}
    shoulders = [mounts[f"openarm_{side}_link0"] for side in SIDES]
    midpoint = np.mean(
        [np.fromstring(j.find("origin").get("xyz"), sep=" ") for j in shoulders], axis=0
    )
    ET.SubElement(base, "site", name="arm_origin", pos=numbers(midpoint))
    for side, mount in zip(SIDES, shoulders):
        add_chain(base, mount, side)
    ET.SubElement(ET.SubElement(model, "keyframe"), "key", name="home")
    return model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).resolve().parents[2]
        / "src/openarm_vr_ik/models/openarm_v1_bimanual.xml",
    )
    args = parser.parse_args()
    xacro = get_package_share_path("openarm_description") / "urdf/openarm.urdf.xacro"
    xml = subprocess.check_output(
        [
            "xacro",
            str(xacro),
            "robot_preset:=v1/default_bimanual",
            "use_fake_hardware:=true",
        ]
    )
    model = generate(ET.fromstring(xml))
    ET.indent(model, space="  ")
    ET.ElementTree(model).write(args.output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
