"""Batched forward kinematics from the expanded v1 bimanual preset."""

from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import numpy as np
from scipy.spatial.transform import Rotation
import xacro

from .trajectory import FINGERS, JOINTS


def vector(element, key):
    return np.fromstring(element.get(key), sep=" ")


def origin(element):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", vector(element, "rpy")).as_matrix()
    matrix[:3, 3] = vector(element, "xyz")
    return matrix


class Model:
    def __init__(self):
        self.share = get_package_share_path("openarm_description")
        xml = xacro.process_file(
            str(self.share / "urdf/openarm.urdf.xacro"),
            mappings={"robot_preset": "v1/default_bimanual", "use_fake_hardware": "true"},
        ).toxml()
        self.root = ET.fromstring(xml)
        names = JOINTS + FINGERS
        self.chains = {}
        for j in self.root.findall("joint"):
            name, kind = j.get("name"), j.get("type")
            mimic = j.find("mimic")
            driver = mimic.get("joint") if mimic is not None else name
            self.chains[j.find("child").get("link")] = (
                j.find("parent").get("link"),
                origin(j.find("origin")),
                kind,
                names.index(driver) if kind != "fixed" else None,
                vector(j.find("axis"), "xyz") if kind != "fixed" else None,
            )
        self.bounds = np.array(
            [
                [
                    float(self.root.find(f"joint[@name='{n}']/limit").get(k))
                    for k in ("lower", "upper")
                ]
                for n in names
            ]
        )

    def fk(self, q, links):
        q = np.atleast_2d(q)
        poses = {"world": np.broadcast_to(np.eye(4), (len(q), 4, 4))}

        def pose(link):
            if link not in poses:
                parent, zero, kind, i, axis = self.chains[link]
                transform = pose(parent) @ zero
                if kind == "revolute":
                    transform[:, :3, :3] = (
                        transform[:, :3, :3]
                        @ Rotation.from_rotvec(q[:, i, None] * axis).as_matrix()
                    )
                elif kind == "prismatic":
                    transform[:, :3, 3] += (transform[:, :3, :3] @ axis) * q[:, i, None]
                poses[link] = transform
            return poses[link]

        return {link: pose(link) for link in links}
