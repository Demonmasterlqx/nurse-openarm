"""Forward kinematics and sampled self-collision for the active bimanual description."""

from itertools import combinations
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.wait_for_message import wait_for_message
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from _openarm_collision import CollisionMeshes

from .motion_clients import SIDES, fresh

JOINTS = [f"openarm_{s}_joint{i}" for s in SIDES for i in range(1, 8)]
FINGERS = [f"openarm_{s}_finger_joint1" for s in SIDES]


POSE_TOLERANCE = 0.01  # rad, care motion arm position tolerance
STOPPED_SPEED = 0.05  # rad/s, JTC stopped velocity tolerance
FINGER_TOLERANCE = 0.003  # m, care motion start tolerance


def joint_values(names, values, required):
    fields = dict(zip(names, values))
    missing = set(required) - fields.keys()
    if missing:
        raise ValueError(f"/joint_states missing {', '.join(sorted(missing))}")
    ordered = np.array([fields[n] for n in required])
    if not np.isfinite(ordered).all():
        raise ValueError("nonfinite /joint_states")
    return ordered


def positions(msg):
    return joint_values(msg.name, msg.position, JOINTS + FINGERS)


def resting_positions(msg, now, finger_speed=None):
    if not fresh(msg, now):
        raise ValueError("stale /joint_states")
    q = positions(msg)
    velocity = joint_values(msg.name, msg.velocity, JOINTS + FINGERS)
    if max(abs(velocity[:14])) > STOPPED_SPEED:
        raise ValueError("arm is moving")
    if finger_speed is not None and max(abs(velocity[14:])) > finger_speed:
        raise ValueError("finger is moving")
    return q


def online_model(node):
    ok, msg = wait_for_message(
        String,
        node,
        "/robot_description",
        time_to_wait=5.0,
        qos_profile=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    if not ok:
        raise TimeoutError("missing /robot_description")
    return Model(msg.data)


def vector(element, key):
    return np.fromstring(element.get(key), sep=" ")


def origin(element):
    matrix = np.eye(4)
    if element is not None:
        matrix[:3, :3] = Rotation.from_euler(
            "xyz", np.fromstring(element.get("rpy", "0 0 0"), sep=" ")
        ).as_matrix()
        matrix[:3, 3] = np.fromstring(element.get("xyz", "0 0 0"), sep=" ")
    return matrix


class Model:
    def __init__(self, xml=None):
        if xml is None:
            package = get_package_share_path("nursing_openarm_model")
            xml = (package / "urdf/nursing_openarm.urdf").read_text()
        self.root = ET.fromstring(xml)
        names = JOINTS + FINGERS
        self.chains = {}
        for j in self.root.findall("joint"):
            name, kind = j.get("name"), j.get("type")
            mimic = j.find("mimic")
            driver = mimic.get("joint") if mimic is not None else name
            if kind == "fixed":
                source = None
            elif kind == "continuous":
                source = driver
            else:
                source = names.index(driver)
            self.chains[j.find("child").get("link")] = (
                j.find("parent").get("link"),
                origin(j.find("origin")),
                kind,
                source,
                vector(j.find("axis"), "xyz") if kind != "fixed" else None,
                float(mimic.get("multiplier", 1)) if mimic is not None else 1.0,
                float(mimic.get("offset", 0)) if mimic is not None else 0.0,
            )
        links = {link.get("name") for link in self.root.findall("link")}
        (self.root_link,) = links - self.chains.keys()
        self.bounds = np.array(
            [
                [
                    float(self.root.find(f"joint[@name='{n}']/limit").get(k))
                    for k in ("lower", "upper")
                ]
                for n in names
            ]
        )

    def fk(self, q, links, *, passive=None):
        """Link frames in the URDF root, with passive wheels parked at zero by default."""
        q = np.atleast_2d(q)
        passive = {} if passive is None else passive
        poses = {self.root_link: np.broadcast_to(np.eye(4), (len(q), 4, 4))}

        def pose(link):
            if link not in poses:
                parent, zero, kind, i, axis, multiplier, offset = self.chains[link]
                transform = pose(parent) @ zero
                if kind in ("revolute", "continuous"):
                    if kind == "continuous":
                        angle = np.broadcast_to(passive.get(i, 0.0), len(q))
                    else:
                        angle = q[:, i] * multiplier + offset
                    transform[:, :3, :3] = (
                        transform[:, :3, :3]
                        @ Rotation.from_rotvec(angle[:, None] * axis).as_matrix()
                    )
                elif kind == "prismatic":
                    transform[:, :3, 3] += (transform[:, :3, :3] @ axis) * (
                        q[:, i, None] * multiplier + offset
                    )
                poses[link] = transform
            return poses[link]

        return {link: pose(link) for link in links}


def stl_triangles(path):
    dtype = [("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")]
    with path.open("rb") as f:
        f.seek(80)
        count = np.fromfile(f, "<u4", 1).item()
        return np.fromfile(f, dtype, count)["vertices"]


def collision_geometry(collision):
    """Read collision-local STL triangles (metres) or a cylinder (radius, length)."""
    geometry, = collision.find("geometry")
    if geometry.tag == "mesh":
        package, filename = geometry.attrib["filename"].removeprefix("package://").split("/", 1)
        return stl_triangles(get_package_share_path(package) / filename) * np.fromstring(
            geometry.get("scale", "1 1 1"), sep=" "
        )
    if geometry.tag == "cylinder":
        return float(geometry.attrib["radius"]), float(geometry.attrib["length"])
    raise ValueError(f"Unsupported collision geometry {geometry.tag}")


class CollisionCheck:
    def __init__(self, model):
        self.model = model
        self.links, geometry, local = [], [], []
        for link in model.root.findall("link"):
            for c in link.findall("collision"):
                self.links.append(link.get("name"))
                geometry.append(collision_geometry(c))
                local.append(origin(c.find("origin")))
        self.local = np.stack(local)
        config = get_package_share_path("openarm_bimanual_moveit_config")
        srdf = ET.parse(config / "config/openarm_bimanual.srdf")

        def rigid_body(link):
            while link in model.chains and model.chains[link][2] == "fixed":
                link = model.chains[link][0]
            return link

        excluded = {
            frozenset((p.get("link1"), p.get("link2")))
            for p in srdf.findall("disable_collisions")
            if p.get("reason") == "Adjacent"
        }
        pairs = [
            (i, j)
            for i, j in combinations(range(len(self.links)), 2)
            if rigid_body(self.links[i]) != rigid_body(self.links[j])
            and frozenset((self.links[i], self.links[j])) not in excluded
        ]
        self.meshes = CollisionMeshes(geometry, pairs)

    def check_collisions(self, q, t, poses=None):
        if poses is None:
            poses = self.model.fk(q, self.links)
        hit = self.meshes.first_contact(np.stack([poses[k] for k in self.links], axis=1) @ self.local)
        if hit is not None:
            sample, i, j = hit
            raise ValueError(f"collision at {t[sample]:.3f}s: {self.links[i]} / {self.links[j]}")
