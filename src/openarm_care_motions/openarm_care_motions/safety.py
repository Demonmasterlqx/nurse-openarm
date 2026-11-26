"""Sample the splines against the v1 URDF, including both mimic fingers."""

from itertools import combinations
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import numpy as np

from _care_collision import CollisionMeshes
from .model import origin, vector
from .trajectory import ACCELERATION, HUG_GAP, MARGIN, OPEN, SIDES, TCP_SPEED, VELOCITY


def stl_triangles(path):
    dtype = [("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")]
    with path.open("rb") as f:
        f.seek(80)
        count = np.fromfile(f, "<u4", 1).item()
        return np.fromfile(f, dtype, count)["vertices"]


class SafetyCheck:
    def __init__(self, model):
        self.model = model
        self.links, triangles = [], []
        for link in model.root.findall("link"):
            for c in link.findall("collision"):
                mesh = c.find("geometry/mesh")
                local = origin(c.find("origin"))
                path = model.share / mesh.get("filename").removeprefix(
                    "package://openarm_description/"
                )
                xyz = stl_triangles(path) * vector(mesh, "scale")
                triangles.append(xyz @ local[:3, :3].T + local[:3, 3])
                self.links.append(link.get("name"))
        config = get_package_share_path("openarm_bimanual_moveit_config")
        srdf = ET.parse(config / "config/openarm_v1.0/openarm_bimanual.srdf")
        excluded = {
            frozenset((p.get("link1"), p.get("link2")))
            for p in srdf.findall("disable_collisions")
            if p.get("reason") == "Adjacent"
        }
        pairs = [
            (i, j)
            for i, j in combinations(range(len(self.links)), 2)
            if frozenset((self.links[i], self.links[j])) not in excluded
        ]
        self.meshes = CollisionMeshes(triangles, pairs)

    def validate(self, trajectory, name, entry=False):
        t = trajectory.grid()
        q, v, a = trajectory.sample(t)
        if not np.isfinite([q, v, a]).all():
            raise ValueError("non-finite trajectory")
        lo, hi = self.model.bounds.T
        # A freshly activated mock starts at the elbow's hard lower stop. Allow
        # only the measured starting clearance on the monotone entry to rest.
        moving = t >= trajectory.times[1] if entry else np.ones(len(t), dtype=bool)
        margin = np.minimum(q[moving, :14] - lo[:14], hi[:14] - q[moving, :14]).min()
        if margin < MARGIN or np.any(q < lo - 1e-12) or np.any(q > hi + 1e-12):
            raise ValueError(f"joint position out of range (motion clearance {margin:.4f} rad)")
        vmax, amax = abs(v[:, :14]).max(axis=0), abs(a[:, :14]).max()
        if np.any(vmax > VELOCITY) or amax > ACCELERATION:
            raise ValueError(f"joint speed/acceleration exceeded {vmax}, {amax}")
        tips = [f"openarm_{s}_hand_tcp" for s in SIDES]
        arm_links = [[f"openarm_{s}_link{i}" for i in range(1, 8)] for s in SIDES]
        poses = self.model.fk(q, self.links + tips)
        tcp = [poses[k][:, :3, 3] for k in tips]
        speed = 0.0
        for side, links in enumerate(arm_links):
            jac = [
                np.cross(
                    poses[k][:, :3, :3] @ self.model.chains[k][4], tcp[side] - poses[k][:, :3, 3]
                )
                for k in links
            ]
            vel = np.einsum("jti,tj->ti", jac, v[:, side * 7 : side * 7 + 7])
            speed = max(speed, np.linalg.norm(vel, axis=1).max())
        if speed > TCP_SPEED:
            raise ValueError(f"TCP speed {speed:.4f} m/s exceeds {TCP_SPEED}")
        gap = np.linalg.norm(tcp[0][moving] - tcp[1][moving], axis=1).min()
        if name == "hug" and (
            gap < HUG_GAP
            or not np.allclose(q[moving, 14:], OPEN)
            or min(p[moving, 0].min() for p in tcp) <= 0
        ):
            raise ValueError("hug requires open fingers, forward TCPs and torso clearance")
        hit = self.meshes.first_contact(np.stack([poses[k] for k in self.links], axis=1))
        if hit is not None:
            sample, i, j = hit
            raise ValueError(f"collision at {t[sample]:.2f}s: {self.links[i]} / {self.links[j]}")
        return dict(
            samples=len(t),
            margin=float(margin),
            proximal=float(vmax.reshape(2, 7)[:, :4].max()),
            distal=float(vmax.reshape(2, 7)[:, 4:].max()),
            acceleration=float(amax),
            tcp_speed=float(speed),
            gap=float(gap),
            contacts=0,
        )
