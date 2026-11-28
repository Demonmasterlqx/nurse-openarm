"""Check the care motion envelope and self-collision."""
import numpy as np
from openarm_mit_bringup.robot_model import CollisionCheck
from .trajectory import ACTION_PROFILES, HUG_GAP, LIMITS, MARGIN, OPEN, SIDES


class SafetyCheck(CollisionCheck):
    def check_stop_bounds(self, q, entry):
        lo, hi = self.model.bounds.T
        lower, upper = lo.copy(), hi.copy()
        lower[:14] += MARGIN
        upper[:14] -= MARGIN
        if entry:
            lower = np.maximum(lo, np.minimum(lower, q[0]))
            upper = np.minimum(hi, np.maximum(upper, q[0]))
        if np.any(q < lower - 1e-12) or np.any(q > upper + 1e-12):
            raise ValueError("cancel stop exceeds joint clearance")

    def validate(self, trajectory, name, entry=False):
        t = trajectory.grid()
        q, v, a = trajectory.sample(t)
        lo, hi = self.model.bounds.T
        # A freshly activated mock starts at the elbow's hard lower stop. Allow
        # only the measured starting clearance on the monotone entry to rest.
        moving = t >= trajectory.times[1] if entry else np.ones(len(t), dtype=bool)
        margin = np.minimum(q[moving, :14] - lo[:14], hi[:14] - q[moving, :14]).min()
        if margin < MARGIN or np.any(q < lo - 1e-12) or np.any(q > hi + 1e-12):
            raise ValueError(f"joint position out of range (motion clearance {margin:.4f} rad)")
        limits = LIMITS[ACTION_PROFILES[name]]
        vmax, amax = abs(v[:, :14]).max(axis=0), abs(a[:, :14]).max()
        if np.any(vmax > limits.joint_velocity) or amax > limits.acceleration:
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
        if speed > limits.tcp_speed:
            raise ValueError(f"TCP speed {speed:.4f} m/s exceeds {limits.tcp_speed}")
        gap = np.linalg.norm(tcp[0][moving] - tcp[1][moving], axis=1).min()
        if name == "hug" and (
            gap < HUG_GAP
            or not np.allclose(q[moving, 14:], OPEN)
            or min(p[moving, 0].min() for p in tcp) <= 0
        ):
            raise ValueError("hug requires open fingers, forward TCPs and torso clearance")
        self.check_collisions(q, t, poses)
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
