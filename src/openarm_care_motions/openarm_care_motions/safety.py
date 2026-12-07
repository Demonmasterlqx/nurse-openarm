"""Check the care motion envelope and self-collision."""
import numpy as np
from openarm_mit_bringup.robot_model import CollisionCheck
from .trajectory import ACTION_PROFILES, HUG_GAP, LIMITS, MARGIN, OPEN, SIDES


class SafetyCheck(CollisionCheck):
    def validate(self, trajectory, name, entry=False):
        return self.check_path(trajectory, ACTION_PROFILES[name], entry, hug=name == "hug")

    def check_path(self, trajectory, profile, entry=False, hug=False, tcp_accel_limit=None):
        t = trajectory.grid()
        q, v, a = trajectory.sample(t)
        lo, hi = self.model.bounds.T
        # A freshly activated mock starts at the elbow's hard lower stop. Allow
        # only the measured starting clearance on the monotone entry to rest.
        moving = t >= trajectory.times[1] if entry else np.ones(len(t), dtype=bool)
        margin = np.minimum(q[moving, :14] - lo[:14], hi[:14] - q[moving, :14]).min()
        if margin < MARGIN or np.any(q < lo - 1e-12) or np.any(q > hi + 1e-12):
            raise ValueError(f"joint position out of range (motion clearance {margin:.4f} rad)")
        limits = LIMITS[profile]
        vmax, amax = abs(v[:, :14]).max(axis=0), abs(a[:, :14]).max()
        if np.any(vmax > limits.joint_velocity) or amax > limits.acceleration:
            raise ValueError(f"joint speed/acceleration exceeded {vmax}, {amax}")
        tips = [f"openarm_{s}_hand_tcp" for s in SIDES]
        arm_links = [[f"openarm_{s}_link{i}" for i in range(1, 8)] for s in SIDES]
        poses = self.model.fk(q, self.links + tips)
        tcp = [poses[k][:, :3, 3] for k in tips]
        speed = 0.0
        acceleration = 0.0
        for side, links in enumerate(arm_links):
            jac = [
                np.cross(
                    poses[k][:, :3, :3] @ self.model.chains[k][4], tcp[side] - poses[k][:, :3, 3]
                )
                for k in links
            ]
            vel = np.einsum("jti,tj->ti", jac, v[:, side * 7 : side * 7 + 7])
            speed = max(speed, np.linalg.norm(vel, axis=1).max())
            if tcp_accel_limit is not None:
                # Transport linear and angular acceleration down each rigid link.
                omega, alpha, linear = (np.zeros_like(vel) for _ in range(3))
                ends = [poses[k][:, :3, 3] for k in links[1:]] + [tcp[side]]
                for j, (k, end) in enumerate(zip(links, ends), 7 * side):
                    axis = poses[k][:, :3, :3] @ self.model.chains[k][4]
                    turn = axis * v[:, j, None]
                    alpha += axis * a[:, j, None] + np.cross(omega, turn)
                    omega += turn
                    arm = end - poses[k][:, :3, 3]
                    linear += np.cross(alpha, arm) + np.cross(omega, np.cross(omega, arm))
                acceleration = max(acceleration, np.linalg.norm(linear, axis=1).max())
        if tcp_accel_limit is not None and acceleration > tcp_accel_limit:
            raise ValueError(f"TCP acceleration {acceleration:.4f} m/s² exceeds {tcp_accel_limit}")
        if speed > limits.tcp_speed:
            raise ValueError(f"TCP speed {speed:.4f} m/s exceeds {limits.tcp_speed}")
        gap = np.linalg.norm(tcp[0][moving] - tcp[1][moving], axis=1).min()
        if hug and (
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
            **({"tcp_acceleration": float(acceleration)} if tcp_accel_limit is not None else {}),
        )
