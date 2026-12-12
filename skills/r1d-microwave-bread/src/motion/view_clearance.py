"""Keep the upper arm, elbow and forearm out of the head camera's view of the hand: score how much they cover it, and
give a joint step in the fingertip task's null space (the elbow swing) that lowers it without moving the fingertip."""
from __future__ import annotations

from typing import Callable, Dict, List, Optional, Sequence, Tuple

import mujoco
import numpy as np

HALF_FOV_X = 1.15    # head camera half field of view, across (rad)
HALF_FOV_Y = 0.95    # head camera half field of view, up and down (rad)
CENTRE_RAD = 0.6     # spread of the extra weight on the picture's middle (rad)
REF_M = 0.3          # link distance from the camera that scores 1 (m)
HAND_WEIGHT = 4.0    # extra weight for covering the hand itself
CLEAR_RAD = 0.26     # wanted angle from a link's edge to the camera's ray to the hand (rad)
SOFT_RAD = 0.05      # softness of those limits (rad)
LINK_RADIUS_M = 0.05 # rough half-width of an arm link (m)
STEP_MAX_RAD = 0.015 # largest joint change per view step (rad)
GAIN = 0.5           # joint step per unit of score gradient, before the cap (rad)
DAMPING = 1e-3


class ViewClearance:
    def __init__(self, kin, side: str, camera_pose: Callable[[], np.ndarray], tip_site: str, free: Sequence[str]):
        """camera_pose: 4x4 world pose of the head camera (OpenCV axes: z forward, x right, y down) at kin's state."""
        m = kin.m
        self.kin, self.camera_pose, self.free = kin, camera_pose, list(free)
        bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
        self.upper = bid(f"{side}_shoulder_yaw_link")
        self.elbow = bid(f"{side}_elbow_link")
        self.wrist = bid(f"{side}_wrist_roll_link")
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, tip_site)
        self.dofs = [int(m.jnt_dofadr[kin._jid(n)]) for n in self.free]
        self.adrs = [int(m.jnt_qposadr[kin._jid(n)]) for n in self.free]
        self._jp, self._jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))

    def _points(self) -> List[Tuple[int, np.ndarray]]:
        d = self.kin.d
        e, w = d.xpos[self.elbow].copy(), d.xpos[self.wrist].copy()
        return [(self.upper, d.xpos[self.upper].copy()), (self.elbow, e),
                (self.elbow, e + (w - e) / 3.0), (self.elbow, e + (w - e) * 2.0 / 3.0)]

    @staticmethod
    def _score(T_wc: np.ndarray, P: np.ndarray, tip: np.ndarray) -> float:
        """How much an arm point at world P covers the picture, and the hand (world tip) in it."""
        R, c = T_wc[:3, :3], T_wc[:3, 3]
        p = R.T @ (P - c)
        if p[2] < 0.02:
            return 0.0  # behind the camera
        dist = float(np.linalg.norm(p))
        size = float(np.arctan(LINK_RADIUS_M / dist))
        ax, ay = float(np.arctan2(p[0], p[2])), float(np.arctan2(p[1], p[2]))
        inside = 1.0 / (1.0 + np.exp((abs(ax) - HALF_FOV_X - size) / SOFT_RAD)) / (1.0 + np.exp((abs(ay) - HALF_FOV_Y - size) / SOFT_RAD))
        centre = 0.3 + 0.7 * np.exp(-(ax * ax + ay * ay) / (2 * CENTRE_RAD ** 2))
        cover = inside * centre * (size / np.arctan(LINK_RADIUS_M / REF_M)) ** 2
        t = R.T @ (tip - c)
        theta = float(np.arccos(np.clip(p @ t / (dist * np.linalg.norm(t)), -1.0, 1.0)))
        gap = CLEAR_RAD + size - theta
        return float(cover + HAND_WEIGHT * SOFT_RAD * np.logaddexp(0.0, gap / SOFT_RAD))

    def _tip(self) -> np.ndarray:
        return self.kin.d.site_xpos[self.site].copy()

    def score(self) -> float:
        """How much the arm covers the head camera's view of the hand, at the kinematics' current state."""
        mujoco.mj_kinematics(self.kin.m, self.kin.d)
        T, tip = self.camera_pose(), self._tip()
        return sum(self._score(T, P, tip) for _, P in self._points())

    def null_step(self) -> Optional[Dict[str, float]]:
        """A joint step (free joint -> change, rad) that lowers the score without moving the fingertip, at the
        kinematics' current state; None when there is nothing to gain."""
        m, d = self.kin.m, self.kin.d
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        T, tip = self.camera_pose(), self._tip()
        grad = np.zeros(len(self.dofs))
        eps = 1e-3
        for body, P in self._points():
            g = np.zeros(3)
            for k in range(3):
                dP = np.zeros(3)
                dP[k] = eps
                g[k] = (self._score(T, P + dP, tip) - self._score(T, P - dP, tip)) / (2 * eps)
            if not g.any():
                continue
            mujoco.mj_jac(m, d, self._jp, None, P, body)
            grad += self._jp[:, self.dofs].T @ g
        if not grad.any():
            return None
        mujoco.mj_jacSite(m, d, self._jp, self._jr, self.site)
        J = np.vstack([self._jp[:, self.dofs], self._jr[:, self.dofs]])
        N = np.eye(len(self.dofs)) - J.T @ np.linalg.solve(J @ J.T + DAMPING * np.eye(6), J)
        dq = -GAIN * (N @ grad)
        peak = float(np.max(np.abs(dq)))
        if peak < 1e-4:
            return None
        if peak > STEP_MAX_RAD:
            dq *= STEP_MAX_RAD / peak
        return dict(zip(self.free, dq.tolist(), strict=False))


def head_camera_pose(robot, kin) -> Optional[Callable[[], np.ndarray]]:
    """A function giving the head camera's 4x4 world pose at kin's state, from the camera calibration, else the model's
    camera; None without either."""
    cal = getattr(getattr(robot, "cameras", None), "calibration", None)
    if cal and cal.get("T_link_cam") is not None and cal.get("link"):
        T_lc = np.asarray(cal["T_link_cam"], dtype=float)
        return lambda: kin.body_pose(cal["link"]) @ T_lc
    cid = mujoco.mj_name2id(kin.m, mujoco.mjtObj.mjOBJ_CAMERA, "head")
    if cid < 0:
        return None
    flip = np.diag([1.0, -1.0, -1.0])  # MuJoCo cameras look along -z with y up; OpenCV looks along z with y down

    def pose() -> np.ndarray:
        mujoco.mj_camlight(kin.m, kin.d)  # camera poses are not part of mj_kinematics
        T = np.eye(4)
        T[:3, :3] = kin.d.cam_xmat[cid].reshape(3, 3) @ flip
        T[:3, 3] = kin.d.cam_xpos[cid]
        return T
    return pose
