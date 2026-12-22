"""kin - numpy forward kinematics of the R1-D upper body from the stock URDF, with calibration parameters.

Frames (all right-handed, metres):
  P  pelvis_link: rides the lift, does NOT turn with the waist. x forward, y left, z up. ("manip" frame of the old
     code = base_link with both lift stages at 0.20 = P shifted by a constant; here everything is expressed in P.)
  W  waist_yaw_link = P * Rz(q_waist + d_waist)
  chains from W: head (pitch 29, yaw 30) and the two arms (7 joints each) -> wrist_yaw_link -> dex1_base_link.
Calibration convention: q_model = q_measured + offset  (same as ff/kin.py).

  M = Model(urdf_path)
  M.link(side, q7, off7=None)            -> 4x4 T_W_wristyaw   (side 'left'/'right')
  M.dex(side, q7, off7=None)             -> 4x4 T_W_dex1base
  M.head(qp, qy, dp=0, dy=0)             -> 4x4 T_W_headyaw
  M.waist(qw, dw=0)                      -> 4x4 T_P_W
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
_HERE = os.path.dirname(os.path.abspath(__file__))
URDF_CANDIDATES = [os.environ.get("R1D_URDF", ""), os.path.join(_HERE, "r1d.urdf")]


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rodrigues(v):
    v = np.asarray(v, float)
    th = float(np.linalg.norm(v))
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def rotvec(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    th = math.acos(c)
    if th < 1e-9:
        return np.zeros(3)
    if math.pi - th < 1e-6:
        A = (R + np.eye(3)) / 2
        k = np.sqrt(np.maximum(np.diag(A), 0))
        i = int(np.argmax(k))
        k = A[:, i] / k[i]
        return th * k / np.linalg.norm(k)
    return th / (2 * math.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def T_from(rv, t):
    T = np.eye(4); T[:3, :3] = rodrigues(rv); T[:3, 3] = t
    return T


def T_to(T):
    return np.r_[rotvec(T[:3, :3]), T[:3, 3]]


def inv(T):
    Ti = np.eye(4); Ti[:3, :3] = T[:3, :3].T; Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def axis_T(axis, q):
    T = np.eye(4); T[:3, :3] = rodrigues(np.asarray(axis, float) * q)
    return T


class Model:
    def __init__(self, urdf=None):
        path = urdf or next(p for p in URDF_CANDIDATES if p and os.path.exists(p))
        self.path = path
        root = ET.parse(path).getroot()
        self.j = {}
        for j in root.iter("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            a = j.find("axis")
            ax = [float(v) for v in a.get("xyz").split()] if a is not None else [0, 0, 1]
            T = np.eye(4); T[:3, :3] = rpy_R(*rpy); T[:3, 3] = xyz
            l = j.find("limit")
            lim = (float(l.get("lower")), float(l.get("upper"))) if (l is not None and l.get("lower") is not None) else None
            self.j[j.get("name")] = {"T": T, "axis": np.array(ax, float), "type": j.get("type"),
                                     "parent": j.find("parent").get("link"), "child": j.find("child").get("link"), "lim": lim}
        self.arm = {s: [self.j[f"{s}_{a}_joint"] for a in ARM] for s in ("left", "right")}
        self.dexT = {s: self._fixed(f"{s}_wrist_yaw_link", f"{s}_dex1_base_link") for s in ("left", "right")}
        self.camT = {s: self._fixed(f"{s}_dex1_base_link", f"{s}_dex1_camera_link") for s in ("left", "right")}
        self.hp, self.hy = self.j["head_pitch_joint"], self.j["head_yaw_joint"]
        # pelvis in base_link at lift stage value s (each stage): for reference / floor height
        self.T_base_mount = self.j["lift_mount_joint"]["T"]
        self.T_s1, self.T_s2 = self.j["lift_stage1_joint"]["T"], self.j["lift_stage2_joint"]["T"]

    def _fixed(self, parent, child):
        for j in self.j.values():
            if j["parent"] == parent and j["child"] == child:
                return j["T"].copy()
        raise KeyError((parent, child))

    def pelvis_in_base(self, h_units):
        """T_base_pelvis for a height_state reading (units ~ mm of total travel; each stage moves h/2000 m)."""
        s = h_units / 2000.0
        T = self.T_base_mount @ self.T_s1 @ self.T_s2
        T = T.copy(); T[2, 3] += 2 * s
        return T

    def waist(self, qw, dw=0.0):
        return axis_T([0, 0, 1], qw + dw)

    def link(self, side, q, off=None, upto=7):
        T = np.eye(4)
        for i, j in enumerate(self.arm[side][:upto]):
            T = T @ j["T"] @ axis_T(j["axis"], q[i] + (0.0 if off is None else off[i]))
        return T

    def dex(self, side, q, off=None):
        return self.link(side, q, off) @ self.dexT[side]

    def arm_points(self, side, q):
        """positions (in W) of shoulder, elbow, wrist-yaw link origin, dex base, finger tip (x = 0.143)"""
        T = np.eye(4); out = []
        for i, j in enumerate(self.arm[side]):
            T = T @ j["T"] @ axis_T(j["axis"], q[i])
            if i in (0, 3, 6):
                out.append(T[:3, 3].copy())
        D = T @ self.dexT[side]
        out.append(D[:3, 3].copy()); out.append(D[:3, 3] + 0.143 * D[:3, 0])
        return np.array(out), D

    def head(self, qp, qy, dp=0.0, dy=0.0):
        return self.hp["T"] @ axis_T(self.hp["axis"], qp + dp) @ self.hy["T"] @ axis_T(self.hy["axis"], qy + dy)

    def limits(self, side):
        return np.array([j["lim"] for j in self.arm[side]])


if __name__ == "__main__":
    M = Model()
    print("urdf", M.path)
    q = [0.038, 0.735, -0.028, -0.108, -0.053, -0.287, -0.173]
    print("left INIT dex in W:\n", np.round(M.dex("left", q), 4))
    print("pelvis in base at h=530:", np.round(M.pelvis_in_base(530)[:3, 3], 4))
    print("nominal wrist cam in dex:\n", np.round(M.camT["left"], 4))
