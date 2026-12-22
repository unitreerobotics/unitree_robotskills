"""r1model - the calibrated kinematic + camera model of THIS robot for task code.

    from r1model import Cal
    C = Cal()                                   # model.json next to this file (the calibrated model of one robot)
    C.tip("left", q7, waist)                    # fingertip point in the pelvis frame P (metres)
    C.dex("left", q7, waist)                    # 4x4 gripper base pose in P
    C.wrist_cam("left", q7, waist)              # 4x4 wrist camera (OpenCV optical frame) in P; C.wrist_K/D[side] intrinsics
    C.head_cam(pitch, yaw, waist, eye="left")   # 4x4 head eye (RAW 1280x1088 image, factory K / D in cams.py) in P
    C.to_manip(p_P, height)                     # P -> the old "manip" frame of sidepick / guard / see.py
Frames: P = pelvis (rides the lift, x forward, y left, z up, origin on the waist axis). q = joint READINGS from
lowstate / r1ctl; the model adds the calibrated zero offsets itself (q_model = q_reading + offset).
Head rule: the head yaw joint has ~50 mrad of play - reach every head pose with sc.head_to() (yaw increasing at the
end); the head mount in this model is only valid for poses reached that way.
"""
import json
import os

import numpy as np

import kin

TIP_X = 0.143


class Cal:
    def __init__(self, path=None):
        self.path = path or os.environ.get("R1D_MODEL") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "model.json")
        self.j = j = json.load(open(self.path))
        self.M = kin.Model()
        self.off = {s: np.array(j.get("off_" + s, [0.0] * 7), float) for s in ("left", "right")}
        self.B = {s: np.array(j["B_" + s], float) if "B_" + s in j else np.eye(4) for s in ("left", "right")}
        self.comp = {s: np.array(j.get("c_" + s, [0.0] * 4), float) for s in ("left", "right")}
        self.X = {s: np.array(j["X_" + s], float) for s in ("left", "right") if "X_" + s in j}
        self.wrist_K = {s: np.array(j["wrist"][s]["K"], float) for s in j.get("wrist", {})}
        self.wrist_D = {s: np.array(j["wrist"][s]["D"], float) for s in j.get("wrist", {})}
        self.kw = float(j.get("waist_scale", 1.0)); self.ky = float(j.get("head_yaw_scale", 1.0)); self.dp = float(j.get("dp_head_pitch", 0.0))
        self.X_head = np.array(j["X_head_left"], float) if "X_head_left" in j else None
        self.E = np.array(j["E_right_in_left"], float) if "E_right_in_left" in j else np.eye(4)
        self.tip_dz = {s: float(j.get("tip_dz", {}).get(s, 0.0)) for s in ("left", "right")}     # measured by touching the table
        self.tip_x = float(j.get("tip_x", TIP_X))        # finger tip along the gripper x axis (bimanual touch: 0.1517, URDF 0.143)

    def link(self, side, q, waist=0.0, tau=None):
        off = self.off[side].copy()
        if tau is not None:
            off[:4] += self.comp[side] * np.asarray(tau, float)[:4]
        return self.M.waist(waist * self.kw) @ self.B[side] @ self.M.link(side, np.asarray(q, float), off)

    def dex(self, side, q, waist=0.0, tau=None):
        return self.link(side, q, waist, tau) @ self.M.dexT[side]

    def tip(self, side, q, waist=0.0, tau=None):
        T = self.dex(side, q, waist, tau)
        return T[:3, 3] + self.tip_x * T[:3, 0] + np.array([0.0, 0.0, self.tip_dz[side]])

    def wrist_cam(self, side, q, waist=0.0, tau=None):
        return self.link(side, q, waist, tau) @ self.X[side]

    def head_cam(self, pitch, yaw, waist=0.0, eye="left"):
        T = self.M.waist(waist * self.kw) @ self.M.head(pitch, yaw * self.ky, self.dp, 0.0) @ self.X_head
        return T @ self.E if eye == "right" else T

    @staticmethod
    def to_manip(p, height):
        """P -> manip (base_link with both lift stages at 0.20): x + 0.0592, z + 0.56 - ... see kin.Model.pelvis_in_base."""
        p = np.asarray(p, float).copy()
        p[..., 0] += 0.0592
        p[..., 2] += 0.16 + 0.40          # pelvis is 0.16 above base_link at lift 0; manip has each stage at 0.20
        return p

    def board(self, session=None):
        tb = self.j["T_P_board"]
        return np.array(tb[session or self.j["session"]] if isinstance(tb, dict) else tb, float)
