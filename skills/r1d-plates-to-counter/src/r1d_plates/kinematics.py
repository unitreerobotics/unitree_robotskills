"""kinematics - FK model + natural-posture IK for the R1 A7D arms (manip frame, TCP = Dex1 pad centre).

Was task/nik.py, which imported the FK model from the Isaac-Sim project (hexashell ``isaac.r1_grasp`` /
``isaac.r1_check``). Only the pieces nik used are copied here, unchanged, so there is no Isaac dependency:
``UrdfFK`` (numpy URDF chain FK incl. the conservative wrist-pitch clamp), ``rpy_to_R``, ``axis_angle``, ``ARM``,
``LIFT = 0.20``, ``PAD_X = 0.140`` and ``arm_pose``. They are reachable as ``G.<name>`` exactly as before
(guard.py uses ``kinematics.G``).

Model file: $R1D_URDF (set by the NX env.sh, as before) or the packaged official r1d.urdf (models/r1d.urdf,
sha256 39ad1a20...809c, unitree_ros commit 31d9427f).

IK: minimises   w_p*|p_tcp - p|  +  w_r*orientation error  +  lam * W*(q - q_nice)
with joint bounds (URDF -0.05, wrist pitch +-WP_LIM) via scipy least_squares, from several seeds, and searches the free
part of the grasp orientation (approach tilt 0..40 deg forward, jaw yaw +-90 / 0 / 180) for the most natural posture.
q_nice = a relaxed human-like arm: shoulder forward, elbow bent ~80 deg, elbow slightly out, wrist straight.
Left targets that mirror a right target use the mirrored right solution (exactly symmetric posture).
"""
import math
import types
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares

from . import paths

# ------------------------------------------------------------------ FK model (from hexashell isaac/r1_check.py, r1_grasp.py)
URDF = paths.urdf_path()
ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
WRIST_PITCH_CONSERVATIVE = 0.5236   # rad; FK-model joint limit (nik's bounds() overrides it with WP_LIM)
LIFT = 0.20                         # lift stage value the manip frame is defined at (r1_grasp.LIFT)
PAD_X = 0.140                       # TCP = Dex1 base frame + PAD_X along its x (fingertip pad centre; r1_grasp.PAD_X)


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(ax, th):
    ax = np.asarray(ax, float) / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


class UrdfFK:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.joints = {}
        self.child_of = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz") or "0 0 0").split()] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()] if o is not None else [0, 0, 0]
            a = j.find("axis")
            ax = [float(v) for v in a.get("xyz").split()] if a is not None else [1, 0, 0]
            lim = j.find("limit")
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = rpy_to_R(*rpy), xyz
            self.joints[j.get("name")] = {"type": j.get("type"), "parent": j.find("parent").get("link"),
                                          "child": j.find("child").get("link"), "T": T, "axis": ax,
                                          "lower": float(lim.get("lower")) if lim is not None and lim.get("lower") else None,
                                          "upper": float(lim.get("upper")) if lim is not None and lim.get("upper") else None}
            self.child_of[j.find("child").get("link")] = j.get("name")
        self.links = [l.get("name") for l in root.findall("link")]  # noqa: E741
        # CONSERVATIVE WRIST PITCH (real survey delta 2026-11-10): plan and IK with +-0.5236 rad, never +-1.6144
        # (r1_a7 is a different wrist). The official r1d.urdf right joint says +0.5326 (0.009 rad typo); both sides
        # are clamped to the stricter, symmetric value.
        for _sd in ("left", "right"):
            _j = self.joints.get(f"{_sd}_wrist_pitch_joint")
            if _j is not None:
                _j["lower"], _j["upper"] = -WRIST_PITCH_CONSERVATIVE, WRIST_PITCH_CONSERVATIVE
                _j["limit_source"] = "CONSERVATIVE (survey delta 2026-11-10); real limits PENDING_AUTHORIZATION"

    def link_pose(self, link, q):
        """World pose of `link` with the base fixed at identity; q: joint name -> value."""
        chain = []
        while link in self.child_of:
            jn = self.child_of[link]
            chain.append(jn)
            link = self.joints[jn]["parent"]
        T = np.eye(4)
        for jn in reversed(chain):
            j = self.joints[jn]
            M = j["T"].copy()
            v = q.get(jn, 0.0)
            if j["type"] in ("revolute", "continuous"):
                R = np.eye(4)
                R[:3, :3] = axis_angle(j["axis"], v)
                M = M @ R
            elif j["type"] == "prismatic":
                P = np.eye(4)
                P[:3, 3] = np.asarray(j["axis"], float) * v
                M = M @ P
            T = T @ M
        return T


fk = UrdfFK(URDF)


def arm_pose(side, q, lift=LIFT):
    qq = {f"{side}_{a}_joint": v for a, v in zip(ARM, q)}
    qq["lift_stage1_joint"] = lift
    qq["lift_stage2_joint"] = lift
    return fk.link_pose(f"{side}_dex1_base_link", qq)


# the same names the code used as `nik.G.<name>` (G was the hexashell module isaac.r1_grasp)
G = types.SimpleNamespace(fk=fk, ARM=ARM, LIFT=LIFT, PAD_X=PAD_X, arm_pose=arm_pose, URDF=URDF)

# ------------------------------------------------------------------ IK (task/nik.py, unchanged)
MIRROR = np.array([1, -1, -1, 1, -1, 1, -1], float)
NICE = {"right": np.array([-1.10, -0.25, 0.10, 1.40, 0.0, 0.0, 0.0])}
NICE["left"] = NICE["right"] * MIRROR
W_NICE = np.array([0.6, 1.0, 1.0, 0.5, 1.2, 0.8, 1.0])      # how much each joint should stay near "nice"
WP_LIM = float(paths.ROBOT["wrist_pitch_limit"])  # 0.72 MEASURED on the robot of the 2026-11-14 run 2026-11-11: mechanical ~+-0.79 both wrists


def bounds(side):
    lo = np.array([G.fk.joints[f"{side}_{a}_joint"]["lower"] for a in G.ARM]) + 0.05
    hi = np.array([G.fk.joints[f"{side}_{a}_joint"]["upper"] for a in G.ARM]) - 0.05
    lo[5], hi[5] = -WP_LIM, WP_LIM          # measured range overrides the r1d URDF (+-0.52)
    return lo, hi


def tcp(side, q):
    T = G.arm_pose(side, q, lift=G.LIFT)
    return T[:3, 3] + G.PAD_X * T[:3, 0], T[:3, :3]


def grasp_R(jaw_yaw, tilt_deg):
    """approach = down, tilted forward by tilt about the jaw axis; jaw closing axis at jaw_yaw in the xy plane."""
    x = np.array([0.0, 0.0, -1.0])
    y = np.array([math.cos(jaw_yaw), math.sin(jaw_yaw), 0.0])
    R = np.stack([x, y, np.cross(x, y)], 1)
    a = math.radians(tilt_deg)
    ax = y
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    Rt = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
    R2 = Rt @ R
    if R2[0, 0] < 0 and tilt_deg:          # make the tilt lean the approach FORWARD (+x), whichever way the axis points
        Rt = np.eye(3) - math.sin(a) * K + (1 - math.cos(a)) * K @ K
        R2 = Rt @ R
    return R2


def rot_err(Ra, Rb):
    Re = Ra @ Rb.T
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Re) - 1) / 2))))


def solve(side, p, R, seeds=(), lam=0.04):
    lo, hi = bounds(side)
    nice = NICE[side]

    def res(q):
        P, Rq = tcp(side, q)
        return np.r_[(P - p) * 10.0, (Rq - R).ravel() * 0.8, lam * W_NICE * (q - nice)]
    best = None
    for s in [nice] + [np.asarray(x, float) for x in seeds]:
        r = least_squares(res, np.clip(s, lo + 1e-6, hi - 1e-6), bounds=(lo, hi), xtol=1e-8, ftol=1e-10, max_nfev=400)
        q = r.x
        P, Rq = tcp(side, q)
        pe, ae = float(np.linalg.norm(P - p)), rot_err(R, Rq)
        ugly = float(np.sum((W_NICE * (q - nice)) ** 2))
        key = (pe > 0.004 or ae > 2.0, ugly)
        if best is None or key < best[0]:
            best = (key, q, pe, ae, ugly)
    _, q, pe, ae, ugly = best
    return {"q": q, "pos_err": pe, "rot_err": ae, "ugliness": ugly, "ok": pe <= 0.004 and ae <= 2.0}


def grasp(side, p, jaw_yaws=(math.pi / 2, -math.pi / 2), tilts=(0, 10, 20, 30, 40), seeds=()):
    """Most natural reachable grasp at p with a free jaw-direction sign and forward tilt."""
    cands = []
    for jy in jaw_yaws:
        for t in tilts:
            r = solve(side, np.asarray(p, float), grasp_R(jy, t), seeds)
            r.update(jaw_yaw=jy, tilt=t)
            cands.append(r)
    ok = [c for c in cands if c["ok"]]
    return min(ok, key=lambda c: c["ugliness"] + 0.002 * c["tilt"]) if ok else min(cands, key=lambda c: c["pos_err"])


def mirror(q):
    return np.asarray(q, float) * MIRROR


if __name__ == "__main__":
    for x in (0.45, 0.50):
        r = grasp("right", [x, -0.12, 0.55])
        print(f"x {x}: ok {r['ok']} pos {r['pos_err']*1000:.1f} mm rot {r['rot_err']:.1f} tilt {r['tilt']} jaw {math.degrees(r['jaw_yaw']):+.0f} ugly {r['ugliness']:.2f} q {np.round(r['q'], 2).tolist()}")
        print("   mirror-left tcp", np.round(tcp("left", mirror(r["q"]))[0], 4).tolist())
