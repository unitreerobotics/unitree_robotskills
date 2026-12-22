"""Offline two-arm plate pick / carry / place planner for the real Unitree R1 A7D (no robot connection).

Produces joint-space waypoints for the r1ctl daemon ({"cmd":"move","targets":{"left":[7],"right":[7],"grip_left":q,
"grip_right":q},"T":s}): r1ctl moves every waypoint as ONE synchronized joint-space min-jerk segment, so the geometric
path between two waypoints is the straight joint-space line; every such line is sampled and checked here.

Reuses the deployment package unchanged (hexashell/isaac: tc_plate_skill.plan_lip_pinch / PlateModel / lip_deeper,
r1_grasp IK + FK, tc_handgeo finger meshes, tc_home cuRobo spheres, tc_motion continuation IK + rigid two-arm paths).
The only runtime change is a TIGHTER joint box for the package IK (set once at import, nothing on disk is modified):
every arm joint [lo + 0.03, hi - 0.03] and wrist pitch +-0.49, so with the package's own 0.02 rad IK margin every
solution lands inside URDF limits - 0.05 and wrist pitch +-0.47 (the backend margin measured 11-11).

Frames: the package's manip frame = base_link shifted down by 2 * (lift - 0.20) (lift per stage, m). x ahead, y left,
z up. A point fixed in the room keeps x, y and moves DOWN in the manip frame when the lift goes UP.
Lift units: rt/height_state ~ mm of total lift; per-stage lift (m) = height / 2000.

Environment: R1D_HEX_TREE (hexashell), R1D_URDF (r1d.urdf with assets/meshes next to it). See README.md.
"""
from __future__ import annotations

import math
import os
import sys
from functools import lru_cache

import numpy as np

_HEX = os.environ.get("R1D_HEX_TREE") or os.path.expanduser("~/r1d_plan/hexashell")
if _HEX not in sys.path:
    sys.path.insert(0, _HEX)

from isaac import r1_grasp as G            # noqa: E402
from isaac import tc_plate_skill as K      # noqa: E402
from isaac import tc_handgeo as HG         # noqa: E402
from isaac import tc_home as THOME         # noqa: E402
from isaac import tc_motion as TM          # noqa: E402
from isaac.r1_check import ARM             # noqa: E402

SIDES = ("left", "right")

# ------------------------------------------------------------------------------------------------ robot / site constants
TABLE_Z = G.TABLE_Z            # 0.42: manip z of the worktop the package planners are tuned for (sweet spot)
LIFT0 = 0.20                   # m per stage: manip frame reference
PINCH_X = 0.395                # package r1_table_clearing.PINCH_X: manip x of the plate centre at the pinch
CARRY_DZ = 0.06                # package: carrying, approach the place surface with its top this much lower (lift +3 cm)
EDGE_MIN = 0.255               # package tc_nav.EDGE_MIN: closest desk edge (manip x) the base may be driven to
BASE_FRONT_X = 0.227           # base_link front (URDF mesh)
BASE_HALF_W = 0.285            # base_link half width (cuRobo spheres)
BASE_H = 0.155                 # base_link above the floor (package tc_nav.BASE_H)
TURN_CENTRE = np.array([-0.0373, 0.0])   # mid point of the two drive wheels (r1d.urdf Left/Right_Wheel_joint)
UNITS_PER_M = 2000.0           # height_state units per metre of per-stage lift
LIFT_UNITS_MIN = float(os.environ.get("R1D_PLAN_LIFT_MIN", 0.0))
LIFT_UNITS_MAX = float(os.environ.get("R1D_PLAN_LIFT_MAX", 600.0))   # measured range "0..600+": 600 is known-good
STAY_TOL_M = 0.010             # desk within +-1 cm of the target manip z -> "stay"

JOINT_MARGIN = 0.05            # validation: inside URDF limits by this much
WRIST_PITCH_MAX = 0.47         # validation: |wrist pitch| (backend margin)
IK_MARGIN = 0.02               # package IK / tc_motion hard margin (kept)
SELF_CLEAR = 0.010             # m sphere-surface clearance arm-body / arm-arm
PLATE_BODY_CLEAR = 0.025       # m held plate (points) to body spheres
DESK_HAND_CLEAR_FREE = 0.020   # m hand over the desk above its top (free / held motions)
DESK_HAND_CLEAR_NEAR = 0.002   # m same while reaching the lip (the lower fingertip passes 2-3 mm under the lip)
DESK_LINK_CLEAR = 0.030        # m arm links over the desk (package arm_clear)
RIGID_TOL_M, RIGID_TOL_DEG = 0.003, 2.0   # held segments: change of the left-right tool relative pose
LIFT_M = 0.09                  # package lift height of the pinch (lift 100 %)
LIFT_FRACS = (0.3, 1.0)        # real_stages.grasp_and_lift: 30 % then 100 %
PLACE_RELEASE_DZ = 0.004       # package plan_place: release with the pads 4 mm above the pick height
FQ_HELD = (K.THICK + 0.002) / 2  # finger q when the jaws have closed on the lip (generic lip thickness, package THICK)

# grippers: package finger q (per finger, 0 closed .. 0.041 open, metres) -> robot motor units (0.50 closed .. 5.0 open)
GRIP_ROBOT_CLOSED = 0.50
GRIP_ROBOT_OPEN = 5.0


def grip_robot(finger_q):
    """Package finger value (m per finger, 0..0.041) -> robot gripper command (0.50 closed .. 5.0 open)."""
    q_pkg = float(finger_q) / 0.041 * 5.4
    return round(GRIP_ROBOT_CLOSED + q_pkg * (4.5 / 5.4), 3)


def lift_units_to_m(h):
    return float(h) / UNITS_PER_M


def lift_m_to_units(L):
    return float(L) * UNITS_PER_M


def desk_manip_z(h_floor, lift_units):
    """Manip-frame z of a surface h_floor m above the floor at the given lift (height_state units)."""
    return float(h_floor) - BASE_H - 2.0 * (lift_units_to_m(lift_units) - LIFT0)


# ------------------------------------------------------------------------------------------------ joint box (runtime)
_URDF_LIM = {}
_ORIG_BOX = {}


def _load_urdf_limits():
    if _URDF_LIM:
        return
    import xml.etree.ElementTree as ET
    from isaac.r1_check import URDF
    root = ET.parse(URDF).getroot()
    for j in root.findall("joint"):
        lim = j.find("limit")
        if lim is not None and lim.get("lower") is not None:
            _URDF_LIM[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))


_load_urdf_limits()


class ik_box:
    """Context: the package IK / tc_motion solve inside fk.joints limits minus 0.02; shrink that box so their
    solutions satisfy the validation limits (URDF - 0.05, wrist pitch +-0.47). Restored on exit (other planners in
    the same process, e.g. tools/r1ctl/nik.py, read the same fk.joints). Re-entrant."""
    depth = 0

    def __enter__(self):
        if ik_box.depth == 0:
            for sd in SIDES:
                for a in ARM:
                    jn = f"{sd}_{a}_joint"
                    J = G.fk.joints[jn]
                    _ORIG_BOX[jn] = (J["lower"], J["upper"])
                    lo, hi = _URDF_LIM[jn]
                    if a == "wrist_pitch":
                        lo, hi = -(WRIST_PITCH_MAX + IK_MARGIN), WRIST_PITCH_MAX + IK_MARGIN
                    else:
                        lo, hi = lo + (JOINT_MARGIN - IK_MARGIN), hi - (JOINT_MARGIN - IK_MARGIN)
                    J["lower"], J["upper"] = lo, hi
            TM._CH.clear()               # tc_motion caches the joint box per arm
        ik_box.depth += 1
        return self

    def __exit__(self, *exc):
        ik_box.depth -= 1
        if ik_box.depth == 0:
            for jn, (lo, hi) in _ORIG_BOX.items():
                G.fk.joints[jn]["lower"], G.fk.joints[jn]["upper"] = lo, hi
            TM._CH.clear()
        return False


def valid_box(side):
    lo, hi = [], []
    for a in ARM:
        l, h = _URDF_LIM[f"{side}_{a}_joint"]
        if a == "wrist_pitch":          # the wrist pitch box is set by WRIST_PITCH_MAX (measured), not by the URDF
            l, h = -WRIST_PITCH_MAX, WRIST_PITCH_MAX
        else:
            l, h = l + JOINT_MARGIN, h - JOINT_MARGIN
        lo.append(l)
        hi.append(h)
    return np.array(lo), np.array(hi)


def mirror(q_left):
    """Right-arm mirror of a left-arm configuration (sign pattern of the package's PARK / HOME)."""
    q = np.asarray(q_left, float)
    return q * np.array([1, -1, -1, 1, -1, 1, -1])


# ------------------------------------------------------------------------------------------------ REST posture
# Natural rest between tasks: arms hanging relaxed beside / slightly in front of the torso, elbows a little bent
# (forearm ~70 deg below horizontal, heading straight ahead), wrists neutral; every hand point behind manip x = 0.215
# (4 cm behind EDGE_MIN: a docked desk never reaches it) and inside the base width (|y| <= 0.23), sphere clearance
# >= 0.05 m. Chosen from design_rest() candidates + hand-tuned (README). The hands hang ~8 cm above the base_link top
# at lift 0.20 m/stage, so REST needs a lift >= REST_MIN_LIFT_UNITS (the base comes up in the manip frame when the
# lift goes down).
REST_LEFT = None                # filled below (design_rest result)
REST = None


def _set_rest(q_left):
    global REST_LEFT, REST
    REST_LEFT = np.round(np.asarray(q_left, float), 3)
    REST = {"left": REST_LEFT.copy(), "right": mirror(REST_LEFT)}


# ------------------------------------------------------------------------------------------------ geometry helpers
class Desk:
    """Worktop as a half-plane n . (x, y) >= d (manip frame of the CURRENT base pose) with its top at z."""

    def __init__(self, z, edge_x=None, n=(1.0, 0.0), d=None):
        self.z = float(z)
        self.n = np.asarray(n, float) / np.linalg.norm(n)
        self.d = float(edge_x if d is None else d)

    def over(self, P):
        P = np.atleast_2d(P)
        return P[:, :2] @ self.n >= self.d

    def moved(self, yaw, drive):
        """The same desk seen from the base after turning `yaw` (CCW +) about TURN_CENTRE, then driving `drive` ahead."""
        Rz = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        o = TURN_CENTRE - Rz @ TURN_CENTRE + Rz @ np.array([drive, 0.0])
        return Desk(self.z, n=Rz.T @ self.n, d=self.d - self.n @ o)

    def base_gap(self):
        """Smallest distance from the base front (x = BASE_FRONT_X, |y| <= BASE_HALF_W) to the desk boundary along
        the boundary normal (> 0: the base is outside the desk)."""
        pts = np.array([[BASE_FRONT_X, -BASE_HALF_W], [BASE_FRONT_X, 0.0], [BASE_FRONT_X, BASE_HALF_W]])
        return float(np.min(self.d - pts @ self.n))

    def as_dict(self):
        return {"z": round(self.z, 4), "n": np.round(self.n, 4).tolist(), "d": round(self.d, 4)}


def move_point(p_xy, yaw, drive):
    """Room-fixed point seen from the base after the turn + drive."""
    Rz = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    o = TURN_CENTRE - Rz @ TURN_CENTRE + Rz @ np.array([drive, 0.0])
    return Rz.T @ (np.asarray(p_xy, float)[:2] - o)


def tool_T(side, q):
    return TM.tool_pose(side, np.asarray(q, float))


def _rot_angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


def rot_about(axis, ang, point):
    T = np.eye(4)
    R = TM.rot_about(axis, ang)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(point, float) - R @ np.asarray(point, float)
    return T


@lru_cache(None)
def plate_points_local(R, rim, well):
    """Sample points of the generic plate model (PlateModel) in the plate frame (origin: centre on the desk top)."""
    pm = K.PlateModel(R, rim, well)
    pts = []
    for r in np.linspace(0.0, R, 9):
        n = max(1, int(round(2 * math.pi * r / 0.012)))
        th = np.linspace(0, 2 * math.pi, n, endpoint=False)
        for z in (float(pm.z_lo(r)), float(pm.z_hi(r))):
            pts.append(np.c_[r * np.cos(th), r * np.sin(th), np.full(n, z)])
    pts.append(np.c_[np.zeros(1), np.zeros(1), np.zeros(1)])
    return np.vstack(pts)


def plate_world(pm, T_plate):
    L = plate_points_local(round(pm.R, 5), round(pm.rim, 5), round(pm.well, 5))
    return L @ T_plate[:3, :3].T + T_plate[:3, 3]


# ------------------------------------------------------------------------------------------------ checks
_ARM_SPH = ["elbow_link", "wrist_roll_link", "wrist_pitch_link", "wrist_yaw_link", "dex1_base_link",
            "dex1_finger_link_1", "dex1_finger_link_2", "dex1_camera_link"]


def _qmap(qL, qR, fq=0.02):
    q = THOME.qmap(qL, qR)
    for s, f in (("left", fq), ("right", fq)):
        q[f"{s}_dex1_finger_joint_1"] = q[f"{s}_dex1_finger_joint_2"] = f
    return q


@lru_cache(None)
def _fk_order():
    """Joints in parent-before-child order from base_link (one FK pass computes every link)."""
    J = G.fk.joints
    known, order, pending = {"base_link"}, [], list(J)
    while pending:
        rest = []
        for jn in pending:
            if J[jn]["parent"] in known:
                order.append(jn)
                known.add(J[jn]["child"])
            else:
                rest.append(jn)
        if len(rest) == len(pending):
            break
        pending = rest
    return tuple(order)


def all_poses(q):
    """Every link pose (manip frame at LIFT0, same math as r1_check.UrdfFK.link_pose) in one pass."""
    from isaac.r1_check import axis_angle
    J = G.fk.joints
    T = {"base_link": np.eye(4)}
    for jn in _fk_order():
        j = J[jn]
        M = T[j["parent"]] @ j["T"]
        v = q.get(jn, 0.0)
        if v:
            if j["type"] in ("revolute", "continuous"):
                R = np.eye(4)
                R[:3, :3] = axis_angle(j["axis"], v)
                M = M @ R
            elif j["type"] == "prismatic":
                P = np.eye(4)
                P[:3, 3] = np.asarray(j["axis"], float) * v
                M = M @ P
        T[j["child"]] = M
    return T


_HAND_MESH = (("dex1_finger_link_1", "Dex1_finger_link_1.STL"), ("dex1_finger_link_2", "Dex1_finger_link_2.STL"),
              ("dex1_base_link", "Dex1_base_link.STL"))
_LINK_ORIG = ("elbow_link", "wrist_roll_link", "wrist_pitch_link", "wrist_yaw_link")
_WRIST_SPH = ("elbow_link", "wrist_roll_link", "wrist_pitch_link", "wrist_yaw_link")
HAND_HAND_CLEAR = 0.015        # m between the two hands' finger / Dex1-base MESH samples (spheres are ~5 cm inflated there)


@lru_cache(None)
def _hand_geo(mesh):
    return HG.finger_samples(mesh) if "finger" in mesh else HG._stl(mesh)


class Pose:
    """One two-arm configuration: link poses, hand sample points, arm spheres (computed once, used by every check)."""

    def __init__(self, qL, qR, fq):
        self.q = _qmap(qL, qR, fq)
        self.T = all_poses(self.q)
        S = THOME._spheres()
        self.hand, self.links, self.arm_sph, self.upper_sph, self.wrist_sph, self.hand_sparse = {}, {}, {}, {}, {}, {}
        for sd in SIDES:
            pts = []
            for ln, mesh in _HAND_MESH:
                Tl = self.T[f"{sd}_{ln}"]
                pts.append(_hand_geo(mesh) @ Tl[:3, :3].T + Tl[:3, 3])
            self.hand[sd] = np.vstack(pts)
            self.links[sd] = np.array([self.T[f"{sd}_{l}"][:3, 3] for l in _LINK_ORIG])
            sph = []
            for l in _ARM_SPH:
                ln = f"{sd}_{l}"
                if ln in S:
                    Tl = self.T[ln]
                    sph.append(np.c_[S[ln][:, :3] @ Tl[:3, :3].T + Tl[:3, 3], S[ln][:, 3]])
            self.arm_sph[sd] = np.vstack(sph)
            ln = f"{sd}_shoulder_yaw_link"
            Tl = self.T[ln]
            self.upper_sph[sd] = np.c_[S[ln][:, :3] @ Tl[:3, :3].T + Tl[:3, 3], S[ln][:, 3]]
            wr = []
            for l in _WRIST_SPH:
                ln = f"{sd}_{l}"
                if ln in S:
                    Tl = self.T[ln]
                    wr.append(np.c_[S[ln][:, :3] @ Tl[:3, :3].T + Tl[:3, 3], S[ln][:, 3]])
            self.wrist_sph[sd] = np.vstack(wr)
            self.hand_sparse[sd] = self.hand[sd][::4]


@lru_cache(None)
def body_spheres():
    q = THOME.qmap(np.zeros(7), np.zeros(7))
    T = all_poses(q)
    S = THOME._spheres()
    return np.vstack([np.c_[S[ln][:, :3] @ T[ln][:3, :3].T + T[ln][:3, 3], S[ln][:, 3]] for ln in THOME.BODY_LINKS if ln in S])


def _sd(A, B):
    return float((np.linalg.norm(A[:, None, :3] - B[None, :, :3], axis=2) - A[:, None, 3] - B[None, :, 3]).min())


def _pt_sph(P, S):
    return float((np.linalg.norm(P[:, None, :] - S[None, :, :3], axis=2) - S[None, :, 3]).min())


def self_clearance(qL, qR, fq=0.02, pose=None):
    """Self-collision margins (m), package cuRobo spheres (tc_home / curobo_r1) + the official hand meshes:
      left_body / right_body: each arm's spheres (elbow onward incl. the gripper) to the body spheres (lift 0.20 m per
        stage; a higher lift puts the base lower, so this is conservative);
      arm_arm: forearm / wrist spheres of one arm to the other's upper arm + forearm / wrist spheres;
      hand_arm: one hand's mesh samples to the other's upper arm + forearm / wrist spheres;
      hand_hand: mesh-to-mesh distance of the two hands (fingers + Dex1 base). The hand spheres are not used between
        the arms: they overestimate the Dex1 base by ~5 cm, which rejects every two-hand pinch of a 20 cm plate.
    "min" folds hand_hand in against HAND_HAND_CLEAR (min < SELF_CLEAR <=> some margin violated)."""
    from scipy.spatial import cKDTree
    p = pose or Pose(qL, qR, fq)
    body = body_spheres()
    oth = {sd: np.vstack([p.wrist_sph[sd], p.upper_sph[sd]]) for sd in SIDES}
    hh = float(cKDTree(p.hand_sparse["right"]).query(p.hand_sparse["left"])[0].min())
    out = {"left_body": _sd(p.arm_sph["left"], body), "right_body": _sd(p.arm_sph["right"], body),
           "arm_arm": min(_sd(p.wrist_sph["left"], oth["right"]), _sd(p.wrist_sph["right"], p.upper_sph["left"])),
           "hand_arm": min(_pt_sph(p.hand_sparse["left"], oth["right"]), _pt_sph(p.hand_sparse["right"], oth["left"])),
           "hand_hand": hh}
    out["min"] = min(out["left_body"], out["right_body"], out["arm_arm"], out["hand_arm"], hh - (HAND_HAND_CLEAR - SELF_CLEAR))
    return out


def plate_body_clearance(P):
    body = body_spheres()
    return float((np.linalg.norm(P[:, None, :] - body[None, :, :3], axis=2) - body[None, :, 3]).min())


def hand_desk(side, q, fq, desk, pose=None):
    """(min height of hand points over the desk above its top, same for the arm link origins); +inf if none over it."""
    if pose is None:
        qs = {side: q, ("right" if side == "left" else "left"): np.zeros(7)}
        pose = Pose(qs["left"], qs["right"], fq)
    P, L = pose.hand[side], pose.links[side]
    hp = P[desk.over(P)]
    lp = L[desk.over(L)]
    return (float(hp[:, 2].min() - desk.z) if len(hp) else math.inf, float(lp[:, 2].min() - desk.z) if len(lp) else math.inf)


def hand_plate(side, q, fq, pm, c_xy, z_top, pose=None):
    """Hand / finger samples inside the plate body (package _hand_vs_plate geometry, plate on its desk)."""
    if pose is None:
        qs = {side: q, ("right" if side == "left" else "left"): np.zeros(7)}
        pose = Pose(qs["left"], qs["right"], fq)
    P = pose.hand[side]
    r = np.linalg.norm(P[:, :2] - np.asarray(c_xy[:2]), axis=1)
    z = P[:, 2] - z_top
    return int(((r < pm.R) & (z > pm.z_lo(r) + 0.0005) & (z < pm.z_hi(r) - 0.0005)).sum())


def rel_pose(qL, qR):
    return np.linalg.inv(tool_T("left", qL)) @ tool_T("right", qR)


def rigid_dev(qL, qR, rel0):
    Tr = rel_pose(qL, qR)
    return float(np.linalg.norm(Tr[:3, 3] - rel0[:3, 3])), _rot_angle_deg(rel0[:3, :3].T @ Tr[:3, :3])


# ------------------------------------------------------------------------------------------------ waypoints
def _wp(name, qs, grip, kind, T=None, settle=0.0, note=""):
    return {"name": name, "left": np.asarray(qs["left"], float), "right": np.asarray(qs["right"], float),
            "grip_left": grip if not isinstance(grip, dict) else grip["left"],
            "grip_right": grip if not isinstance(grip, dict) else grip["right"],
            "kind": kind, "T": T, "settle": settle, "note": note}


def suggest_T(a, b, v_joint, v_tool=None, T_min=1.0):
    """min-jerk duration: peak joint speed 1.875 dq / T <= v_joint, peak tool speed 1.875 dp / T <= v_tool, and r1ctl's
    own VMAX 0.8 rad/s."""
    dq = max(float(np.abs(a[s] - b[s]).max()) for s in SIDES)
    T = 1.875 * dq / min(v_joint, 0.8)
    if v_tool:
        dp = max(float(np.linalg.norm(tool_T(s, a[s])[:3, 3] - tool_T(s, b[s])[:3, 3])) for s in SIDES)
        T = max(T, 1.875 * dp / v_tool)
    return round(max(T, T_min) + 0.05, 1)


SPEEDS = {   # kind of the TARGET waypoint -> (peak joint rad/s, peak tool m/s, min T)
    "rest": (0.35, None, 2.0), "pre": (0.35, None, 2.0), "above": (0.3, 0.08, 1.5), "out": (0.2, 0.03, 1.5),
    "in": (0.1, 0.012, 2.0), "close": (0.1, None, 1.5), "lift": (0.15, 0.02, 1.5), "level": (0.12, 0.03, 1.5),
    "carry": (0.2, 0.04, 1.5), "touch": (0.1, 0.01, 2.0), "open": (0.1, None, 1.0), "back": (0.15, 0.02, 1.5),
}


def finalize(wps):
    """Fill T for each waypoint (time to reach it from the previous one) and make the output JSON-able."""
    out = []
    for i, w in enumerate(wps):
        if w["T"] is None:
            if i == 0:
                T = None
            else:
                vj, vt, tmin = SPEEDS.get(w.get("speed", w["kind"]), (0.2, 0.03, 1.5))
                T = suggest_T({s: wps[i - 1][s] for s in SIDES}, {s: w[s] for s in SIDES}, vj, vt, tmin)
                if w["grip_left"] != wps[i - 1]["grip_left"] or w["grip_right"] != wps[i - 1]["grip_right"]:
                    T = max(T, 1.0)
            w["T"] = T
        out.append(w)
    return out


def to_json(wps):
    out = []
    for w in wps:
        d = {"name": w["name"], "left": np.round(w["left"], 4).tolist(), "right": np.round(w["right"], 4).tolist(),
             "grip_left": w["grip_left"], "grip_right": w["grip_right"], "T": w["T"], "settle": w["settle"],
             "kind": w["kind"], "held": bool(w.get("held", False)), "note": w["note"]}
        if w.get("drive_before_m"):
            d["drive_before_m"] = w["drive_before_m"]
        out.append(d)
    return out


# ------------------------------------------------------------------------------------------------ validation
def validate(wps, ctx, step=0.025):
    """Every waypoint and the joint-space line to the next one (sampled <= `step` rad):
      limits (URDF - 0.05, |wrist pitch| <= 0.47), self-collision (spheres >= SELF_CLEAR), desk clearance of hands and
      links (each desk in ctx["desks"] that is present in that phase), open hand vs the plate on the desk (package
      model; "near" phases: <= 2 samples like plan_lip_pinch, else 0), held plate: rigid left-right tool pose, plate vs
      desk and body. Returns {"ok", "errors": [...], "min": {...}}."""
    errs, mins = [], {"limit_margin": math.inf, "self": math.inf, "desk_hand": math.inf, "desk_link": math.inf,
                      "rigid_mm": 0.0, "rigid_deg": 0.0, "plate_desk": math.inf, "plate_body": math.inf}
    box = {s: valid_box(s) for s in SIDES}
    fq_open = ctx["fq"]

    def check(qs, kind, held, tag, desks, plate_on=None, att_sel=None):
        for s in SIDES:
            lo, hi = box[s]
            m = float(np.min(np.minimum(qs[s] - lo, hi - qs[s])))
            mins["limit_margin"] = min(mins["limit_margin"], m)
            if m < -1e-6:
                errs.append(f"{tag}: {s} joint limit (margin {m:+.3f})")
        fq = FQ_HELD if held else (0.0 if kind == "rest" else fq_open)
        pose = Pose(qs["left"], qs["right"], fq)
        sc = self_clearance(None, None, pose=pose)
        mins["self"] = min(mins["self"], sc["min"])
        if sc["min"] < SELF_CLEAR:
            which = min((k for k in sc if k != "min"), key=lambda k: sc[k])
            errs.append(f"{tag}: self clearance {sc['min']:.3f} m ({which})")
        near = kind in ("near", "contact", "lift_low", "touch")
        for desk in desks:
            hc = DESK_HAND_CLEAR_NEAR if near else DESK_HAND_CLEAR_FREE
            for s in SIDES:
                h, l = hand_desk(s, qs[s], fq, desk, pose=pose)
                mins["desk_hand"] = min(mins["desk_hand"], h)
                mins["desk_link"] = min(mins["desk_link"], l)
                if h < hc:
                    errs.append(f"{tag}: {s} hand {h * 1000:.0f} mm over the desk (< {hc * 1000:.0f})")
                if l < DESK_LINK_CLEAR:
                    errs.append(f"{tag}: {s} arm link {l * 1000:.0f} mm over the desk")
        if plate_on is not None and not held:
            pm, c_xy, z_top = plate_on
            tol = 2 if kind in ("near", "contact") else 0
            for s in SIDES:
                n = hand_plate(s, qs[s], fq, pm, c_xy, z_top, pose=pose)
                if n > tol:
                    errs.append(f"{tag}: {s} hand inside the plate ({n} samples)")
        if held:
            d_m, d_deg = rigid_dev(qs["left"], qs["right"], ctx["rel0"])
            mins["rigid_mm"] = max(mins["rigid_mm"], 1000 * d_m)
            mins["rigid_deg"] = max(mins["rigid_deg"], d_deg)
            if d_m > RIGID_TOL_M or d_deg > RIGID_TOL_DEG:
                errs.append(f"{tag}: held tools moved relative to each other ({1000 * d_m:.1f} mm, {d_deg:.1f} deg)")
            Tl = tool_T("left", qs["left"]) @ ctx["G_left"]
            for att, Tp in (("rigid", Tl @ ctx["T_plate_rigid"]), ("settled", Tl @ ctx["T_plate_pred"])):
                P = plate_world(ctx["pm"], Tp)
                pb = plate_body_clearance(P)
                mins["plate_body"] = min(mins["plate_body"], pb)
                if pb < PLATE_BODY_CLEAR:
                    errs.append(f"{tag}: held plate ({att}) {pb * 1000:.0f} mm from the body")
                for desk in desks:
                    if kind == "contact":
                        continue          # pinched / released on the top: the plate rests on it
                    if att_sel is not None and att != att_sel:
                        continue          # this phase states which attitude the plate has (levelled place: settled)
                    if att_sel is None and att != "rigid" and kind in ("lift_low", "touch"):
                        continue          # the settled (pitched) attitude needs the plate clear of the top first
                    over = desk.over(P)
                    if over.any():
                        dz = float(P[over, 2].min() - desk.z)
                        mins["plate_desk"] = min(mins["plate_desk"], dz)
                        lim = -0.0005 if kind in ("lift_low", "touch") else 0.005
                        if dz < lim:
                            errs.append(f"{tag}: held plate ({att}) {dz * 1000:.0f} mm over the desk")

    dflt = [ctx["desk"]] if ctx.get("desk") is not None else []
    for i, w in enumerate(wps):
        desks = w.get("desks", dflt)
        plate_on = w.get("plate_on")
        qs = {s: w[s] for s in SIDES}
        check(qs, w["kind"], w.get("held", False), w["name"], desks, plate_on, w.get("att"))
        if i + 1 < len(wps):
            n = wps[i + 1]
            q0, q1 = qs, {s: n[s] for s in SIDES}
            dq = max(float(np.abs(q1[s] - q0[s]).max()) for s in SIDES)
            k = max(1, int(math.ceil(dq / step)))
            held = w.get("held", False) and n.get("held", False)
            nearish = ("near", "contact")
            seg_kind = "near" if (w["kind"] in nearish or n["kind"] in nearish) and not held else n["kind"]
            seg_desks = n.get("seg_desks", n.get("desks", dflt))
            seg_plate = None if held else (n.get("plate_on") or plate_on)
            for j in range(1, k):
                f = j / k
                check({s: q0[s] + f * (q1[s] - q0[s]) for s in SIDES}, seg_kind, held, f"{w['name']}->{n['name']}@{f:.2f}",
                      seg_desks, seg_plate, n.get("att"))
    # de-duplicate (one line per segment and kind of failure)
    import re
    seen, uniq = set(), []
    for e in errs:
        key = re.sub(r"[-+0-9.]+", "#", e.split("@")[0].split(":")[0] + ":" + e.split(":", 1)[1])
        if key not in seen:
            seen.add(key)
            uniq.append(e)
    return {"ok": not errs, "errors": uniq[:40], "n_errors": len(errs),
            "min": {k: (round(v, 4) if math.isfinite(v) else None) for k, v in mins.items()}}


# ------------------------------------------------------------------------------------------------ lift / base
def lift_recommendation(desk_z_now, lift_now, target_z=TABLE_Z, lift_min=None, lift_max=None):
    """Lift (height_state units) that puts a desk seen at manip z `desk_z_now` (at lift `lift_now` units) at
    `target_z`, clamped to the lift range. Returns dict(action stay|move, height, desk_z_after, residual_m)."""
    L_now = lift_units_to_m(lift_now)
    L_req = L_now + (desk_z_now - target_z) / 2.0
    h_req = lift_m_to_units(L_req)
    h = float(np.clip(h_req, LIFT_UNITS_MIN if lift_min is None else lift_min, LIFT_UNITS_MAX if lift_max is None else lift_max))
    z_after = desk_z_now - 2.0 * (lift_units_to_m(h) - L_now)
    if abs(z_after - desk_z_now) < STAY_TOL_M:       # the commanded change would move the desk < 1 cm
        return {"action": "stay", "height": round(float(lift_now)), "height_ideal": round(h_req), "desk_z_after": round(desk_z_now, 4),
                "residual_m": round(desk_z_now - target_z, 4), "clamped": False}
    return {"action": "move", "height": round(h), "height_ideal": round(h_req), "desk_z_after": round(z_after, 4),
            "residual_m": round(z_after - target_z, 4), "clamped": bool(abs(h - h_req) > 0.5)}


def base_candidates(c_xy, desk, x_target=PINCH_X, y_try=0.10):
    """(yaw, drive, plate_xy_after, desk_after) candidates, smallest |yaw| first: yaw 0 when the plate's lateral offset
    after the drive is within y_try, then 25 / 50 / 75 / 100 % of the turn that centres the plate. The drive brings the
    plate centre to x_target, limited so the base front stays EDGE_MIN - BASE_FRONT_X from the desk boundary."""
    v = np.asarray(c_xy, float)[:2] - TURN_CENTRE
    yaw_full = math.atan2(v[1], v[0])
    out = []
    for fr in (0.0, 0.25, 0.5, 0.75, 1.0):
        yaw = fr * yaw_full
        if fr > 0 and abs(yaw_full) < math.radians(1.0):
            break
        p = move_point(c_xy, yaw, 0.0)
        drive = float(p[0] - x_target)
        d0 = desk.moved(yaw, 0.0)
        # drive limit: base gap >= EDGE_MIN - BASE_FRONT_X
        gap_need = EDGE_MIN - BASE_FRONT_X
        n_x = d0.n[0]
        if n_x > 1e-6:
            drive_max = (d0.base_gap() - gap_need) / n_x
            drive = min(drive, drive_max)
        p2 = move_point(c_xy, yaw, drive)
        if fr == 0.0 and abs(p2[1]) > y_try:
            continue
        out.append((yaw, drive, p2, desk.moved(yaw, drive)))
        if fr == 0.0:
            break
    if not out:
        pass
    return out


# ------------------------------------------------------------------------------------------------ pick
def _pinch(pm, c_xy, z_top, psis=None):
    tries = ((0.008, 0.0), (0.008, -0.01), (0.008, 0.01), (0.011, 0.0))   # real_stages.grasp_and_lift order
    for ins, xs in tries:
        p = K.plan_lip_pinch(pm, np.asarray(c_xy, float), insert=ins, x_shift=xs, z_top=z_top, psis=psis)
        if p:
            p["_insert"], p["_x_shift"] = ins, xs
            yield p


def _slerp(R0, R1, f):
    """NaN-safe slerp (tc_motion._slerp_R divides by |w| = 0 when the two rotations are equal up to rounding)."""
    Rd = R1 @ R0.T
    c = max(-1.0, min(1.0, (np.trace(Rd) - 1) / 2))
    ang = math.acos(c)
    if ang < 1e-6:
        return R0.copy()
    w = np.array([Rd[2, 1] - Rd[1, 2], Rd[0, 2] - Rd[2, 0], Rd[1, 0] - Rd[0, 1]])
    nw = np.linalg.norm(w)
    if nw < 1e-12:
        return R0.copy() if f < 0.5 else R1.copy()
    return TM.rot_about(w / nw, f * ang) @ R0


def cart_lines(q0s, T1s, step=0.005, step_deg=2.0, max_jump=0.06):
    """Straight tool line per arm to its own goal pose (shared sample count), continuation IK (tc_motion.ik_track).
    Same as tc_motion.multi_cart with a NaN-safe orientation interpolation. Returns ({side: [q...]}, ok)."""
    T0s = {s: tool_T(s, q0s[s]) for s in q0s}
    n = 1
    for s in q0s:
        dp = float(np.linalg.norm(T1s[s][:3, 3] - T0s[s][:3, 3]))
        n = max(n, int(math.ceil(max(dp / step, _rot_angle_deg(T1s[s][:3, :3] @ T0s[s][:3, :3].T) / step_deg))))
    out = {}
    for s in q0s:
        T0, T1 = T0s[s], T1s[s]
        q = np.asarray(q0s[s], float)
        out[s] = [q]
        for k in range(1, n + 1):
            f = k / n
            q2, pe, ae = TM.ik_track(s, T0[:3, 3] + f * (T1[:3, 3] - T0[:3, 3]), _slerp(T0[:3, :3], T1[:3, :3], f), q,
                                     k_null=TM.K_NULL_PATH, null_iters=2)
            if not np.all(np.isfinite(q2)) or pe > 1e-3 or ae > 0.6 or np.abs(q2 - q).max() > max_jump:
                return out, False
            out[s].append(q2)
            q = q2
    return out, True


PRE_BEHIND = 0.04       # m: pre-pose tool points this far behind the desk boundary
PRE_UP = 0.03           # m: and this much higher than `above`


def _pre_pose(q_above, desk, behind=PRE_BEHIND, up=PRE_UP):
    """Pre-pose: the `above` tool poses pulled back (along the desk normal) until the tool points are `behind` m behind
    the desk boundary, and raised by `up` - hands raised in front of the chest, elbows bent, wrists already turned for
    the approach. Tool line from `above` (continuation IK, so the arm posture is the one that continues to above).
    Returns ({side: [q above .. q pre]}, ok)."""
    T1 = {}
    for s in SIDES:
        T = tool_T(s, q_above[s]).copy()
        sd = float(desk.n @ T[:2, 3] - desk.d)
        T[:2, 3] -= max(0.0, sd + behind) * desk.n
        T[2, 3] += up
        T1[s] = T
    return cart_lines({s: np.asarray(q_above[s], float) for s in SIDES}, T1)


def _rigid_chain(q0s, motions, step=0.005):
    path, ok, _ = TM.rigid_paths({s: np.asarray(q0s[s], float) for s in SIDES}, motions, step=step)
    return path, ok


def _subdivide(path, n_seg_max, rel0, tol_m=0.0015, tol_deg=1.0, min_parts=1):
    """Pick the fewest samples of a dense two-arm path so that joint-space lines between them keep the left-right tool
    pose within tolerance (checked on 8 points per line). Returns indices into the path (excluding 0, incl. last)."""
    N = len(path["left"]) - 1
    for parts in range(min_parts, n_seg_max + 1):
        idx = [round(N * k / parts) for k in range(parts + 1)]
        good = True
        for a, b in zip(idx[:-1], idx[1:]):
            for f in np.linspace(0, 1, 9)[1:-1]:
                qL = path["left"][a] + f * (path["left"][b] - path["left"][a])
                qR = path["right"][a] + f * (path["right"][b] - path["right"][a])
                dm, dd = rigid_dev(qL, qR, rel0)
                if dm > tol_m or dd > tol_deg:
                    good = False
                    break
            if not good:
                break
        if good:
            return idx[1:]
    return [round(N * k / n_seg_max) for k in range(1, n_seg_max + 1)]


def natural_pre(desk, pm=None, c_xy=None, clear=0.04, plate_clear=0.03):
    """Natural pre-pose: the HOME family (upper arm hanging, forearm forward, wrists neutral, mirrored) with the
    forearm raised until every hand point over `desk` is >= clear above its top and >= plate_clear above the plate's
    rim inside its radius + 3 cm. Returns ({side: q}, alpha) or (None, None)."""
    base = np.asarray(G.HOME["left"], float)
    for alpha in np.arange(0.0, 0.81, 0.05):
        qL = base.copy()
        qL[3] = base[3] - alpha
        p = Pose(qL, mirror(qL), 0.012)
        if self_clearance(None, None, pose=p)["min"] < SELF_CLEAR + 0.005:
            continue
        ok = True
        for sd in SIDES:
            P = p.hand[sd]
            over = desk.over(P)
            if over.any() and P[over, 2].min() < desk.z + clear:
                ok = False
            if pm is not None:
                r = np.linalg.norm(P[:, :2] - np.asarray(c_xy[:2]), axis=1)
                inn = r < pm.R + 0.03
                if inn.any() and P[inn, 2].min() < desk.z + pm.rim + plate_clear:
                    ok = False
        if ok:
            return {"left": qL, "right": mirror(qL)}, round(float(alpha), 2)
    return None, None


def _backoff(q_from, q_to, desk, kind_to, fq, max_b=0.6, plate_on=None):
    """Smallest back-off (m, robot driving straight back) at which the joint line q_from -> q_to clears `desk` (and
    the plate standing on it, if given)."""
    ctx = {"fq": fq, "desk": None}
    for b in [0.0] + [round(0.05 * k, 2) for k in range(1, int(max_b / 0.05) + 1)]:
        d_b = desk.moved(0.0, -b)
        a = _wp("a", q_from, GRIP_ROBOT_CLOSED, "rest")
        a["desks"] = [d_b]
        w = _wp("b", q_to, GRIP_ROBOT_CLOSED, kind_to)
        w["desks"] = [d_b]
        if plate_on is not None:
            w["plate_on"] = (plate_on[0], np.asarray(plate_on[1], float) + d_b.n * b, plate_on[2])
        if validate([a, w], ctx)["ok"]:
            return b, d_b
    return None, None


def _approach(w_from, w_to, desk, ctx, grip, plate_on):
    """None if the joint line w_from -> w_to validates, else an intermediate 'approach' waypoint (w_to's tool poses
    pulled back 6 cm and up 4 cm, then pulled behind the desk edge) whose two lines validate; False if none does."""
    c = dict(ctx)
    c["desk"] = desk
    if validate([w_from, w_to], c)["ok"]:
        return None
    q_to = {s: w_to[s] for s in SIDES}
    for how in ("back", "edge", "edge2"):
        if how == "back":
            T1 = {}
            for s in SIDES:
                T = tool_T(s, q_to[s]).copy()
                T[:3, 3] += [-0.06, 0.0, 0.04]
                T1[s] = T
            pth, ok = cart_lines(q_to, T1)
        elif how == "edge":
            pth, ok = _pre_pose(q_to, desk)
        else:
            pth, ok = _pre_pose(q_to, desk, behind=0.02, up=0.02)
        if not ok:
            continue
        m = _wp("approach", {s: pth[s][-1] for s in SIDES}, grip, "pre", note="approach: wrists turned for the pinch, hands back / up")
        m["plate_on"] = plate_on
        if validate([w_from, m, w_to], c)["ok"]:
            return m
    return False


def plan_pick(*a, **k):
    """See _plan_pick_impl (lip pinch, package style)."""
    with ik_box():
        return _plan_pick_impl(*a, **k)


def _plan_pick_impl(plate_xyz_manip, radius, rim_h, desk_top_z_manip, lift_now, well_h=None, edge_x=None, move_base=True,
              adjust_lift=True, x_target=PINCH_X, level=True, carry=True):
    """Plan a two-arm lip-pinch pick of one plate.

    plate_xyz_manip: plate centre (x, y[, z]) in the manip frame at the CURRENT base pose and lift; radius, rim_h (m):
    the detection (PlateModel); desk_top_z_manip: desk top in the same frame; lift_now: rt/height_state units.
    edge_x: desk near edge (manip x, robot square to it); None -> radius + 0.03 in front of the plate centre.
    move_base=False / adjust_lift=False: plan at the given pose / lift (sweep, or when the dock is already final).
    Returns dict: ok, why, lift{action, height, desk_z_after}, base{yaw_rad, backoff_m, drive_m, sequence},
    plate_after, waypoints[...] (name, left[7], right[7], grip_left, grip_right (robot units), T (s to reach it from
    the previous waypoint), settle (s), drive_before_m), validation, grasp{psi, phi, gap, fq, insert, level_deg, ...},
    carry{...}, held (input for plan_place)."""
    c0 = np.asarray(plate_xyz_manip, float)
    pm = K.PlateModel(radius, rim_h, well_h)
    if edge_x is None:
        edge_x = float(c0[0] - pm.R - 0.03)
    res = {"ok": False, "why": None, "input": {"plate": np.round(c0, 4).tolist(), "radius": radius, "rim_h": rim_h,
                                               "desk_z": desk_top_z_manip, "lift_now": lift_now, "edge_x": round(edge_x, 4)}}
    lift = lift_recommendation(desk_top_z_manip, lift_now) if adjust_lift else \
        {"action": "stay", "height": round(float(lift_now)), "desk_z_after": round(float(desk_top_z_manip), 4)}
    res["lift"] = lift
    z_top = float(lift["desk_z_after"])
    desk0 = Desk(z_top, edge_x)
    cands = base_candidates(c0[:2], desk0, x_target) if move_base else [(0.0, 0.0, c0[:2].copy(), desk0)]
    if not cands:
        res["why"] = "no base pose (plate too far sideways for yaw 0 and turn candidates)"
        return res
    tried = []
    for yaw, drive, c_xy, desk in cands:
        if move_base and desk.base_gap() < EDGE_MIN - BASE_FRONT_X - 1e-6:
            tried.append({"yaw_deg": round(math.degrees(yaw), 1), "why": "base would be closer than EDGE_MIN to the desk"})
            continue
        desk_raise = desk0.moved(yaw, 0.0)
        out = _plan_at(pm, c_xy, z_top, desk, desk_raise, drive, level=level, carry=carry)
        tried.append({"yaw_deg": round(math.degrees(yaw), 1), "drive_m": round(drive, 4), "plate_after": np.round(c_xy, 4).tolist(),
                      "why": out.get("why"), "validation_errors": (out.get("validation") or {}).get("errors", [])[:6]})
        if out["ok"]:
            res.update(out)
            res["ok"] = True
            b = out["backoff_m"]
            res["base"] = {"yaw_rad": round(yaw, 4), "yaw_deg": round(math.degrees(yaw), 2), "backoff_m": b,
                           "drive_m": round(drive + b, 4), "net_forward_m": round(drive, 4),
                           "desk_edge_to_base_front_m": round(desk.base_gap(), 4),
                           "sequence": ["lift to lift.height (arms at REST)",
                                        f"turn {math.degrees(yaw):+.1f} deg about the wheel-axle centre (CCW +)",
                                        *([f"drive back {b:.2f} m (room to raise the arms)"] if b > 0 else []),
                                        "arms: rest -> pre (natural, hands above the desk)",
                                        f"drive {drive + b:+.3f} m straight ahead (plate centre -> x {c_xy[0]:.3f})",
                                        "arms: approach -> ... -> carry"]}
            res["plate_after"] = np.round(c_xy, 4).tolist()
            res["tried"] = tried
            return res
    res["tried"] = tried
    res["why"] = "; ".join(sorted({t["why"] or "validation" for t in tried}))
    return res


def _plan_at(pm, c_xy, z_top, desk, desk_raise=None, drive=0.0, level=True, carry=True):
    """Lip pinch + full waypoint chain at a fixed base pose. Returns dict(ok, why, waypoints, validation, grasp, held)."""
    desk_raise = desk if desk_raise is None else desk_raise
    last = {"ok": False, "why": "lip pinch unreachable (package plan_lip_pinch: IK / clearance)"}
    excluded = []
    for _attempt in range(2):
        psis = tuple(p for p in K.LIP_PSIS if p not in excluded)
        if not psis:
            break
        plan = next(_pinch(pm, c_xy, z_top, psis=psis), None)
        if plan is None:
            return last
        _dbg("pinch found")
        out = _chain(plan, pm, c_xy, z_top, desk, desk_raise, drive, level=level, carry=carry)
        _dbg("chain done", out["ok"], out.get("why"), (out.get("validation") or {}).get("errors", [])[:6])
        if out["ok"]:
            return out
        last = out
        # a second pinch candidate only helps when the failure is in the pinch-specific part of the chain
        errs = " ".join((out.get("validation") or {}).get("errors", [])) + (out.get("why") or "")
        if not any(k in errs for k in ("above", "out", "in:", "in->", "close", "lift", "level", "approach")):
            break
        excluded.append(plan["left"]["psi"])
    return last


_DEBUG = bool(os.environ.get("R1D_PLAN_DEBUG"))


def _dbg(*a):
    if _DEBUG:
        import time as _t
        print(f"[{_t.strftime('%H:%M:%S')}]", *a, file=sys.stderr, flush=True)


def _held_wps(path, base_name, kind, grip, rel0, note, settle, speed=None):
    """Waypoints from a dense rigid two-arm path: fewest joint-space segments keeping the pinch rigid."""
    out = []
    idx = _subdivide(path, 4, rel0)
    for k, i in enumerate(idx):
        last_ = k == len(idx) - 1
        w = _wp(base_name if last_ else f"{base_name}_via{k + 1}", {s: path[s][i] for s in SIDES}, grip, kind,
                settle=settle if last_ else 0.0, note=note if last_ else "via (keeps the pinch rigid)")
        w["held"] = True
        if speed:
            w["speed"] = speed
        out.append(w)
    return out


def _chain(plan, pm, c_xy, z_top, desk, desk_raise, drive=0.0, level=True, carry=True):
    """Waypoints REST -> pre -> [drive] -> approach -> above -> out -> in -> close -> lift30 -> lift100 -> level -> carry."""
    _dbg("chain start psi", plan["left"]["psi"], "phi", plan["left"]["phi"])
    fq = float(max(plan[s]["fq"] for s in SIDES))
    g_open, g_closed = grip_robot(fq), GRIP_ROBOT_CLOSED
    q_in = {s: np.asarray(plan[s]["in"], float) for s in SIDES}
    # plate frame at the grasp (centre on the desk top, level) and its predicted settled attitude after lift-off
    T_P0 = np.eye(4)
    T_P0[:3, 3] = [c_xy[0], c_xy[1], z_top]
    u, pL, ang = TM.level_angle(plan, list(SIDES))
    T_pred0 = rot_about(u, -ang, pL) @ T_P0
    TL0 = tool_T("left", q_in["left"])
    ctx = {"fq": fq, "desk": desk, "pm": pm, "rel0": rel_pose(q_in["left"], q_in["right"]), "G_left": np.linalg.inv(TL0),
           "T_plate_rigid": T_P0, "T_plate_pred": T_pred0}
    plate_on = (pm, np.asarray(c_xy, float), z_top)
    # natural pre-pose, raised over the desk / plate at the FINAL pose (it is held through the drive)
    q_pre, alpha = natural_pre(desk, pm, c_xy)
    if q_pre is None:
        return {"ok": False, "why": "no natural pre-pose clears the desk (desk too high in the manip frame)"}
    b, desk_b = _backoff(REST, q_pre, desk_raise, "pre", fq)
    if b is None:
        return {"ok": False, "why": "rest -> pre sweeps the desk even 0.6 m back"}
    wps = [_wp("rest", REST, g_closed, "rest")]
    wps[0]["desks"] = [desk_b]
    w = _wp("pre", q_pre, g_open, "pre", note=f"natural pre-pose (HOME family, forearm raised {alpha:.2f} rad), grippers opening to fq")
    w["desks"], w["seg_desks"] = [desk_b, desk], [desk_b]
    wps.append(w)
    # pre -> above directly when that joint line is clear, else through an approach pose (the above tool poses pulled
    # back / up, wrists already turned for the pinch)
    q_ab = {s: np.asarray(plan[s]["above"], float) for s in SIDES}
    w_ab = _wp("above", q_ab, g_open, "above", note="5 cm above the outside pose")
    w_ab["plate_on"] = plate_on
    mid = _approach(wps[-1], w_ab, desk, ctx, g_open, plate_on)
    if mid is False:
        return {"ok": False, "why": "pre -> above: no clear joint line (direct or via an approach pose)"}
    if mid is not None:
        wps.append(mid)
    (mid or w_ab)["drive_before_m"] = round(drive + b, 4)
    wps.append(w_ab)
    w = _wp("out", {s: plan[s]["out"] for s in SIDES}, g_open, "near", note="4 cm outside the lip along the approach")
    w["plate_on"], w["speed"] = plate_on, "out"
    wps.append(w)
    w = _wp("in", q_in, g_open, "contact", settle=0.5, note="lower finger under the lip, upper over it")
    w["plate_on"], w["speed"] = plate_on, "in"
    wps.append(w)
    w = _wp("close", q_in, g_closed, "contact", T=1.5, settle=1.5,
            note="command closed (0.50); contact stops the jaws; confirm both squeezes before lifting (else lip_deeper)")
    w["held"] = True
    wps.append(w)
    # lift: rigid two-arm translation (continuation IK from the pinch), waypoints at 30 % and 100 %
    lift_path, ok = _rigid_chain(q_in, [("trans", (0.0, 0.0, LIFT_M))])
    if not ok:
        return {"ok": False, "why": "rigid lift IK"}
    N = len(lift_path["left"]) - 1
    i30 = int(round(N * LIFT_FRACS[0]))
    wps += _held_wps({s: lift_path[s][:i30 + 1] for s in SIDES}, "lift30", "lift_low", g_closed, ctx["rel0"],
                     f"plate {round(1000 * LIFT_M * LIFT_FRACS[0])} mm up; check the grip", 1.0, "lift")
    wps += _held_wps({s: lift_path[s][i30:] for s in SIDES}, "lift100", "lift", g_closed, ctx["rel0"],
                     f"plate {round(1000 * LIFT_M)} mm up", 1.0, "lift")
    grasp_info = {"psi": plan["left"]["psi"], "phi": plan["left"]["phi"], "gap": plan["left"]["gap"], "fq": fq,
                  "grip_open_robot": g_open, "insert": plan["_insert"], "x_shift": plan["_x_shift"],
                  "cs": [plan[s]["cs"] for s in SIDES], "p_in": {s: np.round(plan[s]["p_in"], 4).tolist() for s in SIDES},
                  "predicted_pitch_deg": round(math.degrees(ang), 1), "level_deg": 0.0, "pre_alpha": alpha}
    q_cur = {s: wps[-1][s] for s in SIDES}
    lift_top = q_cur
    # levelling about the pinch line, as far as reachable / valid (tc_motion.level_angle: lip settles parallel to the jaws)
    if level and abs(ang) > math.radians(1.0):
        for frac in (1.0, 0.8, 0.6, 0.4, 0.2):
            a_ = frac * ang
            pth, ok = _rigid_chain(q_cur, [("rot", u, np.asarray(pL) + [0, 0, LIFT_M], a_)])
            if not ok:
                continue
            cand = _held_wps(pth, "level", "level", g_closed, ctx["rel0"],
                             f"rotate {math.degrees(a_):+.1f} deg about the pinch line (predicted settled tilt {math.degrees(ang):+.1f} -> {math.degrees(ang - a_):+.1f})", 0.5)
            if validate([wps[-1]] + cand, ctx)["ok"]:
                wps += cand
                q_cur = {s: wps[-1][s] for s in SIDES}
                grasp_info["level_deg"] = round(math.degrees(a_), 1)
                break
    # carry: rigid translation onto the centre line and toward the body, as far as the checks allow
    carry_info = None
    if carry:
        y_c = -float(c_xy[1])
        best_dx, q_c, prev = None, q_cur, 0.0
        if abs(y_c) > 1e-3:
            pth, ok = _rigid_chain(q_cur, [("trans", (0.0, y_c, 0.0))])
            q_c = {s: pth[s][-1] for s in SIDES} if ok else None
        if q_c is not None:
            w = _wp("carry", q_c, g_closed, "carry")
            w["held"] = True
            if validate([w], ctx)["ok"]:
                best_dx = 0.0
            for dx in [-0.02 * k for k in range(1, 9)]:
                pth, ok = _rigid_chain(q_c, [("trans", (dx - prev, 0.0, 0.0))])
                if not ok:
                    break
                qe = {s: pth[s][-1] for s in SIDES}
                w = _wp("carry", qe, g_closed, "carry")
                w["held"] = True
                if not validate([w], ctx)["ok"]:
                    break
                best_dx, q_c, prev = dx, qe, dx
        if best_dx is not None:
            pth, ok = _rigid_chain(q_cur, [("trans", (0.0, y_c, 0.0)), ("trans", (best_dx, 0.0, 0.0))])
            if ok:
                wps += _held_wps(pth, "carry", "carry", g_closed, ctx["rel0"], "carry posture: plate close to the body, centred", 0.5)
                Tc = tool_T("left", wps[-1]["left"]) @ ctx["G_left"] @ T_P0
                carry_info = {"plate_centre_manip": np.round(Tc[:3, 3], 4).tolist(), "moved_m": [round(best_dx, 3), round(y_c, 3), 0.0]}
    _dbg("waypoints built", len(wps))
    wps = finalize(wps)
    val = validate(wps, ctx)
    _dbg("validated", val["ok"])
    held = {"plan": plan, "pm": pm, "c_xy": np.asarray(c_xy, float), "z_top": z_top, "fq": fq, "q_in": q_in, "lift_top": lift_top,
            "level": (u, pL, float(grasp_info["level_deg"]) * math.pi / 180), "ctx": ctx,
            "carry": {s: wps[-1][s] for s in SIDES}}
    if carry_info:
        Tl = tool_T("left", wps[-1]["left"]) @ ctx["G_left"]
        Pp = plate_world(pm, Tl @ T_pred0)
        Pr = plate_world(pm, Tl @ T_P0)
        carry_info["plate_low_point_manip_z"] = round(float(min(Pp[:, 2].min(), Pr[:, 2].min())), 4)
        carry_info["plate_low_above_desk_m"] = round(carry_info["plate_low_point_manip_z"] - z_top, 4)
        p_last = Pose(wps[-1]["left"], wps[-1]["right"], 0.0)
        carry_info["hand_low_point_manip_z"] = round(min(float(p_last.hand[s][:, 2].min()) for s in SIDES), 4)
        carry_info["settled_tilt_deg"] = round(abs(math.degrees(ang) - grasp_info["level_deg"]), 1)
    return {"ok": val["ok"], "why": None if val["ok"] else "validation", "waypoints": to_json(wps), "_wps": wps, "validation": val,
            "grasp": grasp_info, "carry": carry_info, "held": held, "z_top": z_top, "backoff_m": b}


# ------------------------------------------------------------------------------------------------ place
def plan_place(*a, **k):
    """See _plan_place_impl."""
    with ik_box():
        return _plan_place_impl(*a, **k)


def _plan_place_impl(surface_z_manip, slot_xy, held, lift_now=None, edge_x=None, move_base=True, adjust_lift=True):
    """Mirror of the pick at the delivery surface: carry -> over the slot (levelled, 9 cm up) -> un-level -> 2.7 cm up
    -> touch (release height, 4 mm) -> open (fq) -> out -> above -> approach -> pre -> [drive back] -> REST.

    surface_z_manip: surface top in the manip frame at the current pose and lift_now (units); slot_xy: wanted plate
    centre on it (manip, current pose); held: plan_pick(...)["held"]. The base turns / drives (as for the pick) so the
    slot lands where the plate was pinched, and the lift is set so the surface sits at the pick desk's manip height;
    residual offsets (lift clamp, EDGE_MIN) are absorbed by rigid moves of the held plate."""
    pm = held["pm"]
    c_pick, z_pick = held["c_xy"], held["z_top"]
    slot_xy = np.asarray(slot_xy, float)[:2]
    if edge_x is None:
        edge_x = float(slot_xy[0] - pm.R - 0.025)
    res = {"ok": False, "why": None, "input": {"surface_z": surface_z_manip, "slot": np.round(slot_xy, 4).tolist(),
                                               "lift_now": lift_now, "edge_x": round(edge_x, 4)}}
    lift_now = 0.0 if lift_now is None else lift_now
    lift = lift_recommendation(surface_z_manip, lift_now, target_z=z_pick) if adjust_lift else \
        {"action": "stay", "height": round(float(lift_now)), "desk_z_after": round(float(surface_z_manip), 4)}
    res["lift"] = lift
    z_s = float(lift["desk_z_after"])
    desk0 = Desk(z_s, edge_x)
    cands = base_candidates(slot_xy, desk0, float(c_pick[0])) if move_base else [(0.0, 0.0, slot_xy.copy(), desk0)]
    tried = []
    for yaw, drive, s_xy, desk in cands:
        out = _place_at(held, s_xy, z_s, desk)
        tried.append({"yaw_deg": round(math.degrees(yaw), 1), "drive_m": round(drive, 4), "slot_after": np.round(s_xy, 4).tolist(),
                      "why": out.get("why"), "validation_errors": (out.get("validation") or {}).get("errors", [])[:6]})
        if out["ok"]:
            res.update(out)
            res["ok"] = True
            b = out["backoff_m"]
            res["base"] = {"yaw_rad": round(yaw, 4), "yaw_deg": round(math.degrees(yaw), 2), "drive_m": round(drive, 4),
                           "retreat_m": b, "desk_edge_to_base_front_m": round(desk.base_gap(), 4),
                           "sequence": ["lift to lift.height (holding, carry posture)",
                                        f"turn {math.degrees(yaw):+.1f} deg (CCW +)",
                                        f"drive {drive:+.3f} m (slot centre -> x {s_xy[0]:.3f}; the carry posture clears the top)",
                                        "arms: over_slot ... pre", *([f"drive back {b:.2f} m"] if b > 0 else []), "arms: rest"]}
            res["tried"] = tried
            return res
    res["tried"] = tried
    res["why"] = "; ".join(sorted({t["why"] or "validation" for t in tried}))
    return res


def _place_at(held, s_xy, z_s, desk):
    """Place at a fixed base pose: LEVELLED descent first (the plate as levelled in the carry lands flat, jaws open in
    their levelled attitude and back out along their own approach axis); else the baseline mirror (un-level over the
    slot, i.e. back to the grasp attitude, then descend: the plate - predicted pitched - lands rim first and turns flat
    in the jaws, as real_stages.set_down does)."""
    last, why = None, {}
    for mode in ("level", "baseline"):
        if mode == "baseline" and abs(held["level"][2]) < 1e-9:
            break
        out = _place_mode(held, s_xy, z_s, desk, mode)
        out["place_mode"] = mode
        why[mode] = out.get("why") if out.get("why") != "validation" else (out.get("validation") or {}).get("errors", [])[:4]
        if out["ok"]:
            out["modes_tried"] = why
            return out
        last = out
    last["modes_tried"] = why
    last["validation"] = {"errors": [f"{m}: {e}" for m, es in why.items() for e in (es if isinstance(es, list) else [es])]}
    return last


def _place_mode(held, s_xy, z_s, desk, mode):
    plan, pm, ctx0 = held["plan"], held["pm"], held["ctx"]
    ctx = dict(ctx0)
    ctx["desk"] = desk
    fq = held["fq"]
    g_open, g_closed = grip_robot(fq), GRIP_ROBOT_CLOSED
    c_pick, z_pick = held["c_xy"], held["z_top"]
    d = np.array([s_xy[0] - c_pick[0], s_xy[1] - c_pick[1], z_s - z_pick])       # plate offset place vs pick
    u, pL, a_ = held["level"]
    q_car = held["carry"]
    # levelled lift-100 tool pose over the slot = Trans(d) . Rot(u, a, pL + L) . Trans(L) . T_in (as in the pick)
    lvl = rot_about(u, a_, np.asarray(pL) + [0, 0, LIFT_M]) if abs(a_) > 1e-9 else np.eye(4)
    Td, TL = np.eye(4), np.eye(4)
    Td[:3, 3] = d
    TL[2, 3] = LIFT_M
    TL_goal = Td @ lvl @ TL @ tool_T("left", held["q_in"]["left"])
    dp = TL_goal[:3, 3] - tool_T("left", q_car["left"])[:3, 3]
    w = _wp("carry", q_car, g_closed, "carry", note="carry posture (the drive-in is checked with it)")
    w["held"] = True
    wps = [w]
    pth, ok = _rigid_chain(q_car, [("trans", tuple(dp))])
    if not ok:
        return {"ok": False, "why": "over-slot IK (carry -> levelled, 9 cm over the slot)"}
    wps += _held_wps(pth, "over_slot", "carry", g_closed, ctx["rel0"], "plate levelled, 9 cm over its place", 0.5)
    q_cur = {s: wps[-1][s] for s in SIDES}
    if mode == "baseline" and abs(a_) > 1e-9:
        pth, ok = _rigid_chain(q_cur, [("rot", u, np.asarray(pL) + d + [0, 0, LIFT_M], -a_)])
        if not ok:
            return {"ok": False, "why": "un-level IK"}
        wps += _held_wps(pth, "unlevel", "level", g_closed, ctx["rel0"], "back to the grasp attitude", 0.3)
        q_cur = {s: wps[-1][s] for s in SIDES}
    # descent: levelled mode keeps the plate's predicted (settled + levelled) attitude: drop until its lowest point
    # is PLACE_RELEASE_DZ over the surface; baseline: back to the pinch height + PLACE_RELEASE_DZ
    Tl_now = tool_T("left", q_cur["left"]) @ ctx["G_left"]
    if mode == "level":
        low = float(plate_world(pm, Tl_now @ ctx["T_plate_pred"])[:, 2].min())
        drop = low - (z_s + PLACE_RELEASE_DZ)
        att = "settled"
    else:
        drop = LIFT_M - PLACE_RELEASE_DZ
        att = None
    pth, ok = _rigid_chain(q_cur, [("trans", (0.0, 0.0, -drop))])
    if not ok:
        return {"ok": False, "why": "descent IK"}
    N = len(pth["left"]) - 1
    i70 = int(round(N * max(0.0, drop - LIFT_M * 0.3) / drop))
    for nm, sub, kind, sp, note in (("lower30", {s: pth[s][:i70 + 1] for s in SIDES}, "lift", "lift", "plate ~27 mm over the surface"),
                                    ("touch", {s: pth[s][i70:] for s in SIDES}, "touch", "touch",
                                     "plate 4 mm over the surface (release height; the soft arm sags onto it)")):
        ws = _held_wps(sub, nm, kind, g_closed, ctx["rel0"], note, 1.0, sp)
        for w in ws:
            if att:
                w["att"] = att
        wps += ws
    q_touch = {s: wps[-1][s] for s in SIDES}
    Tp = tool_T("left", q_touch["left"]) @ ctx["G_left"] @ (ctx["T_plate_pred"] if mode == "level" else ctx["T_plate_rigid"])
    plate_on = (pm, Tp[:2, 3].copy(), z_s)
    w = _wp("open", q_touch, g_open, "contact", T=1.5, settle=1.0, note="open to fq (approach gap), the plate rests on the surface")
    w["plate_on"] = plate_on
    wps.append(w)
    # retreat: back out 4 cm along each jaw's own approach axis, then 5 cm up (the pick's out / above, mirrored)
    T_out, T_ab = {}, {}
    for s_ in SIDES:
        T = tool_T(s_, q_touch[s_]).copy()
        T[:3, 3] -= 0.04 * T[:3, 0]
        T_out[s_] = T
        T2 = T.copy()
        T2[2, 3] += 0.05
        T_ab[s_] = T2
    p_out, ok = cart_lines(q_touch, T_out, step=0.004)
    if not ok:
        return {"ok": False, "why": "retreat IK"}
    q_o = {s: p_out[s][-1] for s in SIDES}
    w = _wp("out", q_o, g_open, "near", note="back out along the approach")
    w["plate_on"], w["speed"] = plate_on, "back"
    wps.append(w)
    p_ab, ok = cart_lines(q_o, T_ab)
    if not ok:
        return {"ok": False, "why": "retreat-up IK"}
    q_a = {s: p_ab[s][-1] for s in SIDES}
    w = _wp("above", q_a, g_open, "above", note="5 cm up")
    w["plate_on"] = plate_on
    wps.append(w)
    q_pre, alpha = natural_pre(desk, pm, plate_on[1])
    if q_pre is None:
        return {"ok": False, "why": "no natural pre-pose clears the surface"}
    w_pre = _wp("pre", q_pre, g_closed, "pre", note="natural pose, hands above the surface; grippers closing")
    w_pre["plate_on"] = plate_on
    mid = _approach(w_pre, wps[-1], desk, ctx, g_open, plate_on)       # same intermediate as the pick, reversed
    if mid is False:
        return {"ok": False, "why": "above -> pre: no clear joint line"}
    if mid is not None:
        wps.append(mid)
    wps.append(w_pre)
    b, desk_b = _backoff(q_pre, REST, desk, "rest", fq, plate_on=plate_on)
    if b is None:
        return {"ok": False, "why": "pre -> rest sweeps the surface even 0.6 m back"}
    w = _wp("rest", REST, g_closed, "rest", note="carry-empty / rest posture")
    w["desks"], w["drive_before_m"] = [desk_b], -b
    w["plate_on"] = (pm, np.asarray(plate_on[1], float) + desk_b.n * b, z_s)     # the placed plate, seen after the back-off
    wps.append(w)
    wps = finalize(wps)
    val = validate(wps, ctx)
    return {"ok": val["ok"], "why": None if val["ok"] else "validation", "waypoints": to_json(wps), "_wps": wps,
            "validation": val, "offset_vs_pick_m": np.round(d, 4).tolist(), "slot_after": np.round(s_xy, 4).tolist(),
            "backoff_m": b}


# ------------------------------------------------------------------------------------------------ REST design
def rest_report(q_left=None, desk_z=(0.40, 0.45, 0.50, 0.55), edge_x=EDGE_MIN):
    """Checks of a REST candidate: limits, sphere clearances, hand/link heights over a desk docked at edge_x."""
    q_left = REST_LEFT if q_left is None else np.asarray(q_left, float)
    qs = {"left": q_left, "right": mirror(q_left)}
    lo, hi = valid_box("left")
    sc = self_clearance(qs["left"], qs["right"], 0.0)
    P, L = HG.hand_points("left", q_left, 0.0)
    out = {"limit_margin": round(float(np.min(np.minimum(q_left - lo, hi - q_left))), 3), "self": {k: round(v, 3) for k, v in sc.items()},
           "hand_x_max": round(float(P[:, 0].max()), 3), "hand_z_min": round(float(P[:, 2].min()), 3),
           "hand_y_max_abs": round(float(np.abs(P[:, 1]).max()), 3), "geometry": {}}
    g = THOME.geometry("left", q_left)
    out["geometry"] = {k: round(float(g[k]), 1) for k in ("upper_to_vertical_deg", "fore_to_horizontal_deg", "fore_heading_deg", "elbow_bend_deg")}
    out["geometry"]["elbow_out_m"] = round(float(g["elbow_out_m"]), 3)
    out["desk_clear"] = {}
    for z in desk_z:
        h, l = hand_desk("left", q_left, 0.0, Desk(z, edge_x))
        out["desk_clear"][z] = None if not math.isfinite(h) else round(h, 3)
    return out


def design_rest(seed=0, n=4000, hand_x_max=0.21):
    """Random search for a natural rest (left arm, right mirrored): arms hanging relaxed in front of the body - upper
    arm ~8 deg forward of vertical, forearm ~45 deg below horizontal pointing ahead (not outward), hands 25-40 cm
    above the base front (well clear of a desk top), wrists neutral.
    Hard constraints: every hand point behind x = hand_x_max (a desk docked at EDGE_MIN never reaches it), hands
    inside the base width (|y| <= 0.24) and not crossing the centre (y >= 0.05), sphere clearance >= 0.03 to the body
    (base included) and between the arms, joint margin >= 0.15, |wrist pitch| <= 0.2."""
    rng = np.random.default_rng(seed)
    lo, hi = valid_box("left")
    best = None
    for _ in range(n):
        q = np.array([rng.uniform(-0.8, 0.4), rng.uniform(-0.15, 0.5), rng.uniform(-1.0, 1.0), rng.uniform(-0.3, 1.9),
                      rng.uniform(-0.8, 0.8), rng.uniform(-0.2, 0.2), rng.uniform(-0.8, 0.8)])
        if np.any(q < lo + 0.15) or np.any(q > hi - 0.15):
            continue
        P, _ = HG.hand_points("left", q, 0.0)
        if P[:, 0].max() > hand_x_max or P[:, 1].min() < 0.05 or P[:, 1].max() > 0.24:
            continue
        g = THOME.geometry("left", q)
        f = g["fore_dir"]
        below = math.degrees(math.asin(max(-1.0, min(1.0, -f[2]))))
        cost = abs(g["upper_to_vertical_deg"] - 8) / 10 + abs(below - 45) / 15 + abs(g["fore_heading_deg"]) / 30 +             abs(q[4]) + abs(q[6]) + 2 * abs(q[5]) + abs(g["elbow_out_m"] - 0.02) * 20 + abs(P[:, 2].min() - 0.30) / 0.05
        if best is not None and cost >= best[0]:
            continue
        sc = self_clearance(q, mirror(q), 0.0)
        if sc["min"] < 0.03:
            continue
        best = (cost, q)
    return None if best is None else best[1]


_set_rest([0.0, 0.0, 0.6, 1.25, 0.0, 0.0, -0.4])       # left arm; the right arm is the mirror


def rest_min_lift_units(q_left=None, clear=0.03):
    """Lowest lift (height_state units) at which the REST hands keep `clear` m above the base_link spheres."""
    q_left = REST_LEFT if q_left is None else np.asarray(q_left, float)
    q = _qmap(q_left, mirror(q_left), 0.0)
    base = np.vstack([s_ for _, s_ in THOME.world_spheres(q, ["base_link"])])
    hands = np.vstack([s_ for _, s_ in THOME.world_spheres(q, [f"{sd}_{l}" for sd in SIDES for l in _ARM_SPH])])
    gap = _sd(hands, base)                       # at lift LIFT0; lowering the lift by dL raises the base by 2 dL
    return round(lift_m_to_units(LIFT0 - max(0.0, gap - clear) / 2.0))


REST_MIN_LIFT_UNITS = rest_min_lift_units()
