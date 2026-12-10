"""side_pick: the SIM's two-arm side lip pinch (package r1_table_clearing.handle_plate -> plan_lip_pinch: psi 45, phi 30-40
pitched down, closing axis ~vertical, gap 22-26 mm, insert 8 mm) in the operator's taught arm style, for ANY plate of a
measured scene. Torso turned by the waist so the plate is straight ahead + one straight base drive (or none).

Scene JSON (robot frame NOW): {"desk_h":0.727,"desk_edge_x":0.39,"desk_edge_yaw":0.0,"lift_now":399,"target":"blue",
  "plates":{"blue":{"c":[x,y],"R":..,"rim":..,"base_r":..}, ...}}
usage (laptop, offline; needs the hexashell Isaac-Sim tree via R1D_HEX_TREE and R1D_URDF with its meshes next to it):
  PYTHONPATH=src python -m r1d_plates.planning.side_pick --scene S.json --x 0.44 --z 0.50 [--drive D] --tag T
  --x: plate-centre distance in front of the torso after the dock; --drive: force the straight drive (else computed)
  output: $R1D_PLAN_OUT (default <skill root>/plans_out)/side_<target><tag>.json. config/plans/side_blue.json (the plan
  every plate used on 2026-11-14) came from this planner; that the current code reproduces it exactly is NOT verified.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

from . import grasp_plan as GP          # puts the hexashell tree on sys.path
from . import lip_nik as L
from .. import paths
from isaac import tc_home as THOME      # noqa: E402  (hexashell)
from isaac import tc_plate_skill as K   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--scene", required=True)
ap.add_argument("--x", type=float, default=0.44)
ap.add_argument("--z", type=float, default=0.50)
ap.add_argument("--drive", type=float, default=None)
ap.add_argument("--tag", default="")
ap.add_argument("--phis", default="35,30,40,25")
ap.add_argument("--psis", default="45,60,30")
ap.add_argument("--betas", default="0,15,-15")
A = ap.parse_args()
SC = json.load(open(A.scene))
TGT = SC["target"]
DESK_H, H_NOW, EDGE_X, EDGE_YAW = float(SC["desk_h"]), float(SC.get("lift_now", 0)), float(SC["desk_edge_x"]), float(SC.get("desk_edge_yaw", 0.0))
_p = SC["plates"][TGT]
PLATE = {"name": TGT, "c": tuple(_p["c"]), "R": _p["R"], "rim": _p["rim"], "base_r": _p.get("base_r", _p["R"] - 0.01)}
NEIGH = [(v["c"][0], v["c"][1], v["R"], v["rim"]) for k, v in SC["plates"].items() if k != TGT]
FRONT_GAP_MIN = 0.03
L.PSIS = tuple(float(v) for v in A.psis.split(","))
L.PHIS = tuple(float(v) for v in A.phis.split(","))
L.GAPS = (0.022, 0.026, 0.018)
L.INSERTS = (0.008, 0.011)
L.BETAS = tuple(float(v) for v in A.betas.split(","))


def lift_for(z_top):
    return 2000.0 * ((DESK_H - GP.BASE_H - z_top) / 2.0 + GP.LIFT0)


def waist_axis():
    T = GP.all_poses(THOME.qmap(np.zeros(7), np.zeros(7)))
    return T["waist_yaw_link"][:2, 3].copy()


def rot2(w):
    return np.array([[math.cos(w), -math.sin(w)], [math.sin(w), math.cos(w)]])


def to_torso(p_xy, w, o):
    return rot2(-w) @ (np.asarray(p_xy, float)[:2] - o) + o


def main():
    opt, x_t, z_top = "waist", A.x, A.z
    o = waist_axis()
    c = np.array(PLATE["c"])
    d_max = EDGE_X - (GP.BASE_FRONT_X + FRONT_GAP_MIN)
    if A.drive is not None:
        d = float(A.drive)
        cd = c - [d, 0.0]
        w = math.atan2(cd[1] - o[1], cd[0] - o[0])
        x_t = float(o[0] + np.linalg.norm(cd - o))
    elif opt == "waist":
        # drive d straight, then waist w: plate at (x_t, 0) in the torso frame: |c - d ex - o| = x_t - o_x
        rr = (x_t - o[0]) ** 2 - (c[1] - o[1]) ** 2
        if rr <= 0:
            print(json.dumps({"ok": False, "why": "x_target too short for the lateral offset"}))
            return
        d = float(c[0] - o[0] - math.sqrt(rr))
        cd = c - [d, 0.0]
        w = math.atan2(cd[1] - o[1], cd[0] - o[0])
    else:
        d = float(c[0] - x_t)
        w = 0.0
    if d > d_max + 1e-9:
        print(json.dumps({"ok": False, "why": f"drive {d:.3f} > {d_max:.3f} (robot front would be < {FRONT_GAP_MIN} m from the edge)", "opt": opt, "x_t": x_t}))
        return
    after = lambda p: np.asarray(p, float)[:2] - [d, 0.0]
    c_t = to_torso(after(c), w, o)
    neigh_t = [(*to_torso(after(n[:2]), w, o), n[2], n[3]) for n in NEIGH]
    # desk half-plane x >= EDGE_X - d (base frame after the drive) -> torso frame
    n_b = np.array([math.cos(EDGE_YAW), -math.sin(EDGE_YAW)])          # edge line x = e + tan(yaw) y, robot frame
    d_b = EDGE_X * math.cos(EDGE_YAW) - n_b[0] * d
    n_t = rot2(-w) @ n_b
    desk = GP.Desk(z_top, n=n_t, d=d_b - n_b @ (o - rot2(w) @ o))
    # self-collision: base / lift / pelvis do not turn with the waist -> rotate their spheres by -w about the axis
    q0 = THOME.qmap(np.zeros(7), np.zeros(7))
    T = GP.all_poses(q0)
    S = THOME._spheres()
    body = []
    for ln in THOME.BODY_LINKS:
        if ln not in S:
            continue
        P = S[ln][:, :3] @ T[ln][:3, :3].T + T[ln][:3, 3]
        if ln in ("base_link", "lift_mount_link", "lift_stage1_link", "lift_stage2_link", "pelvis_link") and w:
            P[:, :2] = (P[:, :2] - o) @ rot2(-w).T + o
        body.append(np.c_[P, S[ln][:, 3]])
    body = np.vstack(body)
    GP.body_spheres = lambda: body
    pm_kw = dict(PLATE)
    t0 = time.time()
    # plan_pick_lip builds its PlateModel inside: give it the foot radius through a subclass hook
    orig = K.PlateModel

    class PM(orig):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.base_r = pm_kw["base_r"]
    L.K.PlateModel = PM
    try:
        r = L.plan_pick_lip(tuple(c_t), PLATE["R"], PLATE["rim"], z_top, desk=desk, neighbours=neigh_t, betas=L.BETAS)
    finally:
        L.K.PlateModel = orig
    h = lift_for(z_top)
    wps = r.get("waypoints") or []
    for wp in wps:
        wp["waist"] = round(w, 4)
    # clearances to the neighbours at insert (hand mesh to the neighbour cylinders, horizontal)
    clear_n = None
    if r.get("_wps"):
        ins = next(x for x in r["_wps"] if x["name"] == "insert")
        p = GP.Pose(ins["left"], ins["right"], max(r["grip"]["finger_q_open"], 0.0))
        clear_n = {}
        for s in GP.SIDES:
            P = p.hand[s]
            low = P[:, 2] - z_top
            clear_n[s] = [round(float((np.hypot(P[:, 0] - nx, P[:, 1] - ny) - nR)[low < nh + 0.02].min()), 4) if (low < nh + 0.02).any() else None
                          for (nx, ny, nR, nh) in neigh_t]
    out = {"ok": r["ok"], "why": r.get("why"), "option": opt, "grasp_style": "sim side lip pinch (pitched)", "plate": PLATE, "desk_floor_h": DESK_H,
           "lift": {"height_now": H_NOW, "height": round(h), "z_top_manip": z_top, "in_range": 0 <= h <= L.LIFT_H_MAX},
           "base": {"drive_before_m": round(d, 4), "turn_rad": 0.0, "desk_edge_after_x": round(EDGE_X - d, 4),
                    "robot_front_to_edge_m": round(EDGE_X - d - GP.BASE_FRONT_X, 4)},
           "waist": {"yaw_rad": round(w, 4), "axis_xy_manip": np.round(o, 4).tolist(), "limit_rad": 2.618,
                     "note": "r1ctl move targets 'waist':[yaw]; turn the waist with the arms at 'ready' before 'above'"},
           "plate_in_torso_frame": np.round(c_t, 4).tolist(), "neighbours_in_torso_frame": [np.round(n, 4).tolist() for n in neigh_t],
           "neighbour_clearance_at_insert_m": clear_n, "grip": r.get("grip"), "grasp": r.get("grasp"),
           "self_clearance_at_insert": r.get("self_clearance_at_insert"),
           "validation": {k: v for k, v in (r.get("validation") or {}).items() if k in ("ok", "errors", "min", "n_errors")},
           "plate_after_drive": np.round(after(c), 4).tolist(), "scene": SC, "x_target": round(x_t, 4),
           "waypoints": wps, "plan_s": round(time.time() - t0, 1),
           "sequence": ["lift to lift.height (arms at ready)", f"drive {d:+.3f} m straight", f"waist yaw {w:+.3f} rad (arms at ready)",
                        "waypoints in order (each carries waist)"]}
    d_ = os.environ.get("R1D_PLAN_OUT") or str(paths.ROOT / "plans_out")
    os.makedirs(d_, exist_ok=True)
    fn = os.path.join(d_, f"side_{TGT}{A.tag}.json")
    with open(fn, "w") as f:
        json.dump(out, f, indent=1, default=float)
    print(json.dumps({k: out[k] for k in ("ok", "why", "option", "lift", "base", "waist", "plate_in_torso_frame", "neighbour_clearance_at_insert_m", "grip", "grasp", "plan_s")}, default=float))
    print("errors", out["validation"].get("errors", [])[:8])
    print("min", out["validation"].get("min"))
    print(fn)


if __name__ == "__main__":
    main()
