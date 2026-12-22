"""Side LIP-PINCH planner in the operator's taught arm style (2026-11-11, supersedes rim_plan's front-rim style).

Style: the operator hand-posed LEFT arm q_teach = [0.038, 0.735, -0.028, -0.108, -0.053, -0.287, -0.173] (upper arm
abducted ~42 deg, shoulder pitch ~0, forearm horizontal forward, wrist slightly down); right = left * MIRROR. The grasp
is the package's two-arm side LIP PINCH (tc_plate_skill.plan_lip_pinch geometry: jaws approach the plate's left / right
rim from outside, pitched down by phi, heading turned toward +x by psi, closing axis ~vertical, lower finger under the
lip, upper finger on top, `insert` inside the rim edge). The IK is nik.py-style (scipy least_squares in the URDF-0.05 /
wrist pitch +-0.47 box) regularised toward q_teach, and the LIFT (desk_manip = 1.125 - 2 L, L = h / 2000, h 0..840) and
the docking distance (plate centre x) are chosen so the pinch postures stay closest to q_teach.

Sequence (r1ctl move targets, joint-space min-jerk between consecutive waypoints, every line checked):
  ready (q_teach, jaws opening) -> above (5 cm over pre) -> pre (beside the rim, jaws open) -> insert -> close ->
  lift3 (3 cm) -> [back:] lower (set down) -> open -> pre -> above -> ready
Checks: joint box, wrist pitch, cuRobo spheres arm-body / arm-arm, HAND-HAND mesh clearance >= 4 cm (Dex1 base +
fingers), hand/links vs desk, package finger meshes vs the plate model (package _hand_vs_plate rule), neighbours.
"""
from __future__ import annotations

import math
import os
import sys
import time

import numpy as np
from scipy.optimize import least_squares

from . import grasp_plan as GP           # noqa: E402  (puts the hexashell tree on sys.path)
from .. import kinematics as nik          # noqa: E402  (was tools/r1ctl/nik.py: tcp, bounds, rot_err)

# The original nik.py used the hexashell FK module itself (isaac.r1_grasp) as its model G, so its bounds() saw the
# joint box that grasp_plan.ik_box tightens temporarily. Keep that: in the planner process nik works on that object.
nik.G = GP.G
from isaac import tc_handgeo as HG        # noqa: E402
from isaac import tc_plate_skill as K     # noqa: E402

SIDES = GP.SIDES
MIRROR = np.array([1, -1, -1, 1, -1, 1, -1], float)
TEACH_LEFT = np.array([0.038, 0.735, -0.028, -0.108, -0.053, -0.287, -0.173])
TEACH = {"left": TEACH_LEFT, "right": TEACH_LEFT * MIRROR}
W_TEACH = np.array([2.0, 1.5, 0.35, 1.2, 0.4, 0.15, 0.15])   # shoulder pitch/roll held, yaw/elbow/wrists adjust
LAM = 0.04
GP.HAND_HAND_CLEAR = 0.04          # operator requirement: >= 4 cm between the two gripper hulls (mesh samples)
GP.WRIST_PITCH_MAX = float(nik.WP_LIM)   # validation follows nik.py / r1ctl: measured mechanical +-0.79 -> 0.72 (11-11)

DESK_FLOOR_H = 0.880
LIFT_H_MAX = 830.0                 # 840 = UPPER alarm
PSIS = (60, 75, 45, 30)            # jaw heading from the radial direction toward +x (taught approach ~ psi 67)
PHIS = (15, 25, 35)                # approach pitch below horizontal
GAPS = (0.022, 0.018, 0.026)       # open tip gap (package)
INSERTS = (0.008, 0.011)
OUT_D, ABOVE_DZ, LIFT_DZ = 0.04, 0.05, 0.03

PLATES = {"pink": (0.100, 0.0275), "blue": (0.1125, 0.030), "purple": (0.0975, 0.025)}


def desk_z_of(h):
    return 1.125 - 2.0 * GP.lift_units_to_m(h)


def h_of_desk_z(z):
    return GP.lift_m_to_units((1.125 - z) / 2.0)


# ------------------------------------------------------------------------------------------------ IK (nik residual)
def tcp(side, q):
    return nik.tcp(side, np.asarray(q, float))


def ik(side, p, R, seed, lam=LAM):
    lo, hi = nik.bounds(side)
    nice = TEACH[side]

    def res(q):
        P, Rq = nik.tcp(side, q)
        return np.r_[(P - p) * 10.0, (Rq - R).ravel() * 0.8, lam * W_TEACH * (q - nice)]
    r = least_squares(res, np.clip(np.asarray(seed, float), lo + 1e-6, hi - 1e-6), bounds=(lo, hi), xtol=1e-9, ftol=1e-12, max_nfev=400)
    P, Rq = nik.tcp(side, r.x)
    return r.x, float(np.linalg.norm(P - p)), nik.rot_err(R, Rq), float(np.sum((W_TEACH * (r.x - nice)) ** 2))


def solve(side, p, R):
    best = None
    for seed in (TEACH[side], TEACH[side] + [0, 0, 0, 0.4, 0, 0, 0], TEACH[side] + [0, 0, 0, -0.4, 0, 0, 0]):
        q, pe, ae, ug = ik(side, p, R, seed)
        key = (pe > 0.003 or ae > 1.5, ug)
        if best is None or key < best[0]:
            best = (key, q, pe, ae, ug)
    _, q, pe, ae, ug = best
    return {"q": q, "pos_err": pe, "rot_err": ae, "ugliness": ug, "ok": pe <= 0.003 and ae <= 1.5}


def track(side, p, R, q_prev):
    q, pe, ae, _ = ik(side, p, R, q_prev)
    return q, pe, ae


# ------------------------------------------------------------------------------------------------ lip geometry
BETAS = (0.0,)


def lip_candidates(side, pm, c_xy, z_top, desk, neighbours=None, betas=None):
    """Package plan_lip_pinch tool poses (beta 0, x_shift 0) whose OPEN hand passes the package's own check at the
    out and in poses (_hand_vs_plate: <= 2 samples in the plate, none below the top), plus above clear of the plate,
    desk and neighbours. Order: PSIS x PHIS x GAPS x INSERTS x cs."""
    sy = 1 if side == "left" else -1
    out = []
    for beta, psi in [(b_, p_) for b_ in (betas or BETAS) for p_ in PSIS]:
        for phi in PHIS:
            for gap in GAPS:
                fq = (gap + 0.002) / 2
                for ins in INSERTS:
                    rp = pm.R - ins
                    z_mid = 0.5 * (float(pm.z_lo(rp)) + float(pm.z_hi(rp)))
                    if beta == 0.0:
                        hdir = np.array([math.sin(math.radians(psi)), -sy * math.cos(math.radians(psi))])
                        p_in = np.array([c_xy[0], c_xy[1] + sy * rp, z_top + z_mid])
                    else:            # package plan_lip_pinch beta branch: pinch diameter turned by beta
                        b_ = math.radians(beta)
                        p_in = np.array([c_xy[0] + sy * rp * math.sin(b_), c_xy[1] + sy * rp * math.cos(b_), z_top + z_mid])
                        th_in = math.atan2(c_xy[1] - p_in[1], c_xy[0] - p_in[0])
                        th_h = th_in - math.copysign(min(math.radians(psi), abs(th_in)), th_in)
                        hdir = np.array([math.cos(th_h), math.sin(th_h)])
                    a = np.r_[hdir * math.cos(math.radians(phi)), -math.sin(math.radians(phi))]
                    for cs in (1, -1):
                        Rt = HG.R_from(a, (0.0, 0.0, cs))
                        p_out = p_in - a * OUT_D
                        ok = True
                        for p, tol in ((p_in, 2), (p_out, 2), (p_out + [0, 0, ABOVE_DZ], 0)):
                            P = HG.hand_at(side, round(fq, 6), Rt, p)
                            if _inside(P, pm, c_xy, z_top) > tol:
                                ok = False
                                break
                            over = desk.over(P)
                            if over.any() and P[over, 2].min() < desk.z + 0.0005:
                                ok = False
                                break
                            if neighbours and _neigh(P, neighbours, z_top):
                                ok = False
                                break
                        if ok:      # closed on the lip: the upper finger's carriage descends with it - keep it over the desk
                            P = HG.hand_at(side, round(GP.FQ_HELD, 6), Rt, p_in)
                            over = desk.over(P)
                            ok = not (over.any() and P[over, 2].min() < desk.z + GP.DESK_HAND_CLEAR_NEAR)
                        if ok:
                            out.append({"beta": beta, "psi": psi, "phi": phi, "gap": gap, "fq": fq, "insert": ins, "cs": cs, "R": Rt, "a": a,
                                        "p_in": p_in, "p_out": p_out, "p_above": p_out + [0, 0, ABOVE_DZ]})
    return out


def _inside(P, pm, c_xy, z_top):
    """Package _hand_vs_plate rule (samples inside the plate body) + the FOOT: if pm.base_r is set, everything under
    the plate inside the foot radius is solid (the lower finger may only use the overhang R - base_r)."""
    r = np.linalg.norm(P[:, :2] - np.asarray(c_xy[:2]), axis=1)
    z = P[:, 2] - z_top
    n = int(((r < pm.R) & (z > pm.z_lo(r) + 0.0005) & (z < pm.z_hi(r) - 0.0005)).sum())
    br = getattr(pm, "base_r", None)
    if br:
        n += int(((r < br) & (z < pm.z_hi(r) - 0.0005)).sum())
    return n


def _neigh(P, neighbours, z_top, margin=0.005):
    return any(((np.hypot(P[:, 0] - ox, P[:, 1] - oy) < oR + margin) & (P[:, 2] - z_top < orim + margin)).any()
               for (ox, oy, oR, orim) in neighbours)


def _hh_ok(P, Q, clear):
    from scipy.spatial import cKDTree
    return float(cKDTree(Q[::4]).query(P[::4])[0].min()) >= clear


def side_solutions(side, pm, c_xy, z_top, desk, neighbours=None, mirror_y=None, max_ik=24, betas=None, beta_only=None):
    """IK-solved lip pinches (in-pose solved from the taught posture, out / above tracked from it), most natural first."""
    sols, n, seen = [], 0, set()
    for c in lip_candidates(side, pm, c_xy, z_top, desk, neighbours, betas=[beta_only] if beta_only is not None else betas):
        key = (c["beta"], c["psi"], c["phi"], c["cs"])      # one geometry variant (gap / insert) per orientation
        if key in seen:
            continue
        seen.add(key)
        if mirror_y is not None:
            Ps = [HG.hand_at(side, round(c["fq"], 6), c["R"], p) for p in (c["p_in"], c["p_out"])]
            if not all(_hh_ok(P, P * [1, -1, 1] + [0, 2 * mirror_y, 0], GP.HAND_HAND_CLEAR + 0.005) for P in Ps):
                continue
        if n >= max_ik:
            break
        n += 1
        r = solve(side, c["p_in"], c["R"])
        if not r["ok"]:
            continue
        q_out, pe1, ae1 = track(side, c["p_out"], c["R"], r["q"])
        q_ab, pe2, ae2 = track(side, c["p_above"], c["R"], q_out)
        q_l, pe3, ae3 = track(side, c["p_in"] + [0, 0, LIFT_DZ], c["R"], r["q"])
        if max(pe1, pe2, pe3) > 0.003 or max(ae1, ae2, ae3) > 1.5:
            continue
        sols.append(dict(c, q_in=r["q"], q_out=q_out, q_above=q_ab, q_lift=q_l, ugliness=r["ugliness"]))
    return sorted(sols, key=lambda s: s["ugliness"])


# ------------------------------------------------------------------------------------------------ plan
def plan_pick_lip(plate_xy, radius, rim_h, z_top, edge_x=None, neighbours=None, well_h=None, desk=None, betas=None):
    """Lip-pinch pick sequence at a GIVEN dock (plate centre plate_xy, desk top z_top, both manip frame). Returns dict
    ok, why, waypoints, validation, grasp, grip."""
    pm = K.PlateModel(radius, rim_h, well_h)
    c_xy = np.asarray(plate_xy, float)[:2]
    if edge_x is None:
        edge_x = float(c_xy[0] - pm.R - 0.03)
    desk = GP.Desk(z_top, edge_x) if desk is None else desk
    symmetric = abs(c_xy[1]) < 1e-4 and not neighbours and abs(desk.n[1]) < 1e-9 and not any(betas or ())
    rights = side_solutions("right", pm, c_xy, z_top, desk, neighbours, mirror_y=c_xy[1] if symmetric else None, betas=betas)
    if not rights:
        return {"ok": False, "why": "no reachable / clear right lip pinch"}
    last = {"ok": False, "why": "no pair passes validation"}
    for r in rights[:4]:
        if symmetric:
            l = dict(r, **{k: r[k] * MIRROR for k in ("q_in", "q_out", "q_above", "q_lift")})
            pairs = [l]
        else:
            pairs = side_solutions("left", pm, c_xy, z_top, desk, neighbours, beta_only=r["beta"])[:3]   # same diameter
        for l in pairs:
            out = _sequence({"left": l, "right": r}, pm, c_xy, z_top, desk, neighbours)
            if out["ok"]:
                return out
            last = out
    return last


def ready_pose(desk, clear=0.04):
    """q_teach with the elbow flexed by alpha (forearm raised) until every hand point / link over the desk is >= clear
    (hands) / 0.03 (links) above it. alpha = 0 when the taught posture already clears."""
    for alpha in np.arange(0.0, 0.81, 0.05):
        qL = TEACH_LEFT.copy()
        qL[3] -= alpha
        lo, hi = nik.bounds("left")
        if qL[3] < lo[3]:
            break
        p = GP.Pose(qL, qL * MIRROR, 0.012)
        ok = GP.self_clearance(None, None, pose=p)["min"] >= GP.SELF_CLEAR
        for s in SIDES:
            h, l = GP.hand_desk(s, None, 0.012, desk, pose=p)
            ok = ok and h >= clear and l >= GP.DESK_LINK_CLEAR
        if ok:
            return {"left": qL, "right": qL * MIRROR}, round(float(alpha), 2)
    return None, None


def _sequence(sol, pm, c_xy, z_top, desk, neighbours):
    fq = max(sol[s]["fq"] for s in SIDES)
    g_open, g_closed = GP.grip_robot(fq), GP.GRIP_ROBOT_CLOSED
    Q = {k: {s: np.asarray(sol[s][k], float) for s in SIDES} for k in ("q_in", "q_out", "q_above", "q_lift")}
    T_P0 = np.eye(4)
    T_P0[:3, 3] = [c_xy[0], c_xy[1], z_top]
    ctx = {"fq": fq, "desk": desk, "pm": pm, "rel0": GP.rel_pose(Q["q_in"]["left"], Q["q_in"]["right"]),
           "G_left": np.linalg.inv(GP.tool_T("left", Q["q_in"]["left"])), "T_plate_rigid": T_P0, "T_plate_pred": T_P0,
           "neighbours": neighbours}
    plate = (pm, c_xy, z_top)
    W = GP._wp
    w = []
    q_ready, alpha = ready_pose(desk)
    if q_ready is None:
        return {"ok": False, "why": "taught-family ready pose cannot clear the desk"}
    w.append(W("ready", q_ready, g_open, "pre", note=f"taught posture, forearms raised {alpha:.2f} rad (elbow) to clear the desk; jaws opening"))
    w.append(W("above", Q["q_above"], g_open, "above", note="5 cm above the pre-grasp"))
    w.append(W("pre", Q["q_out"], g_open, "near", note="pre-grasp: jaws open beside the rim, 4 cm out along the approach"))
    w[-1]["speed"] = "out"
    w.append(W("insert", Q["q_in"], g_open, "contact", settle=0.5, note="lower finger under the lip, upper over it"))
    w[-1]["speed"] = "in"
    w.append(W("close", Q["q_in"], g_closed, "contact", T=1.5, settle=1.5, note="close (0.50): contact stops the jaws"))
    w[-1]["held"] = True
    w.append(W("lift3", Q["q_lift"], g_closed, "lift_low", settle=2.0, note="plate 3 cm up; hold, check the grip"))
    w[-1]["held"], w[-1]["speed"] = True, "lift"
    w.append(W("lower", Q["q_in"], g_closed, "touch", settle=1.0, note="back: set the plate down"))
    w[-1]["held"], w[-1]["speed"] = True, "touch"
    w.append(W("open", Q["q_in"], g_open, "contact", T=1.5, settle=1.0, note="open to the pinch gap"))
    w.append(W("retreat", Q["q_out"], g_open, "near", note="back out along the approach"))
    w[-1]["speed"] = "back"
    w.append(W("up", Q["q_above"], g_open, "above"))
    w.append(W("ready_end", q_ready, g_closed, "pre", note="ready (taught family)"))
    for x in w:
        if x["name"] not in ("close", "lift3", "lower"):
            x["plate_on"] = plate
    w = GP.finalize(w)
    v = GP.validate(w, ctx)
    errs = list(v["errors"])
    # plate body + foot (open phases) and neighbours (all phases) on every waypoint and joint-line sample
    if True:
        for i in range(len(w) - 1):
            a, b = w[i], w[i + 1]
            k = max(2, int(math.ceil(max(float(np.abs(b[s] - a[s]).max()) for s in SIDES) / 0.03)))
            held = a.get("held") and b.get("held")
            for j in range(k + 1):
                f = j / k
                p = GP.Pose(a["left"] + f * (b["left"] - a["left"]), a["right"] + f * (b["right"] - a["right"]), GP.FQ_HELD if held else fq)
                for s in SIDES:
                    if neighbours and _neigh(p.hand[s], neighbours, z_top):
                        errs.append(f"{a['name']}->{b['name']}@{f:.2f}: {s} hand hits a neighbour plate")
                    if not held and b.get("plate_on") is not None and a.get("plate_on") is not None:
                        n_in = _inside(p.hand[s], pm, c_xy, z_top)
                        if n_in > (2 if b["kind"] in ("near", "contact") or a["kind"] in ("near", "contact") else 0):
                            errs.append(f"{a['name']}->{b['name']}@{f:.2f}: {s} hand in the plate / foot ({n_in})")
    v["errors"], v["ok"] = errs[:30], not errs
    sc = GP.self_clearance(Q["q_in"]["left"], Q["q_in"]["right"], fq)
    dev = {k: {s: np.round(Q[k][s] - TEACH[s], 3).tolist() for s in SIDES} for k in ("q_in",)}
    grasp = {s: {k: sol[s][k] for k in ("beta", "psi", "phi", "gap", "insert", "cs")} for s in SIDES}
    for s in SIDES:
        grasp[s]["ugliness"] = round(sol[s]["ugliness"], 3)
        grasp[s]["tcp_in"] = np.round(tcp(s, Q["q_in"][s])[0], 4).tolist()
    return {"ok": v["ok"], "why": None if v["ok"] else "validation", "waypoints": GP.to_json(w), "_wps": w, "validation": v,
            "grasp": grasp, "deviation_from_teach_at_insert": dev, "self_clearance_at_insert": {k: round(x, 4) for k, x in sc.items()},
            "grip": {"open_robot": g_open, "closed_robot": g_closed, "finger_q_open": round(fq, 4), "open_gap_mm": round(1000 * (2 * fq - 0.002), 1)}}


def choose_dock(radius, rim_h, plate_edge_gap=0.03, xs=(0.395, 0.37, 0.42, 0.44), zs=None, neighbours_fn=None, log=print):
    """Search (plate centre x, desk manip z) for the most natural VALID pick: z over the lift range near the taught hand
    height, x over the reachable band, base front never closer than EDGE_MIN to the desk edge. Returns (best plan, table)."""
    zs = zs or [round(z, 3) for z in np.arange(0.50, 0.651, 0.025)]
    table, best = [], None
    for x in xs:
        edge = x - radius - plate_edge_gap
        if edge < GP.EDGE_MIN - 1e-9:
            table.append({"x": x, "why": f"desk edge {edge:.3f} < EDGE_MIN"})
            continue
        for z in zs:
            t0 = time.time()
            neigh = neighbours_fn((x, 0.0)) if neighbours_fn else None
            r = plan_pick_lip((x, 0.0), radius, rim_h, z, edge_x=edge, neighbours=neigh)
            ug = sum(r["grasp"][s]["ugliness"] for s in SIDES) if r["ok"] else None
            row = {"x": x, "z_top": z, "h": round(h_of_desk_z(z)), "ok": r["ok"], "ugliness": None if ug is None else round(ug, 3),
                   "why": r.get("why"), "err": (r.get("validation") or {}).get("errors", [])[:2], "s": round(time.time() - t0, 1)}
            table.append(row)
            if log:
                log(row)
            if r["ok"] and (best is None or ug < best[0]):
                best = (ug, x, z, r)
    return best, table
