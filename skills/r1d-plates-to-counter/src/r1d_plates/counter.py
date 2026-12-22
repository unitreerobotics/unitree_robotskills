"""counter - the held plate from the pick table to the kitchen counter BEHIND the robot: carry plan, fine adjustment at
the counter and set-down, in STAGES with a STOP (head / wrist snapshots) after each (was kitchen.py).

  python -m r1d_plates.counter plan  --target counter --spot D,Y [--pick-edge E]   holding the plate (stages grasp runs it)
  python -m r1d_plates.counter place --target counter   at the counter (phase "hover", written by stages carry / leg / side):
                                       lower in 5 mm steps until contact, open, hands out level, back off 15 cm, arms to INIT
                                       (without a hover phase: first drive to the standoff and hover, STOP; call again)
  python -m r1d_plates.counter shift --by=DX,DY    move the held plate with both hands (m, torso frame, <= 0.06 each)
  python -m r1d_plates.counter waist --to=RAD      turn the waist (rad, + = left), re-declare the table to the guard
  python -m r1d_plates.counter status
  --dry: print the actions + predicted numbers, never move or save; --dry --offline: no controller at all (joints from
  the pick plan's lift waypoint, --lift, --pick-edge) for testing off the robot.
On the robot r1.sh runs these through bin/kitchen.py (same verbs; the dashboard stop button finds it by that name).
The carry itself (back off, 90 + 90 turn, square up, first leg) is stages.py carry; this module only plans it.
Frames: manip (torso) x ahead, y left; the base turns about its centre TC = (BASE_CX, 0). Sink / spot = (depth behind
the counter front edge, y as seen FACING THE COUNTER, left +).
  sweep R  = max |p_xy - TC| + r over guard.arm_points (both arms, FK of the held joints), the plate disc (centre =
             mid of the two TCPs) and the base corners, + TURN_WANDER;  Ep + Ec = gap (pick / counter edge from TC)
  back-off b = (Ec - Ep) / 2;  clearance = Ep + b - R - DRIVE_ERR = Ec - b - R - DRIVE_ERR (- sidestep skew); >= CLEAR_MIN
  lift h(z) = h_grasp + 1000 (z - hold_dz), z = plate bottom above the PICK top (hold_dz: held pose above the insert)
"""
import argparse
import json
import math
import os
import time

import numpy as np

from . import guard as GD
from . import kinematics as nik
from . import paths
from .events import ev, ev_flush

STATE, SP_STATE = paths.KITCHEN_STATE, paths.SIDEPICK_STATE
# ---- site, operator tape 2026-11-12 (all CLI-overridable; config/site.example.json) ----
_S = paths.SITE
PICK_H, COUNTER_H, TABLE_GAP = float(_S["pick_table_h"]), float(_S["counter_h"]), float(_S["table_gap"])   # 0.755, 0.855, 1.60 m; gap = pick front edge -> counter front edge
PICK_EDGE_TAPE = float(_S["pick_edge_tape"])  # 0.567: pick edge ahead of the BASE CENTRE (tape) - only used when desk.json is unavailable
RIM_H, BASKET_DEPTH = float(_S["basket_rim_h"]), float(_S["basket_depth"])      # 0.15, 0.12: basket rim above the counter (unknown); rim -> inside floor [VERIFY]
BASKET_IN = tuple(float(v) for v in _S["basket_inner"])     # (0.18, 0.38): inside (along robot x, along y) = 0.20 x 0.40 outside - 1 cm walls [VERIFY]
SINK, SPOT = tuple(float(v) for v in _S["sink_spot"]), tuple(float(v) for v in _S["counter_spot_default"])  # (0.28, 0.0), (0.15, 0.30) [VERIFY]
# ---- robot ----
BASE_HALF = 0.25                      # base = 0.50 m square
BASE_CX = GD.BASE_FRONT - BASE_HALF   # turn centre in manip x (guard: base front at 0.227 -> centre at -0.023)
PLATE_R, HAND_BELOW = 0.10, 0.005     # plate radius floor; lowest finger under the plate bottom (handcal: +3 mm)
CLEAR_MIN, DRIVE_ERR, TURN_WANDER = 0.08, 0.04, 0.03    # min clearance; drive coast/odometry; turn-centre drift
CARRY_DZ, RIM_CLEAR, APPROACH_DZ = 0.06, 0.03, 0.03     # plate bottom over the counter (carry) / rim / pre-descent
STEP_DZ, DESCENT_MAX, FIT_MARGIN = 0.005, 0.045, 0.01   # arm descent step / max total; basket fit margin
GAP_STAND = GD.BASE_GAP_MIN + GD.COAST + 0.01            # min base-front-to-counter gap at the standoff
LIFT_MIN, LIFT_MAX = 60.0, 820.0
V_FAR, V_NEAR = 0.05, 0.03                               # m/s (true)
SPLIT = math.radians(85.0)    # guard.Desk.moved() is only valid while the table normal keeps n_x > 0 (< 90 deg); the plan's sidestep heading
DH_TOL = 0.03
LEG_SHORT, RETREAT, SIDE_MIN = 0.12, 0.15, 0.02
GRIP_OPEN, GRIP_REST = float(paths.ROBOT["grip_open_place"]), float(paths.ROBOT["grip_rest"])   # 1.817, 0.5


def say(phase, title, detail="", level="info", image=None):
    print(f"[{phase}] {title} {detail}", flush=True)
    ev(phase, title, detail, level, image=image)


def jload(p):
    return json.load(open(p)) if p and os.path.exists(p) else {}


def checkpoint(title, detail, level, image, tag):
    say("检查点", title, detail, level, image=image)
    ev_flush(2)
    print(tag, flush=True)


def SP():
    from . import grasp as sidepick  # noqa: PLC0415  (lazy: it reads config / state files at import; never needed in --dry)
    return sidepick


class Act:
    """every motion through guard.Safe; with --dry the same sequence is printed instead."""

    def __init__(self, S, dry):
        self.S, self.dry, self.c = S, dry, (S.c if S else None)

    def d(self, s):
        print(f"    [dry] {s}", flush=True)

    def snaps(self):
        return None if self.dry else SP().snaps()

    def lift(self, h, why=""):
        h = float(np.clip(h, LIFT_MIN, LIFT_MAX))
        say("升降", f"升降 → {h:.0f}", why, "act")
        return self.d(f"S.lift({h:.0f}, rate=15)") if self.dry else self.S.lift(h, rate=15, clear=0.0)

    def drive(self, m, why=""):
        v = V_FAR if abs(m) > 0.15 else V_NEAR
        say("底盘", f"直行 {m:+.3f} m", why, "act")
        return self.d(f"S.drive({m:+.3f}, v={v})") if self.dry else (self.S.drive(m, v=v), time.sleep(1.0))

    def move(self, why="", **kw):
        _ = why and say("动作", why, "", "act")
        if self.dry:
            return self.d("S.move(" + ", ".join(f"{k}={np.round(np.asarray(v, float), 3).tolist()}" for k, v in kw.items()) + ")")
        return self.S.move(**kw)

    def desk(self, h, e, yaw=0.0, margin=0.02, src=""):
        return (self.d(f"guard.set_desk(h={h:.3f}, edge_x={e:.3f}, yaw={yaw:+.3f}, margin={margin:.3f})  # {src}") if self.dry
                else GD.set_desk(self.c, h, e, yaw, margin, src="kitchen: " + src))

    def observe(self, h, pred, why, fatal=True):
        """edge (x, yaw) + perception height of the table AHEAD (desk fields are only valid looking ahead)."""
        self.move(T=1.5, head=[0.30, 0.0])
        if self.dry:
            self.d(f"guard.observe(desk_h={h:.3f}) -> predicted edge {pred:.3f}")
            return pred, 0.0, None
        time.sleep(2.0)
        ob = GD.observe(self.c, h, seconds=9.0, emax=1.6)
        hs = [d["desk"].get("height_above_floor_measured") for d in GD.fresh_results(4.0) if d.get("desk")]
        hm = float(np.median([x for x in hs if x is not None])) if any(x is not None for x in hs) else None
        if ob is None:                             # desk.json keeps the last model (dead-reckoned, growing margin)
            say("感知", f"{why}：桌沿没测到，用推算值 {pred:.3f}", "保护模型保持上次测量（航迹推算）", "warn" if not fatal else "error",
                image=self.snaps())
            if fatal:
                ev_flush(2); raise SystemExit(f"{why}: no edge")
            return pred, 0.0, None
        say("感知", f"{why}：桌沿 {ob[0]:.3f} m（斜 {math.degrees(ob[1]):+.1f}°，{ob[2]} 帧）",
            f"预测 {pred:.3f}，差 {ob[0] - pred:+.3f}；桌高(感知) {hm}", "plan", image=self.snaps())
        return ob[0], ob[1], hm


def held(a, c):
    """held joints, lift now, the pick plan and the per-side nudge dz (live, or the plan's lift waypoint offline)."""
    sp = jload(SP_STATE)
    plan = jload(a.pick_plan or sp.get("plan"))
    if not plan:
        raise SystemExit("no pick plan: run stages dock / grasp go first, or pass --pick-plan")
    W = {w["name"]: w for w in plan["waypoints"]}
    if c is None:
        w = W[[n for n in W if n.startswith("lift")][-1]]
        return np.array(w["left"]), np.array(w["right"]), float(a.lift), plan, {"left": 0.0, "right": 0.0}
    s = c.state()
    nz = {sd: float(sp.get("nudge", {}).get(sd, [0, 0, 0])[2]) for sd in ("left", "right")}
    return np.array(s["q"]["left"]), np.array(s["q"]["right"]), float(s["height"]), plan, nz


def geometry(qL, qR, plan, nz):
    """sweep radii about TC, plate centre / radius, held-above-insert dz, hand spheres (torso frame, waist 0)."""
    W, TC = {w["name"]: w for w in plan["waypoints"]}, np.array([BASE_CX, 0.0])
    P, r_arm, hand = {}, 0.0, []
    for sd, q in (("left", qL), ("right", qR)):
        P[sd] = nik.tcp(sd, q)[0]
        pts, ih = GD.arm_points(sd, q)
        r_arm = max(r_arm, float(np.max(np.linalg.norm(pts[:, :2] - TC, axis=1) + pts[:, 3])))
        hand.append(pts[ih:])
    c = 0.5 * (P["left"][:2] + P["right"][:2])
    Rp = max(PLATE_R, float(plan["plate"].get("R", 0.0)), 0.5 * float(np.linalg.norm(P["left"][:2] - P["right"][:2])))
    r_plate, r_base = float(np.linalg.norm(c - TC)) + Rp, math.hypot(BASE_HALF, BASE_HALF)
    z_ins = {sd: float(nik.tcp(sd, np.array(W["insert"][sd]))[0][2]) for sd in P}
    hold_dz = float(np.mean([P[sd][2] - z_ins[sd] - nz[sd] for sd in P]))
    zb = float(np.mean([P[sd][2] for sd in P]) - np.mean(list(z_ins.values()))) + float(plan["lift"]["z_top_manip"])
    return dict(c=c, Rp=Rp, r_arm=r_arm, r_plate=r_plate, r_base=r_base, R=max(r_arm, r_plate, r_base) + TURN_WANDER,
                hold_dz=hold_dz, zb=zb, hand=np.vstack(hand), h_grasp=float(plan["lift"]["height"]))


def basket_fit(g, inner, depth):
    """margins (x, y) inside the basket for the plate + every hand sphere that goes below the rim (>= 0: fits)."""
    H = g["hand"]
    low = H[H[:, 2] - H[:, 3] < g["zb"] + depth + RIM_CLEAR]
    ex = max([g["Rp"]] + (np.abs(low[:, 0] - g["c"][0]) + low[:, 3]).tolist())
    ey = max([g["Rp"]] + (np.abs(low[:, 1] - g["c"][1]) + low[:, 3]).tolist())
    return inner[0] / 2 - FIT_MARGIN - ex, inner[1] / 2 - FIT_MARGIN - ey


def compute(g, ks, a):
    Ep = ks["pick_edge"] - BASE_CX
    Ec, R = ks["gap"] - Ep, g["R"]
    b = max(0.0, 0.5 * (Ec - Ep))
    dh = ks["counter_h"] - ks["pick_h"] if a.dh is None else a.dh
    sgn = a.turn_dir

    def lift_for(z):
        return g["h_grasp"] + 1000.0 * (z - g["hold_dz"])
    P = dict(R=R, r_arm=g["r_arm"], r_plate=g["r_plate"], r_base=g["r_base"], plate_c=g["c"].tolist(), Rp=g["Rp"],
             Ep=Ep, Ec=Ec, back=b, clr_pick=Ep + b - R - DRIVE_ERR, clr_counter=Ec - b - R - DRIVE_ERR, dh=dh,
             hold_dz=g["hold_dz"], h_grasp=g["h_grasp"], h_now=g["h_now"], h_carry=lift_for(dh + CARRY_DZ),
             turn=sgn * math.pi, edge_after_turn=Ec - b + BASE_CX, why=[], targets={})
    if min(P["clr_pick"], P["clr_counter"]) < CLEAR_MIN:
        P["why"].append(f"turn clearance {min(P['clr_pick'], P['clr_counter']) * 100:.1f} cm < {CLEAR_MIN * 100:.0f} cm")
    if not LIFT_MIN <= P["h_carry"] <= LIFT_MAX:
        P["why"].append(f"carry lift {P['h_carry']:.0f} out of range")
    if g["c"][0] - g["Rp"] < ks["pick_edge"] - 0.005:
        P["warn"] = (f"plate near rim x {g['c'][0] - g['Rp']:.3f} lies IN FRONT of the pick edge {ks['pick_edge']:.3f} "
                     "(tape edge vs plate position contradict) - use the measured edge (desk.json)")
    fx, fy = basket_fit(g, a.basket_in, a.basket_depth)
    for name, (depth, y), surf in (("basket", a.sink, dh + a.rim - a.basket_depth), ("counter", a.spot, dh)):
        dy = y - g["c"][1]                                 # lateral offset of the target from the held plate
        side = -sgn * dy / math.sin(SPLIT) if abs(dy) > SIDE_MIN else 0.0      # drive at the 85 deg heading
        T = dict(depth=depth, y=y, side=side, e_stand=g["c"][0] - depth, why=[],
                 clr=min(P["clr_pick"], P["clr_counter"]) - 2 * abs(side) * math.cos(SPLIT),
                 h_pre=lift_for(surf + APPROACH_DZ), h_touch=lift_for(surf), surface_floor_h=ks["pick_h"] + surf,
                 h_hover=lift_for(dh + a.rim + RIM_CLEAR + HAND_BELOW) if name == "basket" else P["h_carry"])
        T["base_gap"] = T["e_stand"] - GD.BASE_FRONT
        T["edge_seen"] = P["edge_after_turn"] + side * math.cos(SPLIT)    # the sidestep also moves along x by cos 85
        T["drive"] = T["edge_seen"] - T["e_stand"]
        if T["base_gap"] < GAP_STAND:
            T["why"].append(f"{depth:.2f} m deep: base front {T['base_gap'] * 100:.1f} cm from the counter "
                            f"(need {GAP_STAND * 100:.1f}; max depth {g['c'][0] - GD.BASE_FRONT - GAP_STAND:.3f})")
        if T["clr"] < CLEAR_MIN:
            T["why"].append(f"sidestep {side:+.2f} m skews the turn: clearance {T['clr'] * 100:.1f} cm")
        if not (LIFT_MIN <= T["h_hover"] <= LIFT_MAX and LIFT_MIN <= T["h_pre"] <= LIFT_MAX):
            T["why"].append(f"lift {T['h_hover']:.0f}/{T['h_pre']:.0f} out of {LIFT_MIN:.0f}..{LIFT_MAX:.0f}")
        if name == "basket":
            T["fit_x"], T["fit_y"] = fx, fy
            if min(fx, fy) < 0:
                T["why"].append(f"plate+fingers do not fit inside {a.basket_in[0]:.2f}x{a.basket_in[1]:.2f} "
                                f"(margin x {fx * 100:+.1f} cm, y {fy * 100:+.1f} cm)")
        T["ok"] = not T["why"] and not P["why"]
        P["targets"][name] = T
    P["ok"] = not P["why"]
    return P


def table(P):
    f = lambda *v: " / ".join(x if isinstance(x, str) else f"{x:.3f}" for x in v)  # noqa: E731
    rows = [("sweep R  (arms / plate / base)", f(P["R"]), f"{f(P['r_arm'], P['r_plate'], P['r_base'])} m, +{TURN_WANDER} wander"),
            ("plate centre (manip) / radius", str(np.round(P["plate_c"], 3).tolist()), f"{P['Rp']:.3f} m"),
            ("pick / counter edge from the turn centre", f(P["Ep"], P["Ec"]), "m"), ("back off before the turn", f(P["back"]), "m"),
            ("turn clearance pick / counter (cm)", f"{P['clr_pick'] * 100:.1f} / {P['clr_counter'] * 100:.1f}",
             f"min {CLEAR_MIN * 100:.0f}, incl. {DRIVE_ERR * 100:.0f} cm drive error"),
            ("turn (guarded segments 85 + 95)", f"{math.degrees(P['turn']):+.0f} deg", ""),
            ("counter edge ahead after the turn", f(P["edge_after_turn"]), "m manip x, no sidestep"),
            ("counter - pick / held above insert (cm)", f"{P['dh'] * 100:+.1f} / {P['hold_dz'] * 100:+.1f}", ""),
            ("lift grasp / now / carry", f"{P['h_grasp']:.0f} / {P['h_now']:.0f} / {P['h_carry']:.0f}", f"plate {CARRY_DZ * 100:.0f} cm over the counter")]
    for n, T in P["targets"].items():
        rows += [(f"[{n}] depth / y / sidestep at 85 deg", f(T["depth"], T["y"], T["side"]), f"m; clearance {T['clr'] * 100:.1f} cm"),
                 (f"[{n}] edge after turn / standoff / base gap", f(T["edge_seen"], T["e_stand"], T["base_gap"]), "m"),
                 (f"[{n}] drive to the standoff", f"{T['drive']:+.3f}", f"m, leg 1 stops {LEG_SHORT * 100:.0f} cm short"),
                 (f"[{n}] lift hover / pre / touch", f"{T['h_hover']:.0f} / {T['h_pre']:.0f} / {T['h_touch']:.0f}",
                  f"surface {T['surface_floor_h']:.3f} m above the floor")]
        if n == "basket":
            rows.append(("[basket] fit margin x / y (cm)", f"{T['fit_x'] * 100:+.1f} / {T['fit_y'] * 100:+.1f}", ""))
        rows.append((f"[{n}] verdict", "OK" if T["ok"] else "REFUSED", "; ".join(T["why"])))
    w = max(len(r[0]) for r in rows)
    for r in rows + [("REFUSED", x, "") for x in P["why"]] + ([("WARNING", P["warn"], "")] if P.get("warn") else []):
        print(f"  {r[0]:<{w}}  {r[1]:>20}  {r[2]}")


def shift_both(S, d, **kw):
    """both TCPs by d[side] (torso frame, orientation kept, sidepick.shift_q), one guarded move."""
    s = S.state()
    q = {sd: SP().shift_q(sd, s["q"][sd], d[sd], max_dq=0.4).tolist() for sd in ("left", "right")}
    return S.move(left=q["left"], right=q["right"], **kw)


def guard_snapshot(c):
    """(table as the guard sees it now, free space behind the base) - taken BEFORE a waist move; see guard_restore."""
    d = GD.load_desk(c)[0]
    j = json.load(open(GD.DESK_FILE)); rf, left = j.get("rear_free"), None
    if rf is not None:
        o0, od = np.array(j["rear_odom"], float), np.array(c.state()["odom"], float)
        back = -GD.K_REAL * float((od[:2] - o0[:2]) @ np.array([math.cos(o0[2]), math.sin(o0[2])]))
        left = float(rf) - max(0.0, back)
    return d, left


def guard_restore(c, snap, why):
    """AFTER a waist move. The heading comes from an IMU that sits ABOVE the waist (controller log 2026-11-14: waist
    +0.12 -> 0 changed the heading by -0.12, +0.155 -> 0 by -0.15; first noted 2026-11-12 in _site1111/after_place.sh),
    so the guard takes a waist turn for a base turn: its dead-reckoned table would be rotated and a backward drive
    refused ("heading changed"). The base has not moved: declare the same edge and the same space behind again."""
    d, left = snap
    GD.set_desk(c, d.h, d.e, d.yaw, margin=d.margin, src="kitchen: same edge after a waist move (" + why + ")")
    if left is not None:
        GD.set_rear(c, left, "same space behind after a waist move (" + why + ")")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["plan", "place", "shift", "waist", "status"])
    ap.add_argument("--stack", action="store_true", help="the plate goes ON TOP of plate(s) already at the spot: start the "
                    "contact descent --stack-dz higher (same lowest point as an empty counter)")
    ap.add_argument("--stack-dz", type=float, default=0.01, help="how much higher the plate seats than on the bare counter, m")
    ap.add_argument("--target", choices=["basket", "counter"], default="counter")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--offline", action="store_true")
    pair = lambda s: tuple(float(v) for v in s.split(","))  # noqa: E731
    for k, v, t in (("gap", None, float), ("counter-h", None, float), ("pick-h", None, float), ("pick-edge", None, float),
                    ("rim", RIM_H, float), ("basket-depth", BASKET_DEPTH, float), ("basket-in", BASKET_IN, pair),
                    ("sink", None, pair), ("spot", None, pair), ("dh", None, float), ("turn-dir", 1, int),
                    ("pick-plan", None, str), ("lift", 540.0, float), ("by", (0.0, 0.0), pair), ("to", None, float)):
        ap.add_argument("--" + k, type=t, default=v)
    a = ap.parse_args(argv)
    st, sp = jload(STATE), jload(SP_STATE)
    for k, v in (("gap", TABLE_GAP), ("counter_h", COUNTER_H), ("pick_h", PICK_H), ("sink", SINK), ("spot", SPOT)):
        if getattr(a, k) is None:                   # CLI > "site" in kitchen_state.json (old survey verb; reset by r1.sh start) > config
            setattr(a, k, (st.get("site") or {}).get(k, v))
    if a.offline and not a.dry:
        raise SystemExit("--offline only with --dry")
    S = None if a.offline else GD.Safe()
    c, X = (S.c if S else None), Act(S, a.dry)
    INIT = {k: jload(paths.POSES_FILE)[f"init_{k}"] for k in ("left", "right")}
    if a.dry:
        print(f"=== kitchen {a.cmd} {a.target} --dry{' --offline' if a.offline else ''}: nothing moves, nothing saved ===")

    def save():
        if not a.dry:
            json.dump(st, open(STATE, "w"), indent=1, default=float)

    def site():
        ks = dict(st.get("site") or {}, gap=a.gap, counter_h=a.counter_h, pick_h=a.pick_h)
        if a.pick_edge is not None:
            ks["pick_edge"] = a.pick_edge
        elif c is not None and os.path.exists(GD.DESK_FILE):        # current (dead-reckoned) edge beats the survey
            ks["pick_edge"] = GD.load_desk(c)[0].e
        ks.setdefault("pick_edge", PICK_EDGE_TAPE + BASE_CX)
        return ks

    def fresh_plan():
        qL, qR, h, plan, nz = held(a, c)
        g = geometry(qL, qR, plan, nz); g["h_now"] = h
        return compute(g, site(), a)

    if a.cmd == "status":
        return print(json.dumps({k: st.get(k) for k in ("site", "carry", "place")}, indent=1, default=str))
    if c is not None and not a.dry and not c.state()["active"]:
        raise SystemExit("r1ctl not engaged")

    if a.cmd == "shift":                       # counter shift --by=DX,DY   (m, torso frame: x ahead, y left)
        dx, dy = a.by
        if max(abs(dx), abs(dy)) > 0.06:
            raise SystemExit("shift: at most 6 cm per call")
        hg = sp.get("hold_grip") or {"left": GRIP_REST, "right": GRIP_REST}
        say("放置", f"双手带着盘子平移：横向 {dy * 1000:+.0f} mm（左为正），前后 {dx * 1000:+.0f} mm",
            "按头部画面对准下面的盘子 / 洗碗机中线", "act")
        if not a.dry:
            shift_both(S, {"left": [dx, dy, 0.0], "right": [dx, dy, 0.0]}, T=2.0, grip_left=hg["left"],
                       grip_right=hg["right"], clear=-0.06, tol=0.05)
            time.sleep(0.8)
        return checkpoint("平移完成", f"横向 {dy * 1000:+.0f} mm，前后 {dx * 1000:+.0f} mm", "warn",
                          None if a.dry else X.snaps(), "SHIFT DONE")

    if a.cmd == "waist":                       # counter waist --to=RAD   (rad, + = left, 0 = straight)
        # operator 2026-11-14: "放置的时候可以允许动腰部，这样能够活动的范围更大，记得下次的时候先回正就可以".
        # With the plate held: the plate swings about the waist axis (about 0.4-0.5 m away). Without: used to straighten.
        if a.to is None or abs(a.to) > 1.0:
            raise SystemExit("waist: --to=RAD, within +-1.0")
        holding, hg = bool(sp.get("holding")), sp.get("hold_grip") or {}
        say("放置" if holding else "动作", f"转腰 → {math.degrees(a.to):+.0f}°" + ("（端着盘子调落点）" if holding else ""),
            "转完按当时的读数重新声明台沿和身后空间", "act")
        w_end = a.to
        if not a.dry:
            w0, snap = float(c.state()["q"]["waist"][0]), guard_snapshot(c)
            S.move(T=max(2.0, abs(a.to - w0) / 0.15), waist=[float(a.to)], clear=-0.06 if holding else 0.0, tol=0.08,
                   **({"grip_left": hg["left"], "grip_right": hg["right"]} if (holding and hg) else {}))
            time.sleep(0.8)
            guard_restore(c, snap, f"{w0:+.2f} -> {a.to:+.2f}")
            w_end = float(c.state()["q"]["waist"][0])
        return checkpoint(f"腰已转到 {math.degrees(w_end):+.0f}°", "放完这只盘、夹下一只之前腰要回正（place 收尾时会自己回正）", "warn",
                          None if a.dry else X.snaps(), "WAIST DONE %+.3f" % w_end)

    if a.cmd == "plan":
        if not a.dry and not sp.get("holding"):
            raise SystemExit("plan uses the HELD grasp joints - not holding a plate")
        P = fresh_plan()
        table(P)
        st["plan"] = P; save()
        say("计划", "搬运计划" + ("可行" if P["ok"] else "被拒绝"),
            f"后退 {P['back']:.2f} m，转向余量 {min(P['clr_pick'], P['clr_counter']) * 100:.1f} cm", "ok" if P["ok"] else "error")
        ev_flush(2)
        raise SystemExit(0 if P["ok"] else "PLAN REFUSED")

    P = fresh_plan() if a.dry else st.get("plan")
    if not P:
        raise SystemExit("no kitchen plan - run plan first")
    T = P["targets"][a.target]
    if a.cmd == "place" and not T["ok"]:
        raise SystemExit(f"{a.target} refused by the plan: {'; '.join(T['why'] + P['why'])}")

    if a.cmd == "place":
        ca, pl = st.get("carry") or {}, st.get("place") or {}
        if not a.dry and ca.get("target") != a.target:
            raise SystemExit(f"carry was done for {ca.get('target')} (the sidestep depends on the target)")
        if not a.dry and ca.get("dh_meas") is not None and abs(ca["dh_meas"] - P["dh"]) > DH_TOL and a.dh is None:
            raise SystemExit(f"measured height difference {ca['dh_meas']:+.3f} vs plan {P['dh']:+.3f}: confirm with --dh")
        if a.dry or pl.get("phase") != "hover":
            X.lift(T["h_hover"], "盘底和手指高出篮筐沿 3 cm" if a.target == "basket" else "端盘高度")
            e = T["edge_seen"] if a.dry else GD.load_desk(c)[0].e
            legs = []
            for it in range(3):                    # long leg stops LEG_SHORT early (coast), re-measure, short leg(s)
                dd = e - T["e_stand"] - (LEG_SHORT if it == 0 else 0.0)
                if abs(dd) < 0.012:
                    break
                X.drive(dd, f"第 {it + 1} 段，目标桌沿 {T['e_stand']:.3f} m"); legs.append(dd)
                e, _, _ = X.observe(a.counter_h, e - dd, "柜台", fatal=it == 0)
            pl = dict(target=a.target, phase="hover", legs=legs, edge=e)
            st["place"] = pl; save()
            checkpoint(f"盘子已在{a.target}上方", f"桌沿 {e:.3f}（目标 {T['e_stand']:.3f}）；看腕部图确认后再运行一次 place",
                       "warn", X.snaps(), "HOVER - check the wrist images, then run place again")
            if not a.dry:
                return
        e = pl["edge"]
        if a.target == "basket":
            X.desk(min(a.counter_h, T["surface_floor_h"]), e, 0.0, 0.03, "basket floor (descent)")
        dz = float(np.clip(a.stack_dz, 0.0, 0.08)) if a.stack else 0.0
        X.lift(min(LIFT_MAX, T["h_pre"] + 1000.0 * dz), f"盘底到放置面上方 {APPROACH_DZ * 100:.0f} cm"
               + (f"，下面已有盘子再高 {dz * 100:.0f} cm" if dz else ""))
        # same number of steps as on the bare counter: the descent then ENDS dz higher (run 2: no contact was detected
        # for the first plate, so the hands must not be driven down to the counter level through the plate below)
        n, hg, touched = int(round(DESCENT_MAX / STEP_DZ)), sp.get("hold_grip") or {"left": 0.5, "right": 0.5}, False
        say("放置", f"双臂每步下降 {STEP_DZ * 1000:.0f} mm，最多 {n} 步", "接触监测（跟踪误差）判断落座", "act")
        if a.dry:
            X.d(f"<= {n} x S.move(both TCPs -{STEP_DZ * 1000:.0f} mm, clear=-0.06, tol=0.05); touch expected at step ~{APPROACH_DZ / STEP_DZ:.0f}")
        for k in range(0 if a.dry else n):
            try:
                shift_both(S, {"left": [0, 0, -STEP_DZ], "right": [0, 0, -STEP_DZ]}, T=0.6, grip_left=hg["left"],
                           grip_right=hg["right"], clear=-0.06, tol=0.05)
            except GD.GuardError as err:
                if "CONTACT" not in str(err):
                    raise
                touched = True; say("放置", f"第 {k + 1} 步接触，盘子落座", "", "ok"); break
        X.move("张开", T=1.5, grip_left=GRIP_OPEN, grip_right=GRIP_OPEN)
        if not a.dry:
            time.sleep(1.0); sp2 = jload(SP_STATE); sp2["holding"] = False; json.dump(sp2, open(SP_STATE, "w"), indent=1)
        if not a.dry:
            # 2026-11-13 purple fell off the counter: with the jaws-2.4 grasp the fingers reach 3-4 cm past the rim and the
            # lower finger is UNDER the plate; the plan's release (2.2 cm out WHILE rising 2 cm, then +5 cm) lifted the plate
            # on the lower fingers and threw it. First straight out along the hand-to-hand axis, level, until clear.
            say("放置", "双手先水平向外各退 6 cm（不抬高），手指完全离开盘子后再上抬", "", "act")
            for _ in range(6):
                shift_both(S, {"left": [0, 0.01, 0], "right": [0, -0.01, 0]}, T=0.5, clear=-0.06, tol=0.06)
        W = {w["name"]: w for w in held(a, c)[3]["waypoints"]}
        for frm, to in (("lower", "retreat"), ("retreat", "up")):      # the pick plan's own release motion, relative
            dd = {sd: nik.tcp(sd, np.array(W[to][sd]))[0] - nik.tcp(sd, np.array(W[frm][sd]))[0] for sd in ("left", "right")}
            say("放置", f"{to}（取盘计划的相对动作）", f"左 {np.round(dd['left'] * 100, 1).tolist()} cm", "act")
            if a.dry:
                X.d(f"S.move(shift_q {frm}->{to}, clear=-0.05)"); continue
            try:
                shift_both(S, dd, T=3.0, clear=-0.05, tol=0.06)
            except GD.GuardError:
                raise
            except SystemExit as err:
                # 2026-11-14 (blue): the held plate had been shifted 12 cm to the left; after the release the left arm could
                # not do the plan's retreat (IK refused) and the script died with the hands beside the plate. What worked by
                # hand: that hand 4 cm back toward the plate (it is 6 cm outside the rim), then both hands straight up 6 cm.
                sd_ = "right" if "(right)" in str(err) else "left"
                sy_ = 0.02 if sd_ == "right" else -0.02
                say("放置", f"按计划收手{sd_}臂够不到：{sd_}手向盘子回 4 cm（仍在盘沿外），再双手直上 6 cm", str(err), "warn")
                for _ in range(2):
                    shift_both(S, {sd_: [0, sy_, 0], ("left" if sd_ == "right" else "right"): [0, 0, 0]}, T=1.0, clear=-0.06, tol=0.06)
                for _ in range(3):
                    shift_both(S, {"left": [0, 0, 0.02], "right": [0, 0, 0.02]}, T=1.0, clear=-0.05, tol=0.06)
                break
        if a.target == "basket":
            X.lift(T["h_hover"], "手指抬过篮筐沿"); X.desk(a.counter_h, e, 0.0, 0.03, "counter again")
        X.drive(-RETREAT, "离开柜台再收臂")
        w_now = 0.0 if a.dry else float(c.state()["q"]["waist"][0])
        if abs(w_now) > 0.03:
            # the plate was placed with the waist turned (kitchen.py waist): arms to INIT and waist straight in ONE move, as
            # on 2026-11-12 (_site1111/after_place.sh) - INIT alone with the waist turned puts one hand further over the edge.
            snap = guard_snapshot(c)
            X.move("双臂回初始姿态，腰回正", T=max(5.0, abs(w_now) / 0.15), waist=[0.0], left=INIT["left"], right=INIT["right"],
                   grip_left=GRIP_REST, grip_right=GRIP_REST, clear=0.0, tol=0.12)
            guard_restore(c, snap, f"{w_now:+.2f} -> 0 after the placement")
        else:
            X.move("双臂回初始姿态", T=5.0, left=INIT["left"], right=INIT["right"], grip_left=GRIP_REST, grip_right=GRIP_REST, clear=0.0)
        st["place"] = dict(pl, phase="done", touched=touched, t=time.time()); save()
        return checkpoint(f"盘子已放到{a.target}", "检测到接触" if touched else "未检测到接触（到最大下降量后张开）", "ok",
                          X.snaps(), "PLACE DONE")


if __name__ == "__main__":
    main()
