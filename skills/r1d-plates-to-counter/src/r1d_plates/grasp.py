"""grasp - the SIM's two-arm side lip pinch on the real robot, staged, every motion through guard.Safe (was sidepick.py).

Rules (operator, 2026-11-11 night):
  * the arms stay in the operator's taught INIT posture for all base / lift / waist / measuring motion; they only
    leave it for the grasp itself and return to it (holding the plate: the lifted grasp pose is the carry pose);
  * nothing moves near the table without the guard (desk edge + height) and the contact watchdog;
  * sizes come from the real robot: plate + edge measured at the dock.

  python -m r1d_plates.grasp look          perception summary (plates, edge) at the current pose, updates desk.json
  python -m r1d_plates.grasp go            run to the next checkpoint (ready, above, pre, insert, close, lift)
  python -m r1d_plates.grasp nudge left|right|both DX DY DZ   mm, torso frame; applied now and to the remaining waypoints
  python -m r1d_plates.grasp abort         open, back out along the approach, up, to init
  python -m r1d_plates.grasp status
On the robot r1.sh runs these through bin/sidepick.py (same verbs): the dashboard stop button finds motion scripts by
that file name. The session (plan, waypoint index, nudges, holding) is written by `stages dock` into
$R1CTL_HOME/sidepick_state.json; stages.py also uses measure / hold_init / shift_q / snaps / load / save from here.
"""
import argparse
import json
import math
import os
import time
import urllib.request

import numpy as np
from scipy.optimize import least_squares

from . import guard as GD
from . import kinematics as nik
from . import paths
from .events import ev, ev_flush

HOME = paths.R1CTL_HOME
STATE = paths.SIDEPICK_STATE
POSES = json.load(open(paths.POSES_FILE))
INIT = {"left": POSES["init_left"], "right": POSES["init_right"]}
WAIST_O = np.array([0.0592, 0.0])
DESK_H = float(os.environ.get("R1_DESK_H", str(paths.SITE["pick_table_h"])))     # 0.755 (operator tape 2026-11-12)
CHECKPOINTS = ("ready", "above", "pre", "insert", "close", "lift1", "lift")
_R = paths.ROBOT
GRIP_CLOSED = float(_R["grip_closed"])          # 0.5: reading fully closed on nothing
GRIP_EMPTY = float(_R["grip_empty_tol"])        # 0.08: closed on nothing reads 0.50-0.52; real holds read 0.62-0.71 (0.12 rejected a true 0.62 hold on 11-12)
CLOSE_CMD = float(_R["grip_close_cmd"])         # 0.54: jaw command while closing on the rim (plan: 0.50). Holds stall at 0.62-0.71, so this still reaches the rim; empty -> ~0.54-0.56 < 0.58
HOLD_OPEN = float(_R["grip_hold_open"])         # 0.02: hold command = stalled reading + this, i.e. slightly MORE OPEN than where the close stalled, so the rubber rim
#                            springs back. History of (reading - x): 0.06 bent a plate (11-13); 0.04 and 0.02 still visibly deformed the
#                            rubber plates (11-14, operator: "再稍微开一点"). Plate sags / slips in the hands -> go back toward 0.0.
GRIP_OPEN_ABORT = float(_R["grip_open_abort"])  # 2.04
_PL = paths.SITE["plates"]                      # operator-measured 2026-11-10
R_SPEC = {k: float(v["R"]) for k, v in _PL.items()}         # pink 0.100, purple 0.0975, blue 0.100
RIM = {k: float(v["rim"]) for k, v in _PL.items()}          # pink 0.0275, purple 0.025, blue 0.0275
BASE_R = {k: float(v["base_r"]) for k, v in _PL.items()}    # pink 0.090, purple 0.080, blue 0.090


def say(phase, title, detail="", level="info", image=None):
    print(f"[{phase}] {title} {detail}", flush=True)
    ev(phase, title, detail, level, image=image)


def snap(name):
    f = f"{paths.PEEK_DIR}/g_{name}.jpg"
    try:
        data = urllib.request.urlopen(f"{paths.POV_URL}/snap/{name}.jpg", timeout=2).read()
        open(f, "wb").write(data)
        return data
    except Exception as e:  # noqa: BLE001
        if os.path.exists(f):
            os.remove(f)
        print(f"SNAP FAILED {name}: {e}", flush=True)
        return None


def snaps():
    img = snap("head"); snap("wrist_left"); snap("wrist_right")
    return img


def load():
    return json.load(open(STATE)) if os.path.exists(STATE) else {}


def save(st):
    json.dump(st, open(STATE, "w"), indent=1)


def measure(seconds=8.0):
    """plates {color: (xy median, n, spread_mm)} and the desk edge cluster from FRESH perception cycles."""
    res = GD.fresh_results(seconds)
    acc = {}
    for d in res:
        for p in d.get("plates", []):
            acc.setdefault(p["color"], []).append(p["center_manip"][:2])
    out = {}
    for k, v in acc.items():
        a = np.array(v)
        if len(a) >= 2:
            out[k] = {"xy": np.median(a, 0), "n": len(a), "spread_mm": float(1000 * np.abs(a - np.median(a, 0)).max())}
    return out, len(res)


def hold_init(S, T=4.0):
    s = S.state()
    e = max(float(np.abs(np.array(s["q"][k]) - np.array(INIT[k])).max()) for k in ("left", "right"))
    if e > 0.03:
        say("姿态", "回到初始姿态", f"偏差 {e:.2f} rad", "act")
        S.move(T=T, left=INIT["left"], right=INIT["right"], clear=0.02)


def shift_q(side, q0, d, max_dq=0.25):
    q0 = np.asarray(q0, float)
    p0, R0 = nik.tcp(side, q0)
    pt = p0 + np.asarray(d, float)
    lo, hi = nik.bounds(side)

    def res(q):
        P, Rq = nik.tcp(side, q)
        return np.r_[(P - pt) * 20.0, (Rq - R0).ravel() * 2.0, 0.05 * (q - q0)]
    r = least_squares(res, np.clip(q0, lo + 1e-6, hi - 1e-6), bounds=(lo, hi), xtol=1e-9, ftol=1e-12, max_nfev=300)
    P, Rq = nik.tcp(side, r.x)
    pe, dq = float(np.linalg.norm(P - pt)), float(np.abs(r.x - q0).max())
    if pe > 0.002 or nik.rot_err(R0, Rq) > 1.5 or dq > max_dq:
        raise SystemExit(f"shift {np.round(1000 * np.asarray(d), 1).tolist()} mm ({side}) refused: {pe * 1000:.1f} mm, dq {dq:.3f}")
    return r.x


def clampq(side, q):
    lo, hi = nik.bounds(side)
    return np.clip(np.asarray(q, float), lo + 0.004, hi - 0.004)


def target(st, w, cur=None):
    out = {}
    for sd in ("left", "right"):
        d = np.asarray(st.get("nudge", {}).get(sd, [0, 0, 0]), float)
        q = clampq(sd, w[sd])
        # nudges add up (run 2 blue: 26 mm in y + 28 mm in z = 0.30 rad at the elbow); the result was checked to be the
        # pose the hand is already in, so the limit only has to catch a jump to another IK branch
        try:
            out[sd] = shift_q(sd, q, d, max_dq=0.45) if np.linalg.norm(d) > 1e-6 else q
        except SystemExit:
            if cur is None:
                raise
            # the plan's wrist pitch sits at the 0.72 limit: 40 mm WIDE + touch z + dock residual from the PLAN pose
            # needs dq > 0.45 (other joints compensate). Same TCP goal, solved from where the arm already is.
            qc = np.asarray(cur[sd], float)
            out[sd] = shift_q(sd, qc, nik.tcp(sd, q)[0] + d - nik.tcp(sd, qc)[0], max_dq=0.45)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd")
    ap.add_argument("args", nargs="*")
    a = ap.parse_args(argv)
    S = GD.Safe()
    c = S.c
    st = load()

    if a.cmd == "status":
        s = c.state()
        print("active", s["active"], "lift", round(s["height"]), "odom", s["odom"], "waist", s["q"]["waist"], "grips", s["q"]["grip_left"], s["q"]["grip_right"])
        for sd in ("left", "right"):
            print(sd, "tcp", np.round(nik.tcp(sd, np.array(s["q"][sd]))[0], 3).tolist(), "init err",
                  round(float(np.abs(np.array(s["q"][sd]) - np.array(INIT[sd])).max()), 3))
        print("session", {k: st.get(k) for k in ("plan", "i", "holding", "nudge")})
        try:
            desk, j = GD.load_desk(c)
            print("desk edge %.3f yaw %.3f margin %.3f gap %.3f (%s)" % (desk.e, desk.yaw, desk.margin, desk.base_gap(), j.get("src")))
        except SystemExit as e:
            print(e)
        return
    if not c.state()["active"]:
        raise SystemExit("r1ctl not engaged")

    if a.cmd == "look":
        c.move(T=1.5, head=[0.35, 0.0]); time.sleep(1.5)
        ob = GD.observe(c, DESK_H)
        P, n = measure(7.0)
        hs = [d["desk"].get("height_above_floor_measured") for d in GD.fresh_results(5.0)]
        hs = [h for h in hs if h is not None]
        st["look_h"] = float(np.median(hs)) if hs else None; save(st)
        print("edge", None if ob is None else (round(ob[0], 3), round(ob[1], 3), ob[2]), "cycles", n, "table height (perception)", st["look_h"])
        for k, v in P.items():
            print(" ", k, np.round(v["xy"], 3).tolist(), "n", v["n"], "spread", round(v["spread_mm"]), "mm",
                  "| rim to edge %.3f" % (v["xy"][0] - R_SPEC[k] - ob[0]) if ob else "")
        say("感知", "盘子与桌沿", "; ".join(f"{k} ({v['xy'][0]:.3f},{v['xy'][1]:+.3f})" for k, v in P.items()) +
            (f"; 桌沿 {ob[0]:.3f}" if ob else "; 桌沿未测到"), "plan", image=snaps())
        ev_flush(2)
        return

    if a.cmd in ("go", "nudge", "abort") and not st.get("plan"):
        raise SystemExit("no session - load a plan first")
    plan = json.load(open(st["plan"])) if st.get("plan") else None
    wps = plan["waypoints"] if plan else []

    if a.cmd == "go":
        # st["waist"]: the plan re-used for a plate at another bearing (same radius from the waist axis, stages dock)
        h_plan, waist = float(plan["lift"]["height"]), float(st.get("waist", plan["waist"]["yaw_rad"]))
        while st["i"] < len(wps):
            i = st["i"]; w = wps[i]
            if w["name"] in ("lower", "open", "retreat", "up", "ready_end"):
                print("PICK PART DONE - next:", w["name"], "(belongs to the set-down; use counter place)")
                return
            s0 = c.state()
            q = target(st, w, cur=s0.get("set") or s0["q"])
            near = w.get("kind") in ("near", "contact", "lift_low", "touch")
            if w["name"] == "ready":
                # init -> lift to the plan height -> waist -> the plan's ready (taught family)
                hold_init(S)
                if abs(float(plan["base"]["drive_before_m"])) > 0.004:
                    say("对位", f"直行 {plan['base']['drive_before_m']:+.3f} m", "", "act")
                    S.drive(float(plan["base"]["drive_before_m"]), v=0.03)
                say("准备", f"转腰 {math.degrees(waist):+.1f}° 正对盘子，升降 → {h_plan:.0f}", "双臂保持初始姿态", "act")
                S.move(T=3.0, waist=[waist], clear=0.02)
                S.lift(h_plan, clear=0.015)
                T = 3.0
            else:
                T = float(w.get("T") or 3.0)
            say("动作", w["name"], f"{w.get('note') or ''} T={T:.1f}s", "act")
            hg = st.get("hold_grip") if (st.get("holding") and w.get("held")) else None
            closing = w["name"] == "close"
            # 2026-11-14 (operator): the plates are rubber and came back visibly deformed. The plan closes to 0.50 (fully
            # closed) and holds that for 3.5 s; close only to CLOSE_CMD and dwell 1 s. An empty close still reads < 0.58.
            wg = {sd: (max(float(w["grip_" + sd]), CLOSE_CMD) if closing else w["grip_" + sd]) for sd in ("left", "right")}
            S.move(T=T, waist=[waist], left=q["left"].tolist(), right=q["right"].tolist(),
                   grip_left=hg["left"] if hg else wg["left"], grip_right=hg["right"] if hg else wg["right"],
                   clear=-0.035 if near else 0.015, clear_arm=0.02, tol=0.05 if near else GD.CONTACT_TOL)
            time.sleep(1.0 if closing else float(w.get("settle") or 0.0) + 0.5)
            st["i"] = i + 1; save(st)
            s = c.state()
            if w["name"] == "close":
                gl, gr = s["q"]["grip_left"][0], s["q"]["grip_right"][0]
                empty = [sd for sd, g in (("left", gl), ("right", gr)) if abs(g - GRIP_CLOSED) < GRIP_EMPTY]
                say("判断", "夹紧检查", f"左 {gl:.2f} 右 {gr:.2f}（全合拢 0.50）→ " + ("空夹: " + ",".join(empty) if empty else "两侧都夹住"),
                    "warn" if empty else "ok", image=snaps())
                if empty:
                    ev_flush(2); print("EMPTY", empty); return
                st["holding"] = True
                st["hold_grip"] = {"left": round(gl + HOLD_OPEN, 3), "right": round(gr + HOLD_OPEN, 3)}; save(st)
                c.move(T=0.6, grip_left=st["hold_grip"]["left"], grip_right=st["hold_grip"]["right"]); time.sleep(0.4)
                say("判断", "轻夹：比合爪停住的位置再松开一点，不压盘沿", f"指令 左 {st['hold_grip']['left']} 右 {st['hold_grip']['right']}", "plan")
            if w["name"] in CHECKPOINTS or w["name"].startswith("lift"):
                img = snaps()
                say("检查点", f"{w['name']} 到位", "", "warn", image=img); ev_flush(2)
                print("CHECKPOINT", w["name"])
                return
        print("PLAN END")
        return

    if a.cmd == "nudge":
        sides = ("left", "right") if a.args[0] == "both" else (a.args[0],)
        d = np.array([float(v) for v in a.args[1:4]]) / 1000.0
        if np.abs(d).max() > 0.02:
            raise SystemExit("nudge > 20 mm refused")
        s = c.state()
        # 2026-11-14: every nudge starts from the COMMANDED pose, not the measured one. Re-sending a measured pose lets the
        # arm sag a little more with each command (the idle arm too), and the idle left arm's measured wrist pitch read
        # just past its limit (-0.720), so the controller rejected a right-hand nudge.
        cur = s.get("set") or s["q"]

        def held(sd):
            lo, hi = nik.bounds(sd)
            return np.clip(np.asarray(cur[sd], float), lo + 1e-4, hi - 1e-4)
        tq = {sd: (shift_q(sd, held(sd), d) if sd in sides else held(sd)) for sd in ("left", "right")}
        say("引导", f"微调 {'+'.join(sides)} {np.round(1000 * d, 1).tolist()} mm", "", "plan")
        S.move(T=max(1.0, float(np.linalg.norm(d)) / 0.01), left=tq["left"].tolist(), right=tq["right"].tolist(), clear=-0.035, tol=0.05)
        st.setdefault("nudge", {})
        for sd in sides:
            st["nudge"][sd] = (np.asarray(st["nudge"].get(sd, [0, 0, 0]), float) + d).tolist()
        save(st); snaps(); print("NUDGED", st["nudge"])
        return

    if a.cmd == "abort":
        s = c.state()
        say("安全", "安全退出：张开 → 沿伸入方向退 4 cm → 抬 6 cm → 初始姿态", "", "warn")
        c.move(T=1.0, grip_left=GRIP_OPEN_ABORT, grip_right=GRIP_OPEN_ABORT); time.sleep(0.8)
        # 1 cm steps: each step is solved from the previous one, so accumulated nudges cannot trip the joint-jump limit
        # (run 2 pink: the single 4 cm solve was refused with dq 0.34 and the hands stayed at the plate)
        q = {sd: np.array(s["q"][sd]) for sd in ("left", "right")}
        ax = {sd: nik.tcp(sd, q[sd])[1][:, 0] for sd in q}
        for d in [-0.01 * 1] * 4:
            q = {sd: shift_q(sd, q[sd], d * ax[sd], max_dq=0.45) for sd in q}
            S.move(T=0.8, left=q["left"].tolist(), right=q["right"].tolist(), clear=-0.035, tol=0.06)
        for _ in range(3):
            q = {sd: shift_q(sd, q[sd], [0, 0, 0.02], max_dq=0.45) for sd in q}
            S.move(T=0.8, left=q["left"].tolist(), right=q["right"].tolist(), clear=-0.035)
        S.move(T=4.0, left=INIT["left"], right=INIT["right"], clear=0.0)
        st["holding"] = False; st["plan"] = None; save(st); ev_flush(2); print("ABORTED")
        return
    raise SystemExit(f"unknown command {a.cmd}")


if __name__ == "__main__":
    main()
