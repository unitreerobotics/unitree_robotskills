"""stages - chained stages for the kitchen task, built from what worked on 2026-11-12 (run 1: 75 min for 3 plates); was run2.py.

  python -m r1d_plates.stages dock COLOR    polar dock: drive straight until the plate is at the plan's radius from the waist
                                            axis, waist = bearing of the plate -> ONE plan (side_blue.json) fits every plate,
                                            sidestep only when the plate is more than 7 cm off centre. Loads the grasp session.
  python -m r1d_plates.stages grasp         close -> (stop if empty) -> lift3 -> pull the plate 9 cm in -> counter plan
  python -m r1d_plates.stages carry [--h LIFT] [--side M] [--look] [--nosquare] [--noleg]
                                            lift, waist 0, back to mid-aisle, turn 90 + 90 (or the dog-leg: 90 deg, drive
                                            |side| along the aisle, 90 deg), square up on the counter edge (edge_cam), leg 1; STOP
  python -m r1d_plates.stages carry2        continue a dog-leg carry stopped by --look
  python -m r1d_plates.stages leg D         one small guarded base step at the counter (true metres, + = forward)
  python -m r1d_plates.stages side D        move the base sideways D m with the plate held at the counter (turn, drive, turn back)
  python -m r1d_plates.stages turn RAD      small in-place heading correction
  python -m r1d_plates.stages ret [--side M]   after `counter place`: back to mid-aisle, turn back, face the pick table
On the robot r1.sh runs these through bin/run2.py (same verbs; the dashboard stop button finds it by that name).
Every stage appends {stage, plate, seconds, ok, numbers} to $R1CTL_HOME/runlog.jsonl. --side: lateral offset of the
counter spot from the pick line, metres, + = to the LEFT when facing the pick table (default: run2_ref.json "side",
absent after `r1.sh start`; r1.sh always passes --side 0)."""
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

from . import guard as GD
from . import grasp as SP
from . import paths
from .events import ev, ev_flush

ARGS = sys.argv[1:]                               # replaced by main(argv)
LOG, SKILL, REF, KS = paths.RUNLOG, paths.SKILL_FILE, paths.REF_FILE, paths.KITCHEN_STATE
PLAN = paths.PLAN_FILE
_S = paths.SITE
PICK_H, COUNTER_H, GAP = float(_S["pick_table_h"]), float(_S["counter_h"]), float(_S["table_gap"])    # 0.755, 0.855, 1.60: operator tape 2026-11-12
K_TRUE = float(paths.ROBOT["odom_k_true"])        # 1.00: true metres per odometry metre. MEASURED 2026-11-14: 0.99 (was 1.25 on 2026-11-12; K_ODO 1.54 was day 1)
GAIN = GD.K_ODO / K_TRUE                          # S.drive(m) really moves about m / GAIN
BASE_HALF, TRAVEL_H, RIM2EDGE = 0.25, float(_S["travel_lift"]), float(_S["rim_to_edge"])     # 0.25, 530.0, 0.08
SPOT_ARG = ",".join(str(float(v)) for v in _S["counter_spot"])   # "0.15,0.0": --spot passed to counter plan
WIDE = 0.035                                      # m: each hand starts this far OUTSIDE the PERCEIVED rim position
# 2026-11-14 (operator): stand SQUARE in front of the plate, then grasp. Before: target y +0.20 and any y in 0.09..0.29
# accepted without a sidestep -> blue at y 0.277 was taken with the waist at 34 deg, the base at its closest to the table and
# still 1.2 cm short; that 1.2 cm went into the arm reach and put the left wrist pitch on its limit.
Y_TGT = 0.0                                       # sidestep target y (0 = plate straight ahead; None = the plan's bearing, +0.20)
Y_OK = (-0.07, 0.07)                              # m: plate y accepted without a (further) sidestep: waist within about 8 deg
# z 0.030 for both hands: the heights that HELD on 2026-11-12 run 2 were 28-31 mm. The old 19.1 / 25.5 (= handcal + 3 mm) put
# the upper finger level with the rim top, so it pushed the plate instead of going over the rim (seen again 2026-11-14).
# Right 37 mm: at 30 the right upper finger pushed the rim (blue, 2026-11-14); 37 went over it (blue + pink). config/robot: start_nudge
SKILL0 = paths.ROBOT["start_nudge"]
# 2026-11-14 (operator): every turn sweeps the robot's FRONT through the aisle side = its LEFT while it faces the pick
# table (the other side is cluttered). With the plate: LEFT 90 + LEFT 90. Back from the counter: RIGHT 90 + RIGHT 90.
# (One 163 + 17 deg turn was tried the same day: 6 deg off square afterwards; the operator asked for 90 + 90.)
AISLE = float(_S["aisle_side"])                   # +1 = the aisle is on the robot's left when it faces the pick table
T0 = time.time()


def say(phase, title, detail="", level="info", image=None, **kw):
    print(f"[{phase}] {title} {detail}", flush=True)
    try:
        ev(phase, title, detail, level, image=image, **kw)
    except TypeError:
        ev(phase, title, detail, level, image=image)


def jload(p, default=None):
    return json.load(open(p)) if os.path.exists(p) else ({} if default is None else default)


def log(stage, ok, **info):
    st = SP.load()
    rec = dict(run=os.environ.get("RUN", "run2"), stage=stage, plate=st.get("docked"), t=round(T0, 1),
               seconds=round(time.time() - T0, 1), ok=bool(ok), **info)
    with open(LOG, "a") as f:
        f.write(json.dumps(rec, default=float) + "\n")
    print("LOG", json.dumps(rec, default=float), flush=True)


def opt(name, default=None, cast=float):
    if name in ARGS:
        return cast(ARGS[ARGS.index(name) + 1])
    return default


def true_move(o0, o1):
    """true displacement between two odometry poses, in the frame of o0 (x ahead, y left) + yaw change."""
    d = np.array(o1[:2], float) - np.array(o0[:2], float)
    c, s = math.cos(o0[2]), math.sin(o0[2])
    return K_TRUE * np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]]), float(o1[2] - o0[2])


def sweep_radius(c):
    s, TC, R = c.state(), np.array([GD.BASE_FRONT - BASE_HALF, 0.0]), 0.0
    for sd in ("left", "right"):
        pts, _ = GD.arm_points(sd, np.array(s["q"][sd]))
        R = max(R, float(np.max(np.linalg.norm(pts[:, :2] - TC, axis=1) + pts[:, 3])))
    return R


def drive_true(S, m, v=0.05, **kw):
    """drive about m TRUE metres (S.drive under-drives by GAIN on this floor); returns the true distance moved."""
    o0 = S.c.state()["odom"]
    S.drive(float(m * GAIN), v=v, **kw); time.sleep(0.8)
    d, _ = true_move(o0, S.c.state()["odom"])
    return float(np.sign(m) * np.linalg.norm(d))


def turn_to(c, nominal, facing, w):
    """turn by `nominal` (rad, sign = direction) corrected so that it ends square to `facing`, using the last measured
    square heading (tables are parallel). Relative IMU turns alone leave 5-10 deg per trip."""
    sq = jload(KS).get("square") or {}
    corr = 0.0
    if "yaw" in sq:
        goal = sq["yaw"] + (0.0 if sq["table"] == facing else math.pi)
        cur = c.state()["odom"][2] + nominal
        corr = float(np.clip(math.atan2(math.sin(goal - cur), math.cos(goal - cur)), -0.35, 0.35))
    c.turn(nominal + corr, w=w)
    return corr


TURN_TOL = 0.30                                   # rad: a commanded 90 deg must change the heading by 90 +- 17 deg


def turn_checked(c, rad, w):
    """one in-place turn, verified HERE with the heading before / after. 2026-11-14 (pink, plate held): the wheels spun
    for 73 s, the heading did not change, r1c.turn raised nothing, and the robot then drove 43 cm "to the counter" - into
    the pick table. Returns the heading change; SystemExit when the base did not turn."""
    y0 = c.state()["odom"][2]
    try:
        c.turn(rad, w=w)
    except Exception as err:  # noqa: BLE001  (BaseStall / TimeoutError: judged by the heading below)
        print("turn:", err, flush=True)
    time.sleep(0.6)
    dy = c.state()["odom"][2] - y0
    print("TURN %+.2f rad -> heading changed %+.2f" % (rad, dy), flush=True)
    if abs(dy - rad) > min(TURN_TOL, max(0.05, 0.5 * abs(rad))):          # small corrective turns get a tighter check
        raise SystemExit("TURN FAILED: commanded %+.2f rad, heading changed %+.2f (wheels slipping or base blocked)" % (rad, dy))
    return dy


def half_turn(S, sg, w, retry_back=0.12):
    """180 deg as two verified quarter turns, preferred direction sg (+1 left, -1 right). Each quarter aims at an ABSOLUTE
    heading (start + 90, start + 180): a quarter that stalled part-way is finished, not repeated in full, and the second
    quarter takes out the error of the first.
    Operator 2026-11-14 16:25: "现在无所谓怎么转了，只要能让他好好干活就行，可以根据需求转" - the direction is only a
    preference now. When the base will not turn the preferred way (also not after backing off retry_back more), the other
    way round is tried. Returns the extra distance backed off."""
    c, extra = S.c, 0.0
    y0 = c.state()["odom"][2]

    def to(goal):
        rad = goal - c.state()["odom"][2]
        if abs(rad) > 0.03:
            turn_checked(c, rad, w)

    def soft(goal):
        try:
            to(goal)
            return True
        except SystemExit as err:
            if isinstance(err, GD.GuardError):
                raise
            print(err, flush=True)
            return False

    if not soft(y0 + sg * math.pi / 2):
        say("底盘", f"转身没有转动：再后退 {retry_back * 100:.0f} cm 后重转", "", "warn")
        extra = abs(drive_true(S, -retry_back))
        if not soft(y0 + sg * math.pi / 2):
            say("底盘", "这个方向转不动：换另一个方向转", "", "warn")
            sg = -sg
            to(y0 + sg * math.pi / 2)
    time.sleep(0.4)
    if not soft(y0 + sg * math.pi):
        time.sleep(1.0)
        to(y0 + sg * math.pi)
    return extra


def edge_fit(h, pred, win=(-0.22, 0.22)):
    """(edge distance ahead, slope dx/dy) of the table front edge from the head camera, or (None, None). slope = tan of the
    robot's yaw against square (left of square = +). Same estimate as fixapproach.py of 2026-11-12 (not shipped)."""
    from . import edge_cam  # noqa: PLC0415  (lazy: imports cv2 and the perception module)
    vals = []
    for _ in range(3):
        try:
            _e, out = edge_cam.edge(h, pred, win=win)
            pts = np.array([(o[3], o[2]) for o in out if abs(o[3]) > 0.38])
            if len(pts) >= 4 and (pts[:, 0] > 0).any() and (pts[:, 0] < 0).any():
                bb, aa = np.polyfit(pts[:, 0], pts[:, 1], 1)
                res = np.abs(pts[:, 1] - (aa + bb * pts[:, 0]))
                if (res < 0.03).sum() >= 4:
                    bb, aa = np.polyfit(pts[res < 0.03, 0], pts[res < 0.03, 1], 1)
                vals.append((float(aa), float(bb)))
        except Exception as err:  # noqa: BLE001
            print("edge_cam:", err)
        time.sleep(1.5)
    if not vals:
        return None, None
    return float(np.median([v[0] for v in vals])), float(np.median([v[1] for v in vals]))


def sp_go():
    # the child runs under its original file name, so the dashboard stop button (pov.py STOP_SCRIPTS) also kills it
    r = subprocess.run([sys.executable, f"{paths.BIN_DIR}/sidepick.py", "go"], capture_output=True, text=True, timeout=150)
    out = [ln for ln in (r.stdout + r.stderr).splitlines() if not ln.startswith("EV")]
    return out


def side_default():
    ref = jload(REF)
    return ref.get("side")


# ------------------------------------------------------------------------------------------------------------------
def cmd_dock(S, color):
    c = S.c
    plan = json.load(open(PLAN)); pc, ax = plan["plate"]["c"], float(plan["waist"]["axis_xy_manip"][0])
    r0 = math.hypot(pc[0] - ax, pc[1])
    SP.hold_init(S)
    c.move(T=1.5, head=[0.35, 0.0], waist=[0.0]); time.sleep(1.2)
    x = y = need = edge = None
    sidesteps = 0
    for it in range(10):
        P, n = SP.measure(6.0)
        if color not in P:                      # right after a turn the first cycles can be empty: look once more
            P, n = SP.measure(10.0)
        if color not in P:
            # 2026-11-13: close to the table a plate on the left / right lies exactly behind a gripper (INIT pose) for
            # the head camera. Look with the WAIST turned (camera + arms turn, the plate shows between the grippers);
            # the perception reports in the base-fixed frame, so the numbers are used as they are. Base does not move.
            for w in ((0.45, -0.45) if (y is None or y >= 0) else (-0.45, 0.45)):
                say("对位", f"{color}盘子被夹爪挡住：转腰 {math.degrees(w):+.0f}° 再看", "底盘不动，只转腰；看完转回", "act")
                S.move(T=2.5, waist=[w], clear=0.02); time.sleep(1.5)
                P, n = SP.measure(7.0)
                if color in P:
                    break
            S.move(T=2.5, waist=[0.0], clear=0.02); time.sleep(0.8)
        if color not in P:
            say("对位", f"看不到{color}盘子", f"看到的：{list(P)}", "error", image=SP.snaps()); ev_flush(2)
            log("dock", False, why="plate not seen", seen=list(P)); raise SystemExit("plate not seen")
        x, y = (float(v) for v in P[color]["xy"])
        edge = x - SP.R_SPEC[color] - RIM2EDGE
        if x < 0.80:
            ob = GD.observe(c, PICK_H, seconds=5.0)
            # measured edge wins when it lies in front of the plate's near rim (a pushed plate is NOT 8 cm from the edge)
            if ob is not None and x - SP.R_SPEC[color] - 0.30 < ob[0] < x - SP.R_SPEC[color] + 0.01:
                edge = float(ob[0]) - 0.01
        GD.set_desk(c, PICK_H, edge, 0.0, margin=0.02, src="run2 dock: edge from the plate / perception")
        if abs(c.state()["height"] - TRAVEL_H) > 4:
            S.lift(TRAVEL_H, rate=20)
        gap = edge - GD.BASE_FRONT
        ey = y - (pc[1] if Y_TGT is None else Y_TGT)     # lateral error to the plan's own bearing (or --ytgt)
        if not (Y_OK[0] <= y <= Y_OK[1]) and sidesteps < 2:
            sidesteps += 1
            if gap < 0.30:
                back = 0.34 - gap
                GD.set_rear(c, GAP - (edge - GD.BASE_FRONT + BASE_HALF) - BASE_HALF - 0.10, "counter behind: gap - pick edge")
                say("对位", f"{color} 偏 {ey * 100:+.0f} cm：先后退 {back * 100:.0f} cm 再横移", "横移时底盘离桌 30 cm 以上", "act")
                S.drive(float(-back * GAIN), v=0.05); time.sleep(0.8)
                continue
            sgn = 1.0 if ey > 0 else -1.0
            say("对位", f"横移 {ey * 100:+.0f} cm：转 90° → 直行 {abs(ey):.2f} m → 转回", "双臂保持初始姿态", "act")
            S.turn(sgn * math.pi / 2, w=0.18)
            mv = drive_true(S, abs(ey), v=0.05)
            S.turn(-sgn * math.pi / 2, w=0.18); time.sleep(1.0)
            print("sidestep moved %.3f" % mv, flush=True)
            continue
        need = (x - ax) - math.sqrt(r0 ** 2 - y ** 2)
        say("对位", f"第 {it + 1} 次：{color} 在 ({x:.3f}, {y:+.3f})，还要前进 {need * 100:+.1f} cm",
            f"桌沿 {edge:.3f}，底盘离桌沿 {gap * 100:.0f} cm；目标：盘心离腰轴 {r0:.3f} m", "plan")
        if abs(need) < 0.010:
            break
        step = need if abs(need) < 0.05 else 0.9 * need
        room = gap - 0.02 - GD.BASE_GAP_MIN - GD.COAST - 0.005       # what guard.Safe.drive accepts (margin 2 cm + coast)
        step = min(step, room)
        if abs(step) < 0.006:
            break
        k = GAIN if (abs(step) > 0.05 and step * GAIN <= room) else 1.0
        S.drive(float(step * k), v=0.05 if abs(step) > 0.05 else 0.02); time.sleep(1.0)
    if need is None:
        log("dock", False, why="did not converge"); raise SystemExit("dock did not converge")
    if abs(need) > 0.025:
        say("对位", f"{color}盘子够不到：还差 {need * 100:+.1f} cm，底盘已到离桌沿最近处", "需要把盘子挪近桌沿", "error", image=SP.snaps())
        ev_flush(2); log("dock", False, why="out of reach", need=need, xy=[x, y], edge=edge); raise SystemExit("plate out of reach")
    theta = math.atan2(y, x - ax)
    # per COLOUR: the head camera places each plate with its own bias (run 2: blue needed both hands ~15 mm further
    # right than pink did in run 1), so one plate's nudges are not a good start for another
    sk = jload(SKILL, {}).get(color) or SKILL0
    resid = float(np.clip(need, -0.02, 0.02))
    # operator rule: arrive WIDE (1.5 cm outside the expected rim on each side), then close in on the wrist images.
    # run 2 pink: arriving at the expected position put the right fingers 3 cm inside the plate and dragged it.
    # REUSABLE = the robot's own numbers (hand height z, reach x, grip). NOT reusable = where the plate is: the
    # operator re-lays the scene every time and the head camera's lateral error changes (2026-11-12: -44 mm one grasp,
    # +30 mm the next). So y is never learned: each hand starts WIDE outside the PERCEIVED rim, the wrist camera does the rest.
    nudge = {sd: [round(sk["nudge"][sd][0] + resid, 4), (WIDE if sd == "left" else -WIDE), sk["nudge"][sd][2]]
             for sd in ("left", "right")}
    st = SP.load()
    st.update(plan=PLAN, i=0, holding=False, carried=False, nudge=nudge, waist=round(theta, 4), docked=color,
              plate_xy=[x, y], edge=[edge, 0.0], dock_resid=resid)
    st.pop("hold_grip", None); SP.save(st)
    say("对位", f"已对好{color}：转腰 {math.degrees(theta):+.1f}°，径向余差 {resid * 1000:+.0f} mm 加到双手前伸量",
        f"双手各停在感知盘沿外侧 {WIDE * 1000:.0f} mm（横向不沿用旧值）：左 {np.round(np.array(nudge['left']) * 1000).tolist()} 右 "
        f"{np.round(np.array(nudge['right']) * 1000).tolist()} mm；高度沿用 {sk.get('src')}", "ok", image=SP.snaps())
    ev_flush(2)
    log("dock", True, xy=[x, y], waist=theta, resid=resid, edge=edge)
    print("DOCKED", color, "waist", round(theta, 4), "resid", round(resid, 4), "edge", round(edge, 3))


def cmd_grasp(S):
    c = S.c
    out = sp_go(); print("\n".join(out[-3:]), flush=True)
    if any(ln.startswith("EMPTY") for ln in out) or not any(ln == "CHECKPOINT close" for ln in out):
        log("grasp", False, why=out[-1] if out else ""); raise SystemExit("GRASP NOT CONFIRMED")
    out = sp_go(); print("\n".join(out[-2:]), flush=True)
    if not any(ln.startswith("CHECKPOINT lift") for ln in out):
        log("grasp", False, why="lift: " + (out[-1] if out else "")); raise SystemExit("lift failed")
    st = SP.load(); hg = st.get("hold_grip") or {"left": 0.63, "right": 0.62}
    say("搬运", "把盘子朝身体收回 9 cm", "每步 1 cm，同时略抬 2 mm；转身半径变小", "act")
    for _ in range(9):
        s = c.state()
        q = {sd: SP.shift_q(sd, s["q"][sd], [-0.010, 0, 0.002]) for sd in ("left", "right")}
        S.move(T=0.8, left=q["left"].tolist(), right=q["right"].tolist(), grip_left=hg["left"], grip_right=hg["right"],
               clear=-0.05, tol=0.08)
    s = c.state(); gl, gr = s["q"]["grip_left"][0], s["q"]["grip_right"][0]
    held = min(gl, gr) > SP.GRIP_CLOSED + 0.04
    # 2026-11-14: kitchen.py plan took the pick edge from the guard's dead-reckoned desk model, which turns with the IMU
    # heading - and the heading reading jumped 0.87 rad while the arms moved (base standing). The plan then believed the
    # edge was 26 cm further away and backed off only 15 cm instead of 40. The base has not moved since the dock: use the
    # edge the dock measured.
    e_dock = (st.get("edge") or [None])[0]
    r = subprocess.run([sys.executable, f"{paths.BIN_DIR}/kitchen.py", "plan", "--target", "counter", "--spot", SPOT_ARG]
                       + ([] if e_dock is None else ["--pick-edge", "%.4f" % float(e_dock)]),
                       capture_output=True, text=True, timeout=60)
    ko = [ln for ln in (r.stdout + r.stderr).splitlines() if not ln.startswith("EV")]
    print("\n".join(ko[-14:]), flush=True)
    ks = jload(KS); okp = bool((ks.get("plan") or {}).get("ok")) and bool(ks["plan"]["targets"]["counter"]["ok"])
    say("检查点", "盘子已抬起并收回" + ("" if held else "（夹爪读数偏小，注意）"), f"夹爪 左 {gl:.2f} 右 {gr:.2f}；搬运计划"
        + ("可行" if okp else "被拒绝"), "ok" if (held and okp) else "warn", image=SP.snaps()); ev_flush(2)
    log("grasp", held and okp, grips=[gl, gr], plan_ok=okp, nudge=st.get("nudge"))
    print("GRASP DONE held", held, "plan", okp)


def cmd_carry(S):
    c = S.c
    st, ks = SP.load(), jload(KS)
    if not st.get("holding") or st.get("carried"):
        raise SystemExit("carry: not holding / already carried (relative base moves are never repeated)")
    P = ks.get("plan") or {}
    if not P.get("ok"):
        raise SystemExit("carry: no valid kitchen plan")
    T = P["targets"]["counter"]
    side = opt("--side", side_default()) or 0.0
    h = opt("--h", 600.0)
    S.lift(h, rate=15, clear=0.0)
    S.move(T=3.0, waist=[0.0], clear=0.0, tol=0.08); time.sleep(0.4)
    R, Ep, back = float(P["R"]), float(P["Ep"]), float(P["back"])
    GD.set_rear(c, GAP - Ep - BASE_HALF - 0.05, "counter edge = gap - pick edge behind the turn centre; waist 0")
    say("搬运", f"后退 {back:.2f} m 到两台中间，转身半径 {R:.2f} m", f"横向偏移 {side * 100:+.0f} cm → "
        + ("折线：转 90° → 横移 → 再转 90°" if abs(side) > 0.03 else "朝过道一侧（左）转 90° + 90°，每段核对航向"), "act")
    b = abs(drive_true(S, -back))
    st["carried"] = True; SP.save(st)
    GD.set_desk(c, COUNTER_H, 3.0, 0.0, margin=0.05, src="turning between the tables (clearance from kitchen.py plan)")
    moved_side = 0.0
    if abs(side) > 0.03:
        sg = 1.0 if side > 0 else -1.0
        c.turn(sg * math.pi / 2, w=0.12); time.sleep(1.5)
        c.move(T=1.2, head=[0.30, 0.0]); time.sleep(1.0)
        if "--look" in ARGS:
            say("检查点", "已转 90°，沿过道方向看一眼再走", f"接下来直行 {abs(side):.2f} m", "warn", image=SP.snaps()); ev_flush(2)
            ks["dogleg"] = dict(phase="turned", side=side, back=b, sg=sg, t=time.time()); json.dump(ks, open(KS, "w"), indent=1)
            log("carry-turn1", True, back=b, side=side); print("LOOK - run carry2 to continue"); return
        moved_side = drive_true(S, abs(side), v=0.05, clear=0.0)
        turn_to(c, sg * math.pi / 2, "counter", 0.12); time.sleep(1.5)
    else:
        b += half_turn(S, AISLE, 0.12); time.sleep(1.5)
    finish_carry(S, P, T, b, side, moved_side)


def cmd_carry2(S):
    c, ks = S.c, jload(KS)
    dg = ks.get("dogleg") or {}
    if dg.get("phase") != "turned":
        raise SystemExit("carry2: no dog-leg in progress")
    dg["phase"] = "driving"; ks["dogleg"] = dg; json.dump(ks, open(KS, "w"), indent=1)
    side = opt("--side", dg["side"])
    moved_side = drive_true(S, abs(side), v=0.05, clear=0.0)
    c.turn(dg["sg"] * math.pi / 2, w=0.12); time.sleep(1.5)
    P = ks["plan"]
    finish_carry(S, P, P["targets"]["counter"], dg["back"], side, moved_side)


def finish_carry(S, P, T, b, side, moved_side, e_est=None, rear=None):
    """facing the counter after the turn: find the edge, drive the first leg, write the "hover" state.
    e_est / rear: counter edge ahead / free space behind, when the caller knows them better than "pick position + b"."""
    c = S.c
    c.move(T=1.5, head=[0.30, 0.0]); time.sleep(1.5)
    e_est = (GAP - float(P["Ep"]) - b + (GD.BASE_FRONT - BASE_HALF)) if e_est is None else float(e_est)
    GD.set_desk(c, COUNTER_H, max(0.45, e_est - 0.08), 0.0, margin=0.03, src="counter after the turn (dead reckoning, conservative)")
    GD.set_rear(c, (float(P["Ep"]) + b - BASE_HALF - 0.08) if rear is None else float(rear), "pick table behind after the turn, waist 0")
    e_cam, slope = edge_fit(COUNTER_H, e_est)
    # Stand SQUARE to the counter before driving to it (done on 2026-11-12 by fixapproach.py; missing from this chain
    # until now). v1_1114_1520: 9 deg off square after the turn, and the second plate arrived over the first one -
    # the plate is 0.5 m ahead of the turn centre and 0.43 m are still to drive: 0.93 m x sin 9 deg = 14 cm sideways.
    if slope is not None and "--nosquare" not in ARGS:
        th = math.atan(slope)
        if math.radians(1.5) < abs(th) <= 0.30:
            say("底盘", "原地转 %+.1f° 把机身对正台面" % (-math.degrees(th)), "台沿斜率 %+.3f（头部相机）" % slope, "act")
            try:
                turn_checked(c, -th, 0.10); time.sleep(1.2)
                e2, s2 = edge_fit(COUNTER_H, e_cam)
                if e2 is not None:
                    print("SQUARE slope %+.3f -> %+.3f, edge %.3f -> %.3f" % (slope, s2, e_cam, e2), flush=True)
                    e_cam, slope = e2, s2
            except SystemExit as err:
                if isinstance(err, GD.GuardError):
                    raise
                print("square-up skipped:", err, flush=True)
    # run 2 blue: edge_cam right after the turn read 10 cm too far (0.878 vs 0.782 true) -> the NEARER value wins
    e = min(e_cam, e_est) if (e_cam is not None and abs(e_cam - e_est) < 0.15) else e_est
    e_stand = float(T["e_stand"])
    # 2026-11-14: with the robot facing the WRONG way the camera found no counter edge (e_cam None) and the dead-reckoned
    # leg was driven anyway - into the pick table. No edge seen -> no blind leg: stop here, the head image decides.
    seen = e_cam is not None
    leg = 0.0 if ("--noleg" in ARGS or not seen) else max(0.0, e - e_stand - 0.10)
    say("搬运", f"已面对柜台：台沿 {e:.3f} m（相机 {e_cam}，推算 {e_est:.3f}），先前进 {leg:.2f} m",
        ("留 10 cm 最后一段看图再走" if seen else "相机没看到台沿：不盲走，先看头部图确认前面是台面") + f"；台沿斜率 {slope}",
        "plan" if seen else "warn")
    GD.set_desk(c, COUNTER_H, e, 0.0, margin=0.02, src="counter: edge_cam / dead reckoning")
    moved = drive_true(S, leg, v=0.04, clear=0.0) if leg > 0.02 else 0.0
    e_now = e - moved
    GD.set_desk(c, COUNTER_H, e_now, 0.0, margin=0.02, src="counter after leg 1 (estimate)")
    ks = jload(KS)
    ks["carry"] = dict(yaw0=c.state()["odom"][2] - math.pi, target="counter", edge=e, edge_yaw=0.0, h_meas=COUNTER_H,
                       dh_meas=None, t=time.time())
    ks["place"] = dict(target="counter", phase="hover", legs=[moved], edge=e_now)
    ks["dogleg"] = dict(phase="done", side=side, moved_side=moved_side, back=b)
    json.dump(ks, open(KS, "w"), indent=1)
    s = c.state()
    say("检查点", f"盘子端在柜台前，估计还差 {(e_now - e_stand) * 100:.0f} cm", f"夹爪 左 {s['q']['grip_left'][0]:.2f} 右 "
        f"{s['q']['grip_right'][0]:.2f}；看头部画面决定最后一段和左右对准", "warn", image=SP.snaps()); ev_flush(2)
    log("carry", True, back=b, side=side, moved_side=moved_side, e_cam=e_cam, e_est=e_est, leg=moved, remaining=e_now - e_stand,
        slope=slope)
    print("CARRY DONE edge_now %.3f stand %.3f remaining %.3f" % (e_now, e_stand, e_now - e_stand)
          + ("" if seen else "  COUNTER EDGE NOT SEEN - look at the head image before any leg"))


def cmd_leg(S, d):
    c = S.c
    if abs(d) > 0.12:
        raise SystemExit("leg: at most 12 cm")
    ks = jload(KS); pl = ks.get("place") or {}
    moved = drive_true(S, d, v=0.03, clear=0.0) if abs(d) > 0.05 else None
    if moved is None:
        o0 = c.state()["odom"]; S.drive(float(d), v=0.02, clear=0.0); time.sleep(0.8)
        dd, _ = true_move(o0, c.state()["odom"]); moved = float(np.sign(d) * np.linalg.norm(dd))
    if pl.get("phase") == "hover":
        pl["edge"] = float(pl.get("edge", 0.4)) - moved; pl.setdefault("legs", []).append(moved)
        GD.set_desk(c, COUNTER_H, pl["edge"], 0.0, margin=0.02, src="counter after a small leg (estimate)")
        ks["place"] = pl; json.dump(ks, open(KS, "w"), indent=1)
    say("底盘", f"小步 {d * 100:+.0f} cm，实际约 {moved * 100:+.1f} cm", "", "act", image=SP.snaps()); ev_flush(1)
    log("leg", True, d=d, moved=moved); print("LEG DONE moved %.3f" % moved)


def cmd_side(S, d):
    """move the BASE sideways by d TRUE metres (+ = to the robot's left as it faces the counter) with the plate held in
    front of the counter - operator 2026-11-14: "也可以移动底盘，只不过需要先转向再移动". The base cannot translate
    sideways: back to mid-aisle, turn 90 deg TOWARD the side to go to, drive forward, turn back, find the counter edge and
    approach again (operator 16:25: any turn direction is fine). Ends like carry: CARRY DONE ... remaining R."""
    c = S.c
    ks, st = jload(KS), SP.load()
    pl, P = ks.get("place") or {}, ks.get("plan") or {}
    if pl.get("phase") != "hover" or not st.get("holding") or not P.get("ok"):
        raise SystemExit("side: only with a plate held in front of the counter (after carry / leg)")
    if not 0.03 <= abs(d) <= 0.60:
        raise SystemExit("side: 0.03 .. 0.60 m (smaller: use shift)")
    hg = st.get("hold_grip") or {}
    w = float(c.state()["q"]["waist"][0])
    if abs(w) > 0.03:                                       # the turns below need the plate in front of the body
        S.move(T=max(2.0, abs(w) / 0.15), waist=[0.0], clear=-0.06, tol=0.08,
               **({"grip_left": hg["left"], "grip_right": hg["right"]} if hg else {})); time.sleep(0.5)
    e = float(pl.get("edge", 0.35))
    Ec = e - (GD.BASE_FRONT - BASE_HALF)                    # counter edge ahead of the turn centre
    back = max(0.0, GAP / 2 - Ec)
    R = float(P["R"])                                       # sweep radius with the plate (kitchen.py plan)
    clr = GAP / 2 - R - 0.05
    if clr < 0.08:
        raise SystemExit(f"side: turning with the plate sweeps {R:.2f} m, leaves {clr:.2f} m to the tables")
    sgt = 1.0 if d > 0 else -1.0                            # turn toward the side to go to, then drive forward
    ks["place"] = dict(pl, phase="sidestep"); json.dump(ks, open(KS, "w"), indent=1)
    say("底盘", f"端着盘子挪底盘 {d * 100:+.0f} cm（左为正）：后退 {back:.2f} m 到两台中间 → 向" + ("左" if d > 0 else "右")
        + f"转 90° → 直行 {abs(d):.2f} m → 转回 → 重新靠近台面", f"转身半径 {R:.2f} m", "act")
    GD.set_rear(c, GAP - Ec - BASE_HALF - 0.05, "pick table behind, waist 0")
    b = abs(drive_true(S, -back)) if back > 0.02 else 0.0
    GD.set_desk(c, COUNTER_H, 3.0, 0.0, margin=0.05, src="turning between the tables (side step with the plate)")
    turn_checked(c, sgt * math.pi / 2, 0.12); time.sleep(0.8)
    moved = drive_true(S, abs(d), v=0.05, clear=0.0); time.sleep(0.4)
    turn_checked(c, -sgt * math.pi / 2, 0.12); time.sleep(1.2)
    print("SIDE moved %+.3f (asked %+.3f)" % (sgt * moved, d), flush=True)
    finish_carry(S, P, P["targets"]["counter"], b, 0.0, sgt * moved, e_est=e + b, rear=GAP - (Ec + b) - BASE_HALF - 0.08)


def cmd_turn(S, rad):
    """small in-place heading correction (rad, + = left), e.g. to stand square to a table when the head image shows the
    edge slanted. Operator 2026-11-14 16:25: turn as needed. The half turns stay with carry / ret."""
    if not 0.02 <= abs(rad) <= 0.40:
        raise SystemExit("turn: 0.02 .. 0.40 rad (1 .. 23 deg); the half turn is done by carry / ret")
    say("底盘", "原地转 %+.1f°（向%s）调整朝向" % (math.degrees(rad), "左" if rad > 0 else "右"), "", "act")
    dy = turn_checked(S.c, rad, 0.10); time.sleep(0.8)
    say("检查点", "已转 %+.1f°" % math.degrees(dy), "", "ok", image=SP.snaps()); ev_flush(1)
    log("turn", True, rad=rad, dy=dy); print("TURN DONE %+.3f" % dy)


def cmd_ret(S):
    c = S.c
    ks, st = jload(KS), SP.load()
    if (ks.get("place") or {}).get("phase") != "done" or st.get("holding"):
        raise SystemExit("ret: place not done / still holding (relative base moves are never repeated)")
    w = float(c.state()["q"]["waist"][0])
    if abs(w) > 0.03:        # operator 2026-11-14: the waist may be turned for a placement - straight again before the next plate
        S.move(T=max(2.0, abs(w) / 0.15), waist=[0.0], clear=0.0, tol=0.12); time.sleep(0.5)
    side = opt("--side", (ks.get("dogleg") or {}).get("side", side_default())) or 0.0
    e_now = float(ks["place"].get("edge", 0.32)) + 0.15 / GAIN          # kitchen.py place backed off 0.15 commanded (S.drive: true = commanded / GAIN; was written as 0.12 for GAIN 1.23)
    Ec = e_now - (GD.BASE_FRONT - BASE_HALF)
    back = max(0.0, GAP / 2 - Ec)
    R = sweep_radius(c)
    clr = GAP / 2 - R - 0.05
    if clr < 0.08:
        raise SystemExit(f"ret: arm sweep {R:.2f} leaves {clr:.2f} m")
    ks["place"]["phase"] = "returning"; json.dump(ks, open(KS, "w"), indent=1)
    say("底盘", f"返回取盘桌：后退 {back:.2f} m" + (f"，折线横移 {abs(side) * 100:.0f} cm" if abs(side) > 0.03 else "")
        + "，转回", f"双臂初始姿态，转身半径 {R:.2f} m", "act")
    GD.set_rear(c, GAP - Ec - BASE_HALF - 0.05, "pick table behind, waist 0")
    b = abs(drive_true(S, -back)) if back > 0.02 else 0.0
    GD.set_desk(c, PICK_H, 3.0, 0.0, margin=0.05, src="turning between the tables")
    if abs(side) > 0.03:
        sg = 1.0 if side > 0 else -1.0
        c.turn(sg * math.pi / 2, w=0.15); time.sleep(1.2)
        drive_true(S, abs(side), v=0.05, clear=0.0)
        turn_to(c, sg * math.pi / 2, "pick", 0.15); time.sleep(1.2)
    else:
        b += half_turn(S, -AISLE, 0.15); time.sleep(1.5)        # facing the counter the aisle is on the RIGHT
    e_pick = GAP - Ec - b + (GD.BASE_FRONT - BASE_HALF)
    GD.set_desk(c, PICK_H, max(0.45, e_pick - 0.10), 0.0, margin=0.05, src="pick table after the return turn (conservative)")
    GD.set_rear(c, Ec + b - BASE_HALF - 0.08, "counter behind after the return turn")
    S.lift(TRAVEL_H, rate=20, clear=0.0)
    c.move(T=1.5, head=[0.35, 0.0]); time.sleep(1.2)
    ks["place"]["phase"] = "back"; json.dump(ks, open(KS, "w"), indent=1)
    say("检查点", "已回到取盘桌前", f"桌沿推算 {e_pick:.2f} m", "ok", image=SP.snaps()); ev_flush(2)
    log("ret", True, back=b, side=side); print("RET DONE")


def main(argv=None):
    global ARGS
    if argv is not None:
        ARGS = list(argv)
    if not ARGS:
        raise SystemExit(__doc__)
    cmd = ARGS[0]
    S = GD.Safe()
    if not S.c.state()["active"]:
        raise SystemExit("r1ctl not engaged")
    if cmd == "dock":
        return cmd_dock(S, ARGS[1])
    if cmd == "grasp":
        return cmd_grasp(S)
    if cmd == "carry":
        return cmd_carry(S)
    if cmd == "carry2":
        return cmd_carry2(S)
    if cmd == "leg":
        return cmd_leg(S, float(ARGS[1]))
    if cmd == "side":
        return cmd_side(S, float(ARGS[1]))
    if cmd == "turn":
        return cmd_turn(S, float(ARGS[1]))
    if cmd == "ret":
        return cmd_ret(S)
    raise SystemExit("unknown command " + cmd)


if __name__ == "__main__":
    main()
