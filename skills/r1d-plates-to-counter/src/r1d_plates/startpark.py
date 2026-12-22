"""startpark - start / end of a session (was d4step.py + d4run.py, the small steps of 2026-11-14, task version 1).

    python -m r1d_plates.startpark <step> [args]       (on the robot: bin/d4step.py <step>, same steps)
  state                      print controller / desk state (no motion)
  engage [REAR_FREE]         perception edge with the arms hanging -> engage -> head test -> waist 0 (no arm / base motion)
  back M [REAR_FREE]         straight back M metres (guarded), heading held, table edge from the plates
  init [LIFT]                both arms to the taught INIT posture (guard: refuses when too close to the table), lift
  park [M]                   back off M (default 0.30), waist straight, lower the arms to the hanging pose, release
Every moving step refuses to start unless the dashboard is recording.

Operator stop (was d4run.py): run as a script, every motion command first looks at the controller's recent events;
a hold / why=client newer than this process (the dashboard stop button) -> exit at once, nothing more is sent (arms
stay held by the controller, grippers keep their command). install_stop_watch() patches client.R1C.call for that."""
import json
import math
import sys
import time
import urllib.request

import numpy as np

from . import guard as GD
from . import paths
from .client import R1C
from .events import ev, ev_flush

PEEK, DESK_H = paths.PEEK_DIR, float(paths.SITE["pick_table_h"])      # 0.755
GAP = float(paths.SITE["table_gap"])                                   # 1.60 between the two front edges (operator tape)
R2E = float(paths.SITE["rim_to_edge_engage"])                          # 0.07
TRAVEL_H = float(paths.SITE["travel_lift"])                            # 530
INIT = json.load(open(paths.POSES_FILE))
PARK_MAX = 0.38      # m: r1.sh park [0..0.38] (docs/operation_manual.md). The back-off is NOT checked against what is
                     # behind the robot, so anything beyond this is refused here (on the robot, before any motion).

# ---------------------------------------------------------------------------------------------- operator stop (d4run)
MOTION = {"move", "turn", "drive", "lift", "base", "engage"}


def install_stop_watch(t0=None):
    """From now on every motion command of every R1C client refuses to go out once the dashboard stop button has been
    pressed after t0 (default: now). Same check as d4run.py of 2026-11-14."""
    t0 = time.time() if t0 is None else float(t0)
    _call = R1C.call

    def call(self, cmd, **kw):
        if cmd in MOTION:
            evs = _call(self, "state").get("events") or []
            hit = [e for e in evs if e.get("what") == "hold" and e.get("why") == "client" and e.get("t", 0) > t0]
            if hit:
                print("D4RUN: stop seen %.1f s after start - no further motion commands, exiting (refused: %s)" % (hit[-1]["t"] - t0, cmd), flush=True)
                raise SystemExit("STOPPED BY OPERATOR")
        return _call(self, cmd, **kw)

    R1C.call = call


# ---------------------------------------------------------------------------------------------- steps (d4step)

def snap(name, src="head"):
    try:
        data = urllib.request.urlopen(f"{paths.POV_URL}/snap/{src}.jpg", timeout=3).read()
        open(f"{PEEK}/d4_{name}.jpg", "wb").write(data)
        return data
    except Exception as e:  # noqa: BLE001
        print("snap failed", name, e, flush=True)
        return None


def need_recording():
    r = json.loads(urllib.request.urlopen(f"{paths.POV_URL}/rec/status", timeout=4).read())
    if not r.get("recording"):
        raise SystemExit("RECORDING NOT RUNNING - refusing to move the robot")


def show(c, tag=""):
    s = c.state()
    print(tag, "active", s["active"], "lift", round(s["height"]), "waist", round(s["q"]["waist"][0], 3), "head", [round(v, 2) for v in s["q"]["head"]],
          "grips %.3f %.3f" % (s["q"]["grip_left"][0], s["q"]["grip_right"][0]), "elbows %.2f %.2f" % (s["q"]["left"][3], s["q"]["right"][3]),
          "odom", [round(float(v), 3) for v in s["odom"]], flush=True)
    try:
        d, j = GD.load_desk(c)
        print("  desk: edge %.3f yaw %+.3f margin %.3f base gap %.3f rear_free %s (%s)" % (d.e, d.yaw, d.margin, d.base_gap(), j.get("rear_free"), j.get("src")), flush=True)
    except SystemExit as e:
        print("  desk:", e, flush=True)
    return s


def hold_heading(S, y_ref, why=""):
    """the base veers right about 0.3 rad per odometry metre, forward and backward (measured 2026-11-14): after a
    straight drive turn back to the heading it started with."""
    err = float(y_ref - S.c.state()["odom"][2])
    if 0.02 < abs(err) < 0.35:
        S.turn(err, w=0.10); time.sleep(1.0)
        print("heading corrected %+.3f rad (%s)" % (err, why), flush=True)


def plate_edge(c, r2e=R2E):
    """pick-table edge from the plates (the perceived edge is useless further than ~15 cm away): nearest candidate."""
    from . import grasp as SP  # noqa: PLC0415
    P, _ = SP.measure(6.0)
    if not P:
        return None, P
    e = min(float(v["xy"][0] - SP.R_SPEC[k] - r2e) for k, v in P.items())
    GD.set_desk(c, DESK_H, e, 0.0, margin=0.02, src="edge from the plates (rim to edge %.2f)" % r2e)
    return e, P


def main(argv):
    step, a = argv[0], argv[1:]
    if step == "park" and a and not 0.0 <= float(a[0]) <= PARK_MAX:      # before any client / recording / motion
        raise SystemExit(f"park: {float(a[0]):.2f} m is outside 0..{PARK_MAX:.2f} m - nothing moved")
    S = GD.Safe(); c = S.c
    if step == "state":
        return show(c)
    need_recording()

    if step == "engage":
        s = c.state()
        if s["active"]:
            return show(c, "already engaged:")
        if not (s["q"]["left"][3] > 1.2 and s["q"]["right"][3] > 1.2):
            raise SystemExit("arms are not hanging - not engaging blind")
        w0 = float(s["q"]["waist"][0])
        turned = abs(w0) > 0.10
        ob = GD.observe(c, DESK_H, seconds=11.0)
        print("edge with the arms hanging (x, yaw, n):", ob, flush=True)
        # 2026-11-14: parked with the waist still turned 34 deg, the oblique edge reading (0.82) failed this gate and the robot
        # could not be engaged at all. Waist turned: only require that a table is seen, engage, straighten the waist with
        # the arms hanging, THEN apply the real gate at waist 0 (release if it fails).
        def edge_ok(o):
            """edge for the guard, or None. Up to 0.80 m the perceived edge is used as before. 0.80..1.35 m (r1.sh park backs
            off 0.30 m, so the robot is often parked this far; 2026-11-14 it read 0.84 and could not be engaged): accepted
            only if the plates confirm that the table is that far; the nearer of the two values is used."""
            if o is None or not 0.30 < float(o[0]) < 1.35:
                return None
            if float(o[0]) < 0.80:
                return float(o[0]) - 0.01
            e_pl, _P = plate_edge(c)
            print("edge from the plates:", e_pl, flush=True)
            return min(float(o[0]) - 0.01, e_pl) if (e_pl is not None and e_pl > 0.65) else None

        def rear_for(e):    # space behind the base: 1.60 m between the two front edges (operator tape), base 0.50 m, 10 cm spare
            return max(0.05, min(float(a[0]) if a else 0.60, GAP - 0.50 - (float(e) - GD.BASE_FRONT) - 0.10))

        if turned:
            e0 = float(ob[0]) if (ob is not None and 0.30 < float(ob[0]) < 1.35) else None
        else:
            e0 = edge_ok(ob)
        if e0 is None:
            raise SystemExit("table edge not measured - not engaging")
        c.engage(); time.sleep(0.5)
        if not turned:
            GD.set_desk(c, DESK_H, e0, 0.0, margin=0.02, src="engage: perception edge, arms hanging")
            GD.set_rear(c, rear_for(e0), "operator placed the robot between the tables; counter 1.6 m behind the pick edge; aisle seen empty in the third-person view")
        c.move(T=1.5, head=[0.30, 0.12], wait=False); time.sleep(2.2)
        h = c.state()["q"]["head"]
        if not (abs(h[0] - 0.30) < 0.05 and abs(h[1] - 0.12) < 0.05):
            c.release(); raise SystemExit(f"head did not follow ({h}) - released")
        c.move(T=max(1.5, abs(w0) / 0.2), head=[0.35, 0.0], waist=[0.0]); time.sleep(1.0)
        ob2 = GD.observe(c, DESK_H, seconds=9.0)
        print("edge at waist 0 (x, yaw, n):", ob2, flush=True)
        if turned:
            e2 = edge_ok(ob2)
            if e2 is None:
                c.release(); raise SystemExit("waist straightened, but no table edge measured at waist 0 - released")
            GD.set_desk(c, DESK_H, e2, 0.0, margin=0.02, src="engage: perception edge at waist 0, arms hanging")
            GD.set_rear(c, rear_for(e2), "operator placed the robot between the tables; counter 1.6 m behind the pick edge; aisle seen empty in the third-person view")
        ev("进展", "已从下垂姿态接管，头部测试正常，腰回正", f"桌沿在前方 {(ob2 or ob)[0]:.3f} m，底盘前沿离桌沿约 {(ob2 or ob)[0] - GD.BASE_FRONT:.2f} m。双臂还没有抬", "ok", image=snap("engage")); ev_flush(2)
        return show(c, "ENGAGED:")

    if not c.state()["active"]:
        raise SystemExit("r1ctl not engaged")

    if step == "back":
        m = float(a[0])
        if len(a) > 1:
            GD.set_rear(c, float(a[1]), "aisle behind the base seen empty (third-person view)")
        o0 = c.state()["odom"]
        ev("底盘", f"直线后退 {m:.2f} m", "横移前先离开桌沿 30 cm 以上", "act")
        S.drive(-m, v=0.05); time.sleep(1.0)
        o1 = c.state()["odom"]
        print("odometry moved %.3f m (x %.2f = %.3f true), heading changed %+.3f" % (math.hypot(o1[0] - o0[0], o1[1] - o0[1]), GD.K_REAL, GD.K_REAL * math.hypot(o1[0] - o0[0], o1[1] - o0[1]), o1[2] - o0[2]), flush=True)
        hold_heading(S, o0[2], "after backing")
        e, P = plate_edge(c)
        print("edge from the plates:", None if e is None else round(e, 3), {k: np.round(v["xy"], 3).tolist() for k, v in P.items()}, flush=True)
        snap("back"); ev_flush(2)
        return show(c, "BACKED:")

    if step == "init":
        d, _ = GD.load_desk(c)
        if d.base_gap() < 0.20:
            raise SystemExit(f"base front only {d.base_gap():.3f} m from the table edge (< 0.20) - back off first")
        ev("姿态", "双臂从下垂抬到初始姿态", f"底盘前沿离桌沿 {d.base_gap():.2f} m", "act")
        S.move(T=6.0, waist=[0.0], left=INIT["init_left"], right=INIT["init_right"], grip_left=0.5, grip_right=0.5, clear=0.03, tol=0.15)
        time.sleep(0.5)
        S.lift(float(a[0]) if a else TRAVEL_H); time.sleep(0.5)
        c.move(T=1.5, head=[0.35, 0.0]); time.sleep(1.5)
        ob = GD.observe(c, DESK_H, seconds=9.0)
        print("edge (x, yaw, n):", ob, flush=True)
        ev("姿态", "双臂已到初始姿态", f"升降 {c.state()['height']:.0f}", "ok", image=snap("init")); ev_flush(2)
        return show(c, "INIT:")

    if step == "park":
        m = float(a[0]) if a else 0.30
        ev("进展", f"收工：后退 {m:.2f} m，双臂放回下垂姿态，再停止控制", "", "warn")
        if m > 0.01:
            GD.set_rear(c, 0.60, "aisle behind the base (third-person view)")
            S.drive(-m, v=0.05); time.sleep(0.8)
        w = float(c.state()["q"]["waist"][0])
        if abs(w) > 0.03:           # 2026-11-14: parked with the waist at 34 deg -> the next engage could not measure the table edge
            try:
                S.move(T=max(1.5, abs(w) / 0.2), waist=[0.0], clear=0.02); time.sleep(0.5)
            except SystemExit as err:
                print("waist not straightened before parking:", err, flush=True)
        c.release(); time.sleep(0.5); ev_flush(2)
        return show(c, "PARKED:")

    raise SystemExit(f"unknown step {step}")


if __name__ == "__main__":
    install_stop_watch()
    main(sys.argv[1:])
