"""guard - table-collision guard + contact watchdog for EVERY arm / lift / base command.

Why (2026-11-11 23:00): the arms were raised from the hanging pose with the base 16 cm from the desk and came up
under the table top. Rule now: nothing moves unless the whole motion keeps every hand / forearm point either
  - outside the desk footprint (n . p < d - MARGIN_XY), or
  - above the desk top by `clear` (hands) / CLEAR_ARM (forearm, elbow).
The desk (height above the floor, front-edge line in the robot frame) comes from $R1CTL_HOME/desk.json, written by
`observe()` (perception, majority cluster) or `set_desk()`; when the base has moved since, the edge is dead-reckoned
with a margin that grows with the distance moved (odometry under-reports: ~4 cm coast per drive was measured).

  S = Safe()                       # wraps R1C
  S.move(T, left=..., right=..., waist=[..], clear=0.03)     # refuses (GuardError) or runs with a contact watchdog
  S.lift(h) / S.drive(m) / S.turn(rad)                       # same checks for the lift / base
Contact watchdog: while an arm segment runs, |measured - setpoint| > CONTACT_TOL on any arm joint -> hold() at once.
"""
import json
import math
import os
import time

import numpy as np

from . import kinematics as nik
from . import paths
from .client import R1C

G = nik.G
DESK_FILE = paths.DESK_FILE
WAIST_O = np.array([0.0592, 0.0])
BASE_FRONT, BASE_GAP_MIN = 0.227, 0.03
MARGIN_XY, CLEAR_HAND, CLEAR_ARM = 0.03, 0.03, 0.03
CONTACT_TOL = 0.07          # rad; free motion tracks to ~0.02
COAST = 0.015               # m: run-on after a drive stops
K_REAL = float(paths.ROBOT["odom_k_real"])   # 1.00: true metres per r1ctl odometry metre. MEASURED 2026-11-14: 0.96 / 1.03 / 0.99 (was 1.25: dock log 2026-11-12 1.15-1.29). Changes between days: re-check with the 10 cm leg of the skill
K_ODO = float(paths.ROBOT["odom_k_odo"])     # 1.00: same quantity, used by drive() and the desk model. 2026-11-14: 1.00 (was 1.54, MEASURED 2026-11-11 on day 1)


class GuardError(SystemExit):
    pass


def rz(t):
    return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])


def desk_z(desk_h, h):
    """desk top in the manip frame (the arms ride the lift) at lift height_state h."""
    return desk_h + 0.245 - h / 1000.0


def arm_points(side, q):
    """Nx4 (x, y, z, r) spheres of the forearm + Dex1 hand, torso (manip) frame."""
    d = {f"{side}_{a}_joint": float(v) for a, v in zip(G.ARM, q)}
    d.update({"lift_stage1_joint": G.LIFT, "lift_stage2_joint": G.LIFT})
    pe = G.fk.link_pose(f"{side}_elbow_link", d)[:3, 3]
    pw = G.fk.link_pose(f"{side}_wrist_yaw_link", d)[:3, 3]
    T = G.fk.link_pose(f"{side}_dex1_base_link", d)
    o, X, Y, Z = T[:3, 3], T[:3, 0], T[:3, 1], T[:3, 2]
    pts = [np.r_[pe, 0.05]]
    for f in (0.25, 0.5, 0.75, 1.0):
        pts.append(np.r_[pe + f * (pw - pe), 0.045])
    for x in (0.0, 0.04, 0.08):                       # Dex1 body + rail (+-65 mm along the closing axis)
        for y in (-0.06, -0.03, 0.0, 0.03, 0.06):
            pts.append(np.r_[o + x * X + y * Y, 0.028])
    for x in (0.11, 0.14, 0.165):                     # fingers
        for y in (-0.022, 0.022):
            pts.append(np.r_[o + x * X + y * Y, 0.012])
    return np.array(pts), len(pts) - 6 - 15          # index where the hand (body + fingers) starts


class Desk:
    def __init__(self, desk_h, edge_x, edge_yaw=0.0, margin=0.0):
        self.h, self.e, self.yaw, self.margin = float(desk_h), float(edge_x), float(edge_yaw), float(margin)
        self.n = np.array([math.cos(self.yaw), -math.sin(self.yaw)])
        self.d = self.e * math.cos(self.yaw)

    def moved(self, dx=0.0, dyaw=0.0, extra=0.0):
        """the same desk after the robot drove dx straight then turned dyaw (CCW +) in place (about the origin)."""
        n = rz(-dyaw) @ self.n
        d = self.d - self.n[0] * dx
        e = d / max(1e-6, n[0])
        return Desk(self.h, e, -math.atan2(n[1], n[0]), self.margin + extra)

    def base_gap(self):
        return float(self.d - self.margin - self.n @ np.array([BASE_FRONT, 0.0]))


def load_desk(c):
    if not os.path.exists(DESK_FILE):
        raise GuardError("guard: no desk.json - observe() or set_desk() first; refusing to move near a table blind")
    j = json.load(open(DESK_FILE))
    od, o0 = np.array(c.state()["odom"]), np.array(j["odom"])
    dw = od[:2] - o0[:2]
    dx = K_ODO * float(dw @ np.array([math.cos(o0[2]), math.sin(o0[2])]))
    dist = K_ODO * float(np.linalg.norm(dw))
    return Desk(j["desk_h"], j["edge_x"], j.get("edge_yaw", 0.0), j.get("margin", 0.0)).moved(
        dx, float(od[2] - o0[2]), extra=0.5 * dist), j


def set_desk(c, desk_h, edge_x, edge_yaw=0.0, margin=0.0, src="manual"):
    j = {"desk_h": float(desk_h), "edge_x": float(edge_x), "edge_yaw": float(edge_yaw), "margin": float(margin),
         "odom": c.state()["odom"], "t": time.time(), "src": src}
    try:                                    # what is known about the space behind the base outlives a desk update
        old = json.load(open(DESK_FILE)); j.update({k: v for k, v in old.items() if k.startswith("rear_")})
    except Exception:  # noqa: BLE001
        pass
    json.dump(j, open(DESK_FILE, "w"), indent=1)
    return j


def set_rear(c, free_m, src="manual"):
    """free_m metres are known to be free behind the base rear at the CURRENT pose (valid until the base turns)."""
    j = json.load(open(DESK_FILE)); j.update(rear_free=float(free_m), rear_odom=c.state()["odom"], rear_src=src)
    json.dump(j, open(DESK_FILE, "w"), indent=1)
    return j


def fresh_results(seconds, t_call=None):
    """perception results whose cycle STARTED after t_call (default: now)."""
    t_call = time.time() if t_call is None else t_call
    out, last, t0 = [], None, time.time()
    while time.time() - t0 < seconds:
        try:
            d = json.load(open(paths.SEE_LATEST))
        except Exception:  # noqa: BLE001
            time.sleep(0.2); continue
        if d.get("t_result") != last and not d.get("stale") and d["t_result"] - d.get("cycle_s", 2.0) > t_call + 0.2:
            last = d["t_result"]; out.append(d)
        time.sleep(0.25)
    return out


def observe(c, desk_h, seconds=9.0, emin=0.24, emax=1.5):
    """Front edge from perception (majority cluster of fresh samples) -> desk.json. Returns (edge_x, yaw, n) or None."""
    xs, ys = [], []
    for d in fresh_results(seconds):
        dk = d.get("desk") or {}
        if dk.get("edge_x") is not None and abs(dk.get("edge_yaw") or 0) < 0.35 and emin < dk["edge_x"] < emax:
            xs.append(dk["edge_x"]); ys.append(dk["edge_yaw"])
    if len(xs) < 3:
        return None
    xs, ys = np.array(xs), np.array(ys)
    # cluster on the edge DISTANCE only (repeatable to ~1 cm); the fitted yaw is noisy frame to frame -> median
    b = max(range(len(xs)), key=lambda i: int((np.abs(xs - xs[i]) < 0.02).sum()))
    m = np.abs(xs - xs[b]) < 0.02
    if m.sum() < 3 or m.sum() < 0.5 * len(xs):
        return None
    e, y = float(np.median(xs[m])), float(np.median(ys[m]))
    set_desk(c, desk_h, e, y, margin=0.02, src=f"perception {int(m.sum())}/{len(xs)}")
    return e, y, int(m.sum())


def violations(qL, qR, waist, h, desk, clear_hand=CLEAR_HAND, clear_arm=CLEAR_ARM):
    """list of (side, part, x_past_edge_m, z_above_top_m) for points inside the footprint and too low."""
    zt = desk_z(desk.h, h)
    out = []
    for side, q in (("left", qL), ("right", qR)):
        P, i_hand = arm_points(side, np.asarray(q, float))
        xy = (P[:, :2] - WAIST_O) @ rz(waist).T + WAIST_O
        # > 0: the sphere really overlaps the desk footprint. Only the sphere radius (+5 mm), NOT the base margin:
        # inflating by 2+3 cm flagged forearms hanging 40 cm below the top just outside the edge (2026-11-12).
        past = xy @ desk.n - desk.d + P[:, 3] + 0.005
        low = P[:, 2] - P[:, 3] - zt                                            # height of the sphere bottom over the top
        for i in range(len(P)):
            need = clear_hand if i >= i_hand else clear_arm
            if past[i] > 0 and low[i] < need:
                out.append((side, "hand" if i >= i_hand else "forearm", round(float(past[i]), 3), round(float(low[i]), 3)))
    return out


class Safe:
    """R1C with the guard in front of every motion."""

    def __init__(self, c=None, log=print):
        self.c = c or R1C()
        self.log = log

    def state(self):
        return self.c.state()

    def _cur(self):
        s = self.c.state()
        if not s["active"]:
            raise GuardError("guard: r1ctl not engaged")
        return s

    def _fail(self, what, v, desk):
        worst = min(v, key=lambda t: t[3])
        raise GuardError(f"GUARD REFUSED {what}: {len(v)} points too close to the table, worst {worst[0]} {worst[1]} "
                         f"{worst[2] * 100:.1f} cm past the edge at {worst[3] * 100:+.1f} cm over the top "
                         f"(edge {desk.e:.3f} m, margin {desk.margin:.3f})")

    def move(self, T=None, clear=CLEAR_HAND, clear_arm=CLEAR_ARM, watch=True, tol=CONTACT_TOL, **targets):
        s = self._cur()
        arm = any(k in targets for k in ("left", "right", "waist"))
        if arm:
            desk, _ = load_desk(self.c)
            q0 = {k: np.array(s["q"][k], float) for k in ("left", "right", "waist")}
            q1 = {k: np.array(targets.get(k, q0[k]), float) for k in ("left", "right", "waist")}
            n = max(8, int(math.ceil(max(float(np.abs(q1[k] - q0[k]).max()) for k in q0) / 0.04)))
            for i in range(n + 1):
                f = i / n
                v = violations(q0["left"] + f * (q1["left"] - q0["left"]), q0["right"] + f * (q1["right"] - q0["right"]),
                               float((q0["waist"] + f * (q1["waist"] - q0["waist"]))[0]), s["height"], desk, clear, clear_arm)
                if v and i > 0:                     # i = 0 is where the robot already is
                    self._fail(f"arm move @ {f:.2f}", v, desk)
        Tm = self.c.move(T=T, wait=False, **targets)
        t_end = time.time() + Tm + 10
        while time.time() < t_end:
            b = self.c.call("busy")
            if not b["arm"]:
                return Tm
            if watch and arm:
                st = self.c.state()
                if st.get("set"):
                    e = max(float(np.abs(np.array(st["q"][k]) - np.array(st["set"][k])).max()) for k in ("left", "right"))
                    if e > tol:
                        self.c.hold()
                        raise GuardError(f"CONTACT STOP: tracking error {e:.3f} rad > {tol} during the move - held in place")
            time.sleep(0.04)
        self.c.call("stop")
        raise GuardError("move timeout (stopped)")

    def lift(self, z, rate=25.0, clear=CLEAR_HAND):
        s = self._cur()
        desk, _ = load_desk(self.c)
        for h in np.linspace(s["height"], z, 6)[1:]:
            v = violations(s["q"]["left"], s["q"]["right"], s["q"]["waist"][0], float(h), desk, clear)
            if v:
                self._fail(f"lift to {z:.0f} (at {h:.0f})", v, desk)
        self.c.lift(z, rate=rate)

    def drive(self, m, v=0.04, clear=CLEAR_HAND):
        s = self._cur()
        desk, _ = load_desk(self.c)
        if m > 0:
            coast = COAST if (m > 0.03 or v > 0.025) else 0.01      # short slow steps barely coast
            d2 = desk.moved(dx=m + coast)
            if d2.base_gap() < BASE_GAP_MIN:
                raise GuardError(f"GUARD REFUSED drive {m:+.3f}: base front would be {d2.base_gap() * 100:.1f} cm from the "
                                 f"table edge incl. {coast * 100:.0f} cm coast (< {BASE_GAP_MIN * 100:.0f})")
            for k in np.linspace(0, m + coast, 5)[1:]:
                vv = violations(s["q"]["left"], s["q"]["right"], s["q"]["waist"][0], s["height"], desk.moved(dx=float(k)), clear)
                if vv:
                    self._fail(f"drive {m:+.3f} (after {k:.2f} m)", vv, desk)
        if m < 0:
            # 2026-11-14, operator decision: the space behind the base is no longer a reason to refuse a reverse. A person
            # stands next to the robot during every run and stops it if something is in the way. Until now a reverse was
            # refused when nothing was declared, when it was longer than the declared free space, or when the heading
            # READING had changed by 0.2 rad since the declaration. That reading drifts about 0.015 rad/min while the base
            # stands still, so `place` could not back off 13 min after the turn (take v1_1114_1520). Now: one printed line.
            try:
                j = json.load(open(DESK_FILE))
                rf, why = j.get("rear_free"), ""
                if rf is None:
                    why = "nothing declared about the space behind"
                else:
                    o0, od = np.array(j["rear_odom"]), np.array(s["odom"])
                    back = -K_REAL * float((od[:2] - o0[:2]) @ np.array([math.cos(o0[2]), math.sin(o0[2])]))
                    left = rf - max(0.0, back)
                    if abs(m) + 0.05 > left or abs(od[2] - o0[2]) > 0.2:
                        why = f"{left:.2f} m declared free behind, heading reading changed {od[2] - o0[2]:+.2f} rad"
                if why:
                    print(f"REAR NOT CHECKED drive {m:+.3f}: {why} - the operator is watching, going", flush=True)
            except Exception as err:  # noqa: BLE001 - an unreadable rear entry must not stop a reverse either
                print(f"REAR NOT CHECKED drive {m:+.3f}: {str(err)[:80]}", flush=True)
        self.c.drive(m / K_ODO, v=v / K_ODO)          # m, v are TRUE metres

    def turn(self, rad, w=0.15, clear=CLEAR_HAND):
        s = self._cur()
        desk, _ = load_desk(self.c)
        for a in np.linspace(0, rad, max(3, int(abs(rad) / 0.15) + 1))[1:]:
            vv = violations(s["q"]["left"], s["q"]["right"], s["q"]["waist"][0], s["height"], desk.moved(dyaw=float(a)), clear)
            if vv:
                self._fail(f"turn {rad:+.2f} (at {a:+.2f})", vv, desk)
        self.c.turn(rad, w=w)


if __name__ == "__main__":     # python -m r1d_plates.guard [set DESK_H EDGE_X [YAW] | observe DESK_H]
    import sys
    c = R1C()
    if len(sys.argv) > 1 and sys.argv[1] == "set":
        print(set_desk(c, float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]) if len(sys.argv) > 4 else 0.0))
    elif len(sys.argv) > 1 and sys.argv[1] == "observe":
        print(observe(c, float(sys.argv[2])))
    s = c.state()
    desk, j = load_desk(c)
    print("desk", j, "-> now edge %.3f yaw %.3f margin %.3f base gap %.3f" % (desk.e, desk.yaw, desk.margin, desk.base_gap()))
    for cl in (0.03, 0.0):
        print("violations at clear", cl, violations(s["q"]["left"], s["q"]["right"], s["q"]["waist"][0], s["height"], desk, cl)[:6])
