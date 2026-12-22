"""mrcharge - the robot handles its own charger plug (first version 2026-11-30 night; see skill r1-charge).

The charge port is on top of the base, right rear, behind the right hand; the plug goes in from above.
Idea: the RIGHT hand reaches behind with the fingers pointing down; the arm then keeps its posture and the LIFT carries
the whole upper body straight down / up. The lift is stiff where the arm is soft, and its line is plumb: plugging in and
pulling out are lift moves, the arm only places the hand over the port.

Frames: x, y = pelvis frame P (x forward, y left, origin on the waist axis; the base does not turn with the waist);
H = metres above the FLOOR (z_P = H - (PELVIS_Z0 + lift / 1000)).

  charge over X Y H [yaw DEG] [tilt DEG] [zp M]   right fingertips to (X, Y) at H above the floor, fingers down (leaning
                                                 `tilt` deg rearward-outward), jaws closing along `yaw` (deg in P, 0 = along
                                                 x). The arm goes to the pose with the lift where it is, then the lift
                                                 brings the fingertips to H. Wrist picture -> wrist_pre.
  charge nudge DX DY [DZ]                        mm in P; DX / DY by the arm (same hand orientation), DZ by the lift
  charge lower MM [feel]                         lift down by MM (slow); stops when the arm is pushed out of its posture
  charge raise MM                                lift up by MM (slow); reports how far the arm was pulled
  charge jaw MM | charge jaw close               jaws to MM open | close until they stall on something
  charge away                                    lift up, arm back the way it came, hanging
  charge px U V H                                pixel (U, V) of the last wrist_pre picture, taken as a point H metres above
                                                 the floor -> where that is in P and the nudge that puts the fingertips over it
  charge left up | charge left down              left arm to INIT (needed before the lift goes low: the hanging left hand
                                                 would come down onto the base) | back to hanging
  charge waist RAD                               turn the waist (- = right), arm posture kept: swings the fingertips round
  charge where                                   what is stored + where the fingertips are now

Pictures: wrist_pre is the RAW right wrist picture (the live page's wrist picture is turned to keep the horizon level and
cannot be measured in), pixel numbers on the top and left border, green cross = straight below the middle of the fingertips
on the floor-height plane given (default: 0.25 m).
Floor beside the base (offline 2026-12-01, on a laptop, script not part of the package): with the lift at 0 the floor is
0.34 m below the pelvis; fingers-down fingertips get that low for y -0.35 .. -0.45 (right of the base), x -0.3 .. +0.3
(at y -0.45 only x -0.2 .. +0.1). A plug let go there, close to the floor, can be taken again with
`charge over X -0.40 0.03 zp -0.36` (lift about 50). NOT run on the robot.
STATE 2026-11-30 night: `over` and `away` ran once on the robot (hand to x -0.30 y -0.22, 0.56 m above the floor, way in
straight, 0.86 rad, 3 s; the plug and the whole rear of the base are in the wrist picture). Everything else - nudge, the
lift moves with the touch test, jaw, px, left - has NOT run on the robot.
"""
import math
import os
import time

import numpy as np

import mrarm
import mrlib as L
from mrlib import Fail

SIDE = "right"
SEEDS = os.path.join(os.environ.get("R1D_MR_HOME") or os.path.expanduser("~/mr"), "data", "seeds_rear_right_v1.npz")
KEEP = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12]            # rows of Arms.spheres without the three fingertip spheres
ZP_ARM = -0.30                                     # fingertip height in P the arm is posed at (offline 2026-11-30: fingers-down poses behind the right hand reach z_P -0.30 .. -0.40)
LIFT_SLOW = 12.0                                   # lift units (mm) per second near the plug
_TAB = None


def _table(cal):
    """right-arm postures (waist 0) with the fingers pointing down and the fingertips behind / beside the right hip"""
    global _TAB
    if _TAB is not None:
        return _TAB
    if os.path.exists(SEEDS):
        z = np.load(SEEDS)
        _TAB = {k: z[k] for k in ("q", "tip", "X", "Y")}
        return _TAB
    print("  building the posture table for behind the right hand (once, about a minute)", flush=True)
    rng = np.random.default_rng(11)
    lo, hi = mrarm.LIM[SIDE][:, 0], mrarm.LIM[SIDE][:, 1]
    Q, T_, X_, Y_ = [], [], [], []
    for _ in range(90000):
        q = lo + (hi - lo) * rng.random(7)
        T = cal.dex(SIDE, q, 0.0)
        if T[2, 0] > -0.6:
            continue
        tip = T[:3, 3] + cal.tip_x * T[:3, 0]
        if not (-0.60 < tip[0] < 0.10 and -0.60 < tip[1] < -0.02 and -0.55 < tip[2] < 0.10):
            continue
        Q.append(q); T_.append(tip); X_.append(T[:3, 0].copy()); Y_.append(T[:3, 1].copy())
    _TAB = {"q": np.array(Q), "tip": np.array(T_), "X": np.array(X_), "Y": np.array(Y_)}
    np.savez_compressed(SEEDS, **_TAB)
    return _TAB


def _seeds(cal, p, down, cd, w, n=6):
    Tb = _table(cal)
    c, s = math.cos(-w), math.sin(-w)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    p2, d2, c2 = R @ p, R @ down, R @ cd
    d = np.linalg.norm(Tb["tip"] - p2, axis=1) * 6.0 + np.linalg.norm(Tb["X"] - d2, axis=1) + 0.5 * (1.0 - np.abs(Tb["Y"] @ c2))
    return [Tb["q"][i] for i in np.argsort(d)[:n]]


def _ok(A, q, zmin, other=None, slack=0.0, depth=False):
    """joint limits, the torso / lift column, the other arm, and nothing but the fingers below zmin (P)"""
    q = np.asarray(q, float)
    if np.any(q < A.lo[SIDE] - 1e-6) or np.any(q > A.hi[SIDE] + 1e-6):
        return False, "joint limit"
    S = A.spheres(SIDE, q)
    c, s = math.cos(A.waist), math.sin(A.waist)
    Sw = S.copy()
    Sw[:, 0] = c * S[:, 0] + s * S[:, 1]; Sw[:, 1] = -s * S[:, 0] + c * S[:, 1]
    T = mrarm.TORSO
    dx = np.maximum(np.maximum(T["x0"] - Sw[:, 0], Sw[:, 0] - T["x1"]), 0)
    dy = np.maximum(np.abs(Sw[:, 1]) - T["y"], 0)
    dz = np.maximum(np.maximum(T["z0"] - Sw[:, 2], Sw[:, 2] - T["z1"]), 0)
    pen = float((Sw[:, 3] - np.sqrt(dx ** 2 + dy ** 2 + dz ** 2)).max())      # how deep the deepest sphere is in the torso box
    if depth:
        return pen
    if pen > slack:
        return False, "torso / column"
    if zmin is not None and np.any(S[KEEP, 2] - S[KEEP, 3] < zmin):
        return False, "arm or hand body lower than the fingertips' target"
    if other is not None:
        dd = np.linalg.norm(S[:, None, :3] - other[None, :, :3], axis=2) - S[:, None, 3] - other[None, :, 3]
        if dd.min() < 0.0:
            return False, "other arm"
    return True, ""


def _path(A, q0, q1, zmin, other=None):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    n = max(3, int(math.ceil(float(np.abs(q1 - q0).max()) / 0.05)))
    # the hanging hand already reads 1-2 cm inside the torso box (the box is wider than the hips): a way out of / into
    # that posture may be as deep as its deeper end, not deeper
    slack = max(0.0, _ok(A, q0, None, depth=True), _ok(A, q1, None, depth=True)) + 0.003
    for i in range(1, n + 1):
        r = _ok(A, q0 + (q1 - q0) * i / n, zmin, other, slack=slack)
        if not r[0]:
            return False, "%s at %d/%d" % (r[1], i, n)
    return True, ""


def _pose(t, A, p, yaw, tilt, other, ref=None):
    """q with the right fingertips at p (P), fingers down leaning `tilt` rad away from the body, jaws closing along yaw"""
    b = t.b
    out = mrarm.unit(np.r_[p[:2] - np.array([-0.05, 0.0]), 0.0])          # away from the lift column
    down = mrarm.unit(np.array([0.0, 0.0, -1.0]) * math.cos(tilt) + out * math.sin(tilt))
    cd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    cd = mrarm.unit(cd - (cd @ down) * down)
    lo, hi = A.lo[SIDE], A.hi[SIDE]
    from scipy.optimize import least_squares
    seeds = ([np.asarray(ref, float)] if ref is not None else []) + _seeds(b.cal, p, down, cd, A.waist)
    best, why = None, "no solution"
    for s0 in seeds:
        for sg in (1.0, -1.0):
            s0 = np.clip(s0, lo + 1e-3, hi - 1e-3)

            def res(q, s0=s0, sg=sg):
                T = A.dex(SIDE, q)
                pt = T[:3, 3] + b.cal.tip_x * T[:3, 0] + np.array([0.0, 0.0, b.cal.tip_dz[SIDE]])
                return np.r_[(pt - p) * 20.0, (T[:3, 0] - down) * 2.0, (T[:3, 1] - sg * cd) * 1.5, 0.02 * (q - s0)]
            r = least_squares(res, s0, bounds=(lo, hi), xtol=1e-9, ftol=1e-10, max_nfev=80)
            T = A.dex(SIDE, r.x)
            pt = T[:3, 3] + b.cal.tip_x * T[:3, 0] + np.array([0.0, 0.0, b.cal.tip_dz[SIDE]])
            pe = float(np.linalg.norm(pt - p))
            ae = math.degrees(math.acos(max(-1.0, min(1.0, float(T[:3, 0] @ down)))))
            ye = math.degrees(math.acos(max(-1.0, min(1.0, abs(float(T[:3, 1] @ cd))))))
            if pe > 0.006 or ae > 6.0 or ye > 6.0:
                why = "not reachable (off by %.0f mm, %.0f / %.0f deg)" % (pe * 1000, ae, ye)
                continue
            if float(T[:3, 2] @ out) < 0:                       # wrist camera never toward the body (operator 2026-11-24)
                why = "only with the wrist camera toward the body"
                continue
            if any(abs(r.x[4 + i]) > lim for i, lim in enumerate((1.70, 0.66, 1.15))):
                why = "wrist at its limits"
                continue
            o = _ok(A, r.x, p[2] - 0.005, other)
            if not o[0]:
                why = "blocked: " + o[1]
                continue
            cost = float(np.abs(r.x - (np.asarray(ref, float) if ref is not None else np.array(mrarm.INIT[SIDE]))).max())
            if best is None or cost < best[0]:
                best = (cost, r.x)
        if best is not None and ref is not None:
            break
    if best is None:
        raise Fail("the right hand cannot get there (%s)" % why)
    return best[1]


def _pic(t, name="wrist_pre", mark_h=0.25):
    """raw right wrist picture with pixel rulers; remembers the camera pose for `charge px`"""
    b = t.b
    if b.dry:
        return
    try:
        import cv2
        img, _ = L.sc.snap("wrist_right_raw")
        q = b.q(SIDE)
        Tc = b.cal.wrist_cam(SIDE, q, b.waist)
        K = b.cal.wrist_K[SIDE]; D = b.cal.wrist_D[SIDE]
        tip = b.cal.tip(SIDE, q, b.waist)
        P = np.array([tip[0], tip[1], mark_h - _pelvis(b)])
        d = Tc[:3, :3].T @ (P - Tc[:3, 3])
        txt = "fingertips not in the picture"
        if d[2] > 0.02:
            uv, _ = cv2.projectPoints(d.reshape(1, 1, 3), np.zeros(3), np.zeros(3), K, D)
            u, v = int(round(float(uv[0, 0, 0]))), int(round(float(uv[0, 0, 1])))
            cv2.drawMarker(img, (u, v), (0, 255, 0), cv2.MARKER_CROSS, 26, 2)
            txt = "green cross (%d, %d) = straight below the fingertips at %.2f m above the floor" % (u, v, mark_h)
        for k in range(0, img.shape[1], 100):
            cv2.putText(img, str(k), (k + 2, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            cv2.line(img, (k, 0), (k, 8), (0, 255, 255), 1)
        for k in range(100, img.shape[0], 100):
            cv2.putText(img, str(k), (2, k - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            cv2.line(img, (0, k), (8, k), (0, 255, 255), 1)
        b.peek(name, img)
        t.st["charge_cam"] = {"T": Tc.tolist(), "lift": float(b.lift_now), "tip": [float(tip[0]), float(tip[1])]}
        print("  picture %s (raw right wrist, %d x %d): %s" % (name, img.shape[1], img.shape[0], txt), flush=True)
    except Exception as e:  # noqa: BLE001
        print("  picture failed:", e, flush=True)
        b.peek(name, src="wrist_right")


def px(t, u, v, h):
    import cv2
    b = t.b
    cc = t.st.get("charge_cam")
    if not cc:
        raise Fail("no wrist picture taken by charge yet")
    Tc = np.array(cc["T"], float)
    n = cv2.undistortPoints(np.array([[[float(u), float(v)]]], float), b.cal.wrist_K[SIDE], b.cal.wrist_D[SIDE]).reshape(2)
    d = Tc[:3, :3] @ np.array([n[0], n[1], 1.0])
    z = float(h) - _pelvis(b, cc["lift"])
    k = (z - Tc[2, 3]) / d[2]
    if not 0.02 < k < 1.5:
        raise Fail("pixel (%.0f, %.0f) does not look at a point %.2f m above the floor" % (u, v, h))
    P = Tc[:3, 3] + k * d
    dx, dy = (P[0] - cc["tip"][0]) * 1000.0, (P[1] - cc["tip"][1]) * 1000.0
    t.st["charge_px"] = {"x": float(P[0]), "y": float(P[1]), "h": float(h)}
    return "that point is at x %+.3f y %+.3f (P), %.2f m above the floor, %.2f m from the camera | from the fingertips: %+.0f mm forward, %+.0f mm to the left -> charge nudge %.0f %.0f" % (
        P[0], P[1], h, k * float(np.linalg.norm(d)), dx, dy, dx, dy)


def left(t, what):
    b = t.b
    if what == "up":
        b.note("左臂抬到初始姿态", "升降要降低，垂着的左手会落到底盘上，先把左臂抬起来")
        b.move(T=4.0, tol=0.06, left=mrarm.INIT["left"])
        return "left arm at INIT"
    rest = (b.state().get("rest") or {}) if not b.dry else {}
    b.move(T=3.5, tol=0.15, left=rest.get("left") or [0.075, -0.005, 0.015, 1.404, 0.010, 0.053, -0.003])
    return "left arm hanging"


def _pelvis(b, lift=None):
    return L.PELVIS_Z0 + (b.lift_now if lift is None else lift) / 1000.0


def _arm_err(b):
    """how hard the right arm is being pushed: its joint torques (N m, shoulder to elbow), compared by the caller with
    what they were before the lift moved. (2026-12-01: the tracking error set_raw - q_raw reads 0.000 while the arm only
    holds a posture - the first touch test never fired.)"""
    s = b.c.state()
    return np.array(s["tau_est"][SIDE][:4], float), s


def _lift_by(t, mm, feel=None, rate=LIFT_SLOW):
    """lift by mm (+ up) at a slow rate while the arm keeps its posture. feel=rad: stop when the arm's tracking error
    has grown by that much over what it was at the start. -> (mm moved, largest growth of the error, stopped?)"""
    b = t.b
    z0 = b.lift_now
    z1 = float(np.clip(z0 + mm, 0.0, 820.0))
    if b.dry:
        b.lift_to(z1)
        return z1 - z0, 0.0, False
    e0 = np.mean([_arm_err(b)[0] for _ in range(5)], axis=0)
    b.c.lift(z1, rate=rate, wait=False)
    peak, hit, last, still, over_n = 0.0, False, z0, 0, 0
    t_end = time.time() + abs(z1 - z0) / max(1.0, rate) + 8.0
    while time.time() < t_end:
        time.sleep(0.05)
        e, s = _arm_err(b)
        e = float(np.abs(e - e0).max())
        peak = max(peak, e)
        z = float(s["height"])
        bad = {g: v for g, v in s["motorstate"].items() if any(int(x) != 0 for x in v)}
        if bad:
            b.c.lift(z, rate=rate, wait=False); b.c.call("stop")
            raise Fail("MOTOR FAULT %s - stopped" % bad)
        over_n = over_n + 1 if (feel is not None and e > feel) else 0
        if over_n >= 2:
            b.c.lift(z, rate=rate, wait=False)                  # stop the lift where it is
            hit = True
            break
        if abs(z - z1) < 1.5:
            break
        still = still + 1 if abs(z - last) < 0.2 else 0
        if still > 40:                                          # 2 s without movement: at its end stop or held
            b.c.lift(z, rate=rate, wait=False)
            break
        last = z
    time.sleep(0.4)
    return b.lift_now - z0, peak, hit


BASE_TOP = 0.41                                    # what mrarm.Arms.ok takes for the top of the base under the hands (0.46 below the pelvis at lift 530)


def _left_guard(b, lift):
    """the left hand hangs 0.44 m below the pelvis, over the base: with the lift low it would come down onto the base"""
    A = mrarm.Arms(b.cal, None, None, b.waist)
    S = A.spheres("left", b.q("left"))
    low = L.PELVIS_Z0 + lift / 1000.0 + float((S[:, 2] - S[:, 3]).min())
    if low < BASE_TOP and float(np.abs(S[:, 1]).min()) < 0.30:
        raise Fail("with the lift at %.0f the left hand would be %.2f m above the floor, over the base (top taken as %.2f) - charge left up first" % (lift, low, BASE_TOP))


def over(t, x, y, h, yaw=0.0, tilt=0.0, zp=ZP_ARM):
    b = t.b
    b.note("右手伸到身后充电口上方", "右手指尖朝下，到底盘右后方 (%.2f, %.2f)、离地 %.2f m；手臂摆好姿态后由升降带着上下" % (x, y, h))
    A = mrarm.Arms(b.cal, None, None, b.waist)
    other = A.spheres("left", b.q("left"))
    p = np.array([float(x), float(y), float(zp)])
    q = _pose(t, A, p, math.radians(yaw), math.radians(tilt), other)
    q0 = b.q(SIDE)
    # the way in: straight in joint space when free; else over a pose with the hand out to the side at hip height
    route = None
    zmin = float(zp) - 0.16                                     # on the way the hanging hand is lower than the pose
    ok, why = _path(A, q0, q, zmin, other)
    if ok:
        route = [q]
    else:
        for side_out in (0.38, 0.45, 0.30):
            try:
                qv = _pose(t, A, np.array([min(0.0, float(x) + 0.12), -side_out, float(zp) + 0.06]), math.radians(yaw), math.radians(tilt), other, ref=None)
            except Fail:
                continue
            if _path(A, q0, qv, zmin, other)[0] and _path(A, qv, q, zmin, other)[0]:
                route = [qv, q]
                break
    print("  right arm: joints %s | largest joint step from where it is %.2f rad | way in: %s" % (
        np.round(q, 2).tolist(), float(np.abs(q - q0).max()), "straight" if route and len(route) == 1 else "over a pose out to the side" if route else "NOT FREE (%s)" % why), flush=True)
    if route is None:
        raise Fail("no free way for the right arm from where it is to the pose behind (%s)" % why)
    lift_goal = (float(h) - float(zp) - L.PELVIS_Z0) * 1000.0
    if not -5.0 <= lift_goal <= 820.0:
        raise Fail("fingertips %.2f m above the floor with the arm posed at z_P %.2f needs the lift at %.0f (range 0-820) - give another zp" % (h, zp, lift_goal))
    lift_goal = float(np.clip(lift_goal, 0.0, 820.0))
    # the left hand hangs 0.44 m below the pelvis: it must stay above the base when the lift goes down
    left_low = float((A.spheres("left", b.q("left"))[:, 2] - A.spheres("left", b.q("left"))[:, 3]).min())
    print("  lift %.0f -> %.0f | left hand's lowest point then %.2f m above the floor | right fingertips %.2f m" % (
        b.lift_now, lift_goal, L.PELVIS_Z0 + lift_goal / 1000.0 + left_low, h), flush=True)
    _left_guard(b, lift_goal)
    b.set_grip(SIDE, L.reading_for(SIDE, 60.0), T=0.7)
    old = t.st.get("charge_pose") or {}
    stored = list(old.get("route") or [q0.tolist()])      # a second `over` (to the floor beside the base) carries on from the first: `away` goes all the way back
    for qq in route:
        b.move(T=b.arm_T(SIDE, qq, 0.45, tmin=1.5), **{SIDE: qq})
        stored.append(np.asarray(qq, float).tolist())
    t.st["charge_pose"] = {"route": stored, "p": [float(x), float(y)], "zp": float(zp), "yaw": float(yaw), "tilt": float(tilt), "lift0": float(old.get("lift0", b.lift_now))}
    t.b.save()
    if abs(b.lift_now - lift_goal) > 3:
        if b.dry:
            b.lift_to(lift_goal)
        else:
            b.c.lift(lift_goal, rate=30.0)
            time.sleep(0.4)
    _pic(t)
    return "WAITING | right fingertips over x %+.3f y %+.3f, %.3f m above the floor (lift %.0f), jaws 60 mm open closing along %.0f deg | look at wrist_pre, then charge nudge DX DY [DZ] / lower MM feel / jaw close / raise MM / away" % (
        x, y, _pelvis(b) + zp, b.lift_now, yaw)


def _cp(t):
    cp = t.st.get("charge_pose")
    if not cp:
        raise Fail("the right hand is not behind - charge over X Y H first")
    return cp


def nudge(t, dx, dy, dz=0.0):
    b = t.b
    cp = _cp(t)
    out = []
    if abs(dx) > 0.2 or abs(dy) > 0.2:
        A = mrarm.Arms(b.cal, None, None, b.waist)
        other = A.spheres("left", b.q("left"))
        p = np.array([cp["p"][0] + dx / 1000.0, cp["p"][1] + dy / 1000.0, cp["zp"]])
        q = _pose(t, A, p, math.radians(cp["yaw"]), math.radians(cp["tilt"]), other, ref=np.array(cp["route"][-1]))
        step = float(np.abs(q - np.array(cp["route"][-1])).max())
        if step > 0.6:
            raise Fail("that step needs the arm folded another way (%.2f rad) - charge away, then charge over at the new place" % step)
        b.move(T=max(0.8, b.arm_T(SIDE, q, 0.4)), **{SIDE: q})
        cp["route"][-1] = q.tolist(); cp["p"] = [float(p[0]), float(p[1])]
        out.append("hand to x %+.3f y %+.3f" % (p[0], p[1]))
    if abs(dz) > 0.2:
        if dz < 0:
            _left_guard(b, b.lift_now + dz)
        got, _, _ = _lift_by(t, dz)
        out.append("lift %+.0f" % got)
    t.b.save()
    _pic(t)
    return "%s | fingertips %.3f m above the floor (lift %.0f) | wrist_pre" % (", ".join(out) or "nothing asked", _pelvis(b) + cp["zp"], b.lift_now)


def lower(t, mm, feel=False):
    b = t.b
    cp = _cp(t)
    _left_guard(b, b.lift_now - abs(mm))
    got, peak, hit = _lift_by(t, -abs(mm), feel=feel if feel else None)
    _pic(t)
    return "lift %+.0f (asked %+.0f) | %s | largest change of an arm torque %.2f N m | fingertips %.3f m above the floor (lift %.0f) | wrist_pre" % (
        got, -abs(mm), "STOPPED: TOUCH" if hit else "no touch felt", peak, _pelvis(b) + cp["zp"], b.lift_now)


def raise_(t, mm):
    b = t.b
    cp = _cp(t)
    got, peak, _ = _lift_by(t, abs(mm))
    _pic(t)
    return "lift %+.0f | largest change of an arm torque %.2f N m | jaws %.0f mm | fingertips %.3f m above the floor (lift %.0f) | wrist_pre" % (
        got, peak, L.open_mm(SIDE, b.grip(SIDE)), _pelvis(b) + cp["zp"], b.lift_now)


def jaw(t, what):
    b = t.b
    if what == "close":
        held, mm, r = b.close_on(SIDE)
        b.peek("wrist_grasp", src="wrist_right")
        return "jaws stopped at %.0f mm (%s) | wrist_grasp" % (mm, "on something" if held else "shut on nothing")
    b.set_grip(SIDE, L.reading_for(SIDE, float(what)), T=0.7, wait=0.3)
    return "jaws %.0f mm" % L.open_mm(SIDE, b.grip(SIDE))


def waist_(t, w):
    """turn the waist with the arm held as it is: the fingertips swing round the waist axis (offline 2026-12-01: with the
    waist at 0 the pose straight over the plug is out of reach; turned right about 0.3 rad the same arm posture is over it)"""
    b = t.b
    cp = _cp(t)
    w = float(np.clip(w, -0.35, 0.35))                      # 2026-12-01: at -0.5 with the right arm behind and the left arm up the waist motor tripped (512)
    w0 = b.waist
    b.move(T=max(1.5, abs(w - w0) / 0.2), waist=[w])
    tip = b.cal.tip(SIDE, np.array(cp["route"][-1]), w)
    cp["yaw"] = float(cp["yaw"] + math.degrees(w - w0))      # the jaws turned with the body
    cp["p"] = [float(tip[0]), float(tip[1])]
    t.b.save()
    _pic(t)
    return "waist %+.2f -> %+.2f | fingertips now over x %+.3f y %+.3f, %.3f m above the floor | wrist_pre" % (w0, w, tip[0], tip[1], _pelvis(b) + tip[2])


def away(t):
    b = t.b
    cp = _cp(t)
    wf = (not b.dry) and any(int(x) != 0 for x in b.state()["motorstate"].get("waist", []))
    if wf:                                                  # waist motor tripped (2026-12-01: 512 at -0.5 with the arm behind): arms come down, the waist stays
        t.st["fault_ok"] = ["waist"]
        print("  waist motor has a fault: the waist stays where it is, the arms come down", flush=True)
    if abs(b.waist) > 0.03 and abs(b.lift_now - cp["lift0"]) > 3:
        if b.dry:
            b.lift_to(cp["lift0"])
        else:
            b.c.lift(cp["lift0"], rate=30.0)
            time.sleep(0.4)
    if abs(b.waist) > 0.03 and not wf:
        b.move(T=max(1.5, abs(b.waist) / 0.2), waist=[0.0])
    b.note("右手收回", "升降回到原来的高度，右手沿来路收回到下垂")
    if abs(b.lift_now - cp["lift0"]) > 3:
        if b.dry:
            b.lift_to(cp["lift0"])
        else:
            b.c.lift(cp["lift0"], rate=30.0)
            time.sleep(0.4)
    for qq in cp["route"][-2::-1]:
        b.move(T=b.arm_T(SIDE, qq, 0.45, tmin=1.5), tol=0.15, **{SIDE: qq})
    t.st.pop("charge_pose", None)
    t.b.save()
    return "right arm back where it came from | lift %.0f" % b.lift_now


def where(t):
    b = t.b
    tip = b.cal.tip(SIDE, b.q(SIDE), b.waist)
    return "right fingertips at x %+.3f y %+.3f, %.3f m above the floor | lift %.0f | stored pose %s | port %s" % (
        tip[0], tip[1], _pelvis(b) + tip[2], b.lift_now, {k: v for k, v in (t.st.get("charge_pose") or {}).items() if k != "route"}, t.st.get("charge_port"))


def run(t, op, a):
    a = list(a)
    opt = {}
    for key in ("yaw", "tilt", "zp", "feel"):
        if key == "feel" and (key not in a or a.index(key) + 1 >= len(a)):
            continue
        if key == "feel":
            try:
                float(a[a.index(key) + 1])
            except ValueError:
                continue
        if key in a:
            i = a.index(key)
            opt[key] = float(a[i + 1])
            del a[i:i + 2]
    pos, rest = [], []
    for v in a:
        try:
            pos.append(float(v))
        except ValueError:
            rest.append(v)
    if op == "over":
        if len(pos) < 3:
            raise Fail("charge over X Y H [yaw DEG] [tilt DEG] [zp M]")
        return over(t, pos[0], pos[1], pos[2], opt.get("yaw", 0.0), opt.get("tilt", 0.0), opt.get("zp", ZP_ARM))
    if op == "nudge":
        if len(pos) < 2:
            raise Fail("charge nudge DX DY [DZ]  (mm)")
        return nudge(t, pos[0], pos[1], pos[2] if len(pos) > 2 else 0.0)
    if op == "lower":
        if not pos:
            raise Fail("charge lower MM [feel]")
        return lower(t, pos[0], (opt.get("feel") or 1.2) if ("feel" in rest or "feel" in opt) else False)
    if op == "raise":
        if not pos:
            raise Fail("charge raise MM")
        return raise_(t, pos[0])
    if op == "jaw":
        if not pos and "close" not in rest:
            raise Fail("charge jaw MM | charge jaw close")
        return jaw(t, "close" if "close" in rest else pos[0])
    if op == "away":
        return away(t)
    if op == "where":
        return where(t)
    if op == "waist":
        if not pos:
            raise Fail("charge waist RAD")
        return waist_(t, pos[0])
    if op == "px":
        if len(pos) < 3:
            raise Fail("charge px U V H")
        return px(t, pos[0], pos[1], pos[2])
    if op == "left":
        if not rest or rest[0] not in ("up", "down"):
            raise Fail("charge left up | charge left down")
        return left(t, rest[0])
    raise Fail("charge over X Y H [yaw DEG] [tilt DEG] [zp M] | nudge DX DY [DZ] | lower MM [feel] | raise MM | jaw MM | jaw close | waist RAD | px U V H | left up|down | away | where")
