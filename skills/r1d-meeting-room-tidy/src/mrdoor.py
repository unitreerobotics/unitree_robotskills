"""mrdoor - getting through the double door of the meeting room from the corridor (2026-11-25, operator's recipe: "左手用预备姿态，
左手摁下把手直接用左手推开一点，然后松开，伸右手推，边推边底盘走").

The door swings INTO the room, hinge of the right leaf on the robot's right. Verbs (all through `mr.sh door ...`):

  door look                 measure only: lidar fit of the door plane, the two frame edges, the seam (= middle). Kept in the
                            state as "doorway" (world frame: hinge point of the right leaf, direction into the room).
  door face [D] [LANE]      arms as they are; turn - drive - turn so that the waist axis stands D m (default 1.00) in front of
                            the door plane, LANE m left of the right frame edge (default: the middle of the right leaf),
                            square to the door. Measures again and prints what is left.
  door handle U V           after `view`: pixel of the MIDDLE OF THE LEVER of the right leaf -> where the line of sight meets
                            the plane 5 cm in front of the door. Kept as "door_handle" (metres from the hinge, height).
  door ready [D]            arms to INIT, lift so that the handle is a little above the pelvis, drive in to D (default 0.52),
                            left hand to the pre-position: fingers forward, closed, 4.5 cm above the lever, fingertips 9.5 cm
                            short of the door. Pictures wrist_pre (left wrist) and view. Result line WAITING.
  door press [DY DZ] [down MM] [push MM]
                            DY DZ mm (+ left, + up): correction read off wrist_pre. Fingers go in over the lever (tips 1.5 cm
                            short of the door), press it down (default 180 mm asked in 15 mm steps - the arm is soft, less
                            does not unlatch), optionally the BASE drives push mm forward (default 0: this door springs open
                            once the lever is down), hand lifts off, back to INIT. Pictures
                            wrist_over / wrist_down / wrist_push, door_down / door_push (head). Prints the door angle after.
  door open [M] [sweep RAD] right hand forward at handle height, base drives M m (default 0.55) in 10 cm pieces at 0.05 m/s
                            pushing the leaf; then the waist turns right (default -0.50) to sweep the leaf wide, and back.
  door angle                measure only: how far the right leaf stands open (lidar, against the kept door plane).

Leaving the room and switching the light off (2026-11-25 noon). The switch is on the corridor wall right of the right frame.
Operator: the light is the LEFT plate's two rockers ("稍微张开一下夹爪一下子把两个都摁了"); their UPPER half pressed = off,
lower half = on; the plate to the right of it is something else and is not touched.

  door out [M] [LANE]       from inside the room, arms down: turn to the open right half of the doorway (crossing LANE m left
                            of the right frame edge, default 0.46), drive out until the turning centre is M m (default 1.60)
                            beyond the door plane, turn to face the door again. Uses the kept doorway (odometry): only
                            right after coming in - the odometry drifts with every metre driven.
  door out [M] [LANE] map   the same after a patrol (2026-11-25 evening, NOT RUN ON THE ROBOT): a lidar fix on the map,
                            the doorway from its MAP coordinates (kept by `here door_in` right after coming in), the turn,
                            then the lidar looks along the way out, turns onto the line with the most room and refuses
                            to drive when a side has less than 3 cm; in the corridor the doorway is measured again.
                            `door_in` is only an example name for the place you marked in the doorway yourself (with
                            `mark <name>`); the package knows no place of that name.
  door in / here / fix / leaf / cpre left / cgrip / cpull / crel / close
                            closing the door from the doorway: described further down, before `measure_open`.
  door sw U V               after `view`: pixel of the SEAM BETWEEN THE TWO ROCKERS of the left plate, in their upper half
                            -> where the line of sight meets the wall (lidar fit of the wall low down round that spot,
                            taken as plumb). Kept as "door_sw" (world point, height above the floor, wall direction).
  door swready [D] [gap MM] [pre MM] [up DEG] [left MM]
                            arms to INIT, lift so that the switch is about 10 cm above the pelvis, stand D (default 0.50)
                            from the wall with the switch 0.20 m right of the waist axis, square to the wall; right hand:
                            fingers forward and pitched up (default 25 deg), jaws level and open by gap (default 25 mm), wrist camera
                            on top, fingertips pre (default 60) mm short of the wall. Pictures wrist_pre (RIGHT wrist) and
                            view. Result line WAITING.
  door swpress [DY DZ] [deep MM] | [DY DZ] depth MM [stay]
                            DY DZ mm (+ left, + up) read off wrist_pre. Forward in 10 mm steps, the settled error printed
                            after each; from the step where the error shows the touch, deep (default 30) mm more are asked
                            (the arm is soft). Pictures wrist_deep / sw_deep at the deepest point, straight back out, INIT.
                            depth MM: exactly that far, no touch logic. stay: the hand stays there (WAITING) and the next
                            swpress goes on from that place - look, step, look.

Everything is a first version of 2026-11-25; the notes of what was tried on the robot and what happened are kept with
the run records of the site, not in this file.
"""
import math
import os
import time

import numpy as np

import mrarm
import mrlib as L
from mrlib import Fail

WAIST_O = 0.0592             # the waist axis is this far ahead of the turning centre (same number as mr.py)
OFF_LEVER = 0.05             # the middle of the lever stands this far in front of the door leaf (read off the photo, not measured)


def R2(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _scan(sec):
    f = os.environ.get("MR_DOOR_SCAN")                      # offline: a saved scan (a .npy file, not part of the package)
    if f:
        p = np.load(f).astype(float)
    else:
        import mrmap
        p = mrmap._scan(sec).copy()
    p[:, 0] -= WAIST_O                                      # P frame (origin on the waist axis), z = above the floor
    return p


def _profile(q, a, k):
    """door line x = a + k y -> (n, t, dist, bins): n into the door, t to the left, bins {i: (median mm in front, count)}
    in 2 cm steps of s (metres to the left of the foot of the waist axis on the line)"""
    nrm = math.hypot(1.0, k)
    n, t, dist = np.array([1.0, -k]) / nrm, np.array([k, 1.0]) / nrm, a / nrm
    s = q[:, :2] @ t
    d = dist - q[:, :2] @ n
    ok = np.abs(d) < 0.30
    idx = np.round(s[ok] / 0.02).astype(int)
    dd = d[ok]
    bins = {}
    order = np.argsort(idx)
    idx, dd = idx[order], dd[order]
    cut = np.flatnonzero(np.diff(idx)) + 1
    for g_i, g_d in zip(np.split(idx, cut), np.split(dd, cut)):
        if len(g_d) >= 6:
            bins[int(g_i[0])] = (float(np.median(g_d)), len(g_d))
    return n, t, dist, bins, s, d


def _edge(bins, step):
    """walk from s = 0 along the door until the frame (a step toward the robot), a recess, or nothing -> (s_edge, kind)"""
    gap, i = 0, 0
    while abs(i) < 130:
        i += step
        b = bins.get(i)
        if b is None:
            gap += 1
            if gap >= 4:
                return (i - step * 3.5) * 0.02, "nothing beyond (open space)"
            continue
        gap = 0
        if b[0] > 0.022:
            return (i - step * 0.5) * 0.02, "frame"
        if b[0] < -0.06:
            return (i - step * 0.5) * 0.02, "recess"
    return i * 0.02, "not found"


def measure(t, sec=2.5, quiet=False):
    b = t.b
    p = _scan(sec)
    q = p[(p[:, 0] > 0.25) & (p[:, 0] < 3.5) & (np.abs(p[:, 1]) < 2.6) & (p[:, 2] > 0.08) & (p[:, 2] < 0.45)]
    c = q[np.abs(q[:, 1]) < 0.35]
    if len(c) < 200:
        raise Fail("the lidar has only %d points straight ahead near the floor - is the robot facing the door?" % len(c))
    a, k = float(np.percentile(c[:, 0], 30)), 0.0
    sel = np.abs(q[:, 1]) < 0.9
    for tol in (0.15, 0.06, 0.03, 0.02):
        m = sel & (np.abs(q[:, 0] - (a + k * q[:, 1])) < tol)
        if m.sum() < 150:
            raise Fail("no flat door ahead in the lidar points (%d fit)" % m.sum())
        k, a = [float(v) for v in np.polyfit(q[m, 1], q[m, 0], 1)]
    for _ in range(2):                                      # edges, then the plane again from the leaves alone
        n, tl, dist, bins, s, d = _profile(q, a, k)
        sr, kr = _edge(bins, -1)
        sl, kl = _edge(bins, +1)
        m = (s > sr + 0.04) & (s < sl - 0.04) & (np.abs(d) < 0.03)
        if m.sum() < 150:
            break
        k, a = [float(v) for v in np.polyfit(q[m, 1], q[m, 0], 1)]
    n, tl, dist, bins, s, d = _profile(q, a, k)
    sr, kr = _edge(bins, -1)
    sl, kl = _edge(bins, +1)
    m = (s > sr + 0.04) & (s < sl - 0.04) & (np.abs(d) < 0.03)
    rms = float(np.sqrt(np.mean(d[m] ** 2))) if m.sum() else 0.0
    W = sl - sr
    o, yaw = t.pose()
    hinge_P = dist * n + sr * tl
    r = {"hinge": [float(v) for v in t.P2W(hinge_P)], "yaw": float(yaw + math.atan2(n[1], n[0])), "width": float(W),
         "leaf": float(W / 2), "kinds": [kr, kl], "t": time.time(),
         "now": {"dist": float(dist), "lane": float(-sr), "skew": float(math.atan2(n[1], n[0])), "rms": rms}}
    if not quiet:
        print("  door plane %.3f m ahead of the waist axis | robot turned %+.1f deg from square (+ = turn left to square up) | rms %.0f mm, %d points" % (
            dist, math.degrees(math.atan2(n[1], n[0])), rms * 1000, int(m.sum())), flush=True)
        print("  right edge %.3f m to the right (%s) | left edge %.3f m to the left (%s) | opening %.3f m -> each leaf %.3f m, seam %.3f m to the left" % (
            -sr, kr, sl, kl, W, W / 2, sr + W / 2), flush=True)
    return r


def _door_P(t):
    """the kept doorway in the present P frame -> (hinge_P, n_P, tl_P, leaf)"""
    dw = t.st.get("doorway")
    if not dw:
        raise Fail("no door measured - door look first")
    o, a = t.pose()
    y = dw["yaw"] - a
    n = np.array([math.cos(y), math.sin(y)])
    return t.W2P(dw["hinge"]), n, np.array([-n[1], n[0]]), float(dw["leaf"])


def look(t):
    r = measure(t)
    if not 1.3 < r["width"] < 2.2:
        print("  WARNING: the opening between the two edges is %.2f m, a double door should give 1.6-1.9 - the doorway is NOT kept" % r["width"], flush=True)
        return "door plane %.2f m ahead | edges not understood (see above)" % r["now"]["dist"]
    t.st["doorway"] = r
    return "door %.2f m ahead | robot %.2f m left of the right edge (leaf %.2f m wide) | %+.1f deg from square" % (
        r["now"]["dist"], r["now"]["lane"], r["leaf"], math.degrees(r["now"]["skew"]))


def face(t, D=1.0, lane=None, remeasure=True):
    b = t.b
    if remeasure and not t.st.get("doorway"):
        look(t)
    hinge, n, tl, leaf = _door_P(t)
    lane = leaf / 2 if lane is None else float(lane)
    tgt = hinge + lane * tl - (float(D) + WAIST_O) * n + np.array([WAIST_O, 0.0])        # where the turning centre goes, P axes from the centre
    fx, fy = float(tgt[0]), float(tgt[1])
    dist = math.hypot(fx, fy)
    sq = math.atan2(n[1], n[0])
    print("  to stand %.2f m in front of the door, %.2f m left of the right edge: %.2f m ahead, %+.2f m to the left; square is %+.1f deg" % (
        D, lane, fx, fy, math.degrees(sq)), flush=True)
    if dist <= 0.06:                                         # already at the spot: square up only (2026-12-03: standing at
        if abs(sq) > 0.012:                                  # 0.52 m, `door ready 0.52` asked for a spot 0.00 ahead /
            b.turn(sq)                                       # +0.03 aside and was refused as "too much sideways")
        print("  already at the spot: squared up only", flush=True)
    elif abs(fy) < 0.03:                                     # straight in or out, then square
        b.note("走到门前", "对着右扇门中间，离门 %.2f m，站正" % D)
        b.drive(fx)
        if abs(sq) > 0.012:
            b.turn(sq)
    elif dist > 0.025:
        if fx < 0.05 or abs(fy) > 0.7 * fx:
            raise Fail("that spot is %.2f m ahead and %+.2f m to the side - too much sideways for one leg: `drive -0.5` first, then again" % (fx, fy))
        a1 = math.atan2(fy, fx)
        b.note("走到门前", "对着右扇门中间，离门 %.2f m，站正" % D)
        b.turn(a1)
        b.drive(dist)
        b.turn(wrap(sq - a1))
    elif abs(sq) > 0.012:
        b.turn(sq)
    t.leave()
    if b.dry or not remeasure:
        return "at the spot (not measured again)"
    old = dict(t.st["doorway"])
    r = measure(t)
    if 1.3 < r["width"] < 2.2:
        t.st["doorway"] = r
    else:                                                   # edges not seen from here: keep the old doorway, report the plane only
        t.st["doorway"] = old
        print("  edges not seen from here - keeping the doorway measured before", flush=True)
    return "door %.3f m ahead (asked %.2f) | %.3f m left of the right edge (asked %.2f) | %+.1f deg from square" % (
        r["now"]["dist"], D, r["now"]["lane"], lane, math.degrees(r["now"]["skew"]))


def handle(t, u, v):
    b = t.b
    hinge, n, tl, leaf = _door_P(t)
    V = b.view()
    u, v = float(u), float(v)
    pa = V.rect_to_P(np.array([u]), np.array([v]), np.array([20.0]))[0]
    pb = V.rect_to_P(np.array([u]), np.array([v]), np.array([60.0]))[0]
    c = float(n @ hinge) - OFF_LEVER
    den = float(n @ (pb - pa)[:2])
    if abs(den) < 1e-6:
        raise Fail("the line of sight runs along the door")
    k = (c - float(n @ pa[:2])) / den
    p = pa + k * (pb - pa)
    s = float((p[:2] - hinge) @ tl)
    zf = float(p[2] + L.PELVIS_Z0 + b.lift_now / 1000.0)
    t.st["door_handle"] = {"s": s, "z": zf}
    return "lever %.3f m left of the right edge (%.3f m right of the seam) | %.3f m above the floor | now at x %.2f y %+.2f (P)" % (
        s, leaf - s, zf, p[0], p[1])


def _soft(b, T, **tg):
    """a move that is allowed not to arrive (pressing on the lever / the door): -> largest settled error (rad)"""
    tg = {k: [float(x) for x in np.atleast_1d(v)] for k, v in tg.items()}
    if b.dry:
        b.move(T=T, **tg)
        return 0.0
    Tm = b.c.move(T=T, wait=False, **tg)
    time.sleep(float(Tm or T) + 0.35)
    bad = b.faults()
    if bad:
        b.c.call("stop")
        raise Fail(f"MOTOR FAULT {bad} - stopped")
    s = b.state()
    return max(float(np.abs(np.atleast_1d(s["q_raw"][g]) - np.array(tg[g])).max()) for g in tg if not g.startswith("grip_"))      # a jaw asked shut on something never arrives


def _rot(ax, a, v):
    ax = np.asarray(ax, float) / np.linalg.norm(ax)
    return v * math.cos(a) + np.cross(ax, v) * math.sin(a) + ax * float(ax @ v) * (1 - math.cos(a))


def _hand_pose(A, side, p, n, other=None, combos=((0.0, 0.72), (0.0, 0.0), (0.2, 0.72), (0.2, 0.0)), init_first=False):
    """fingers forward along the door normal (or turned inward a little), closed jaws rolled the way INIT has them
    (41 deg) or level, wrist camera on top - whatever is nearest to INIT and not at the wrist pitch limit.
    MEASURED offline 2026-11-25: with the target 10 cm above the pelvis the fingertips get to x 0.59; lower, only 0.52-0.55.
    -> (q, X, Y) or raise"""
    best, why = None, ""
    sg = -1.0 if side == "left" else 1.0                     # inward = toward the middle of the body
    for psi, roll in combos:
        X2 = R2(sg * psi) @ np.asarray(n, float)[:2]
        X = np.array([X2[0], X2[1], 0.0])
        Y = _rot(X, -sg * roll, np.cross([0.0, 0.0, 1.0], X))
        # init_first (light switch): also the answer grown from INIT itself - the posture table's first answer can be a
        # wound-up one (offline 2026-11-25: 1.4 rad from INIT where 0.8 does it)
        for seeds in ([[mrarm.INIT[side]]] if init_first else []) + [A.seeds(side, p, X, Y, n=3) + [mrarm.INIT[side]]]:
            q, info = A.ik(side, p, X, Y, seeds, clear=0.0, other=other, pos_tol=0.008, ang_tol=8.0, zdir=[0.0, 0.0, 1.0])
            if q is None:
                why = info
                continue
            if abs(q[5]) > 0.66:
                why = "wrist pitch at its limit"
                continue
            cost = float(np.abs(q - np.array(mrarm.INIT[side])).max())
            if best is None or cost < best[0] - 0.05:
                best = (cost, q, X, Y, psi, roll)
    if best is None:
        raise Fail(f"the {side} hand cannot get there ({why})")
    print("  %s hand: fingers turned %.0f deg inward, jaws rolled %.0f deg | largest joint step from INIT %.2f rad | joints %s" % (
        side, math.degrees(best[4]), math.degrees(best[5]), best[0], np.round(best[1], 2).tolist()), flush=True)
    return best[1], best[2], best[3]


def _line(A, side, q0, p0, steps, X, Y, other=None):
    """joint postures along a chain of fingertip steps (each from the one before, same hand orientation)"""
    out, q, p = [], np.asarray(q0, float), np.asarray(p0, float)
    for dp in steps:
        p = p + np.asarray(dp, float)
        q2, info = A.ik(side, p, X, Y, [q], clear=0.0, other=other, pos_tol=0.008, ang_tol=8.0, fixed_sign=True, ref=q, near=0.7)
        if q2 is None:
            raise Fail("the %s hand cannot follow the planned line at x %.2f y %+.2f z %+.2f (%s)" % (side, p[0], p[1], p[2], info))
        out.append((q2, p.copy()))
        q = q2
    return out


def _handle_P(t):
    hd = t.st.get("door_handle")
    if not hd:
        raise Fail("no handle pointed at - view, then door handle U V")
    hinge, n, tl, leaf = _door_P(t)
    xy = hinge + hd["s"] * tl
    z = hd["z"] - (L.PELVIS_Z0 + t.b.lift_now / 1000.0)
    return np.r_[xy, z], np.r_[n, 0.0], np.r_[tl, 0.0]


def ready(t, D=0.52):
    b = t.b
    hd = t.st.get("door_handle")
    if not hd:
        raise Fail("no handle pointed at - view, then door handle U V")
    b.note("准备开门", "双臂抬到预备姿态，走到门前 %.2f m，左手停在把手上方" % D)
    t.arms_home()
    want = float(np.clip((hd["z"] - 0.10 - L.PELVIS_Z0) * 1000.0, 20.0, 820.0))      # the handle 10 cm above the pelvis: most reach forward
    if abs(b.lift_now - want) > 15:
        b.lift_to(want)
    res = face(t, D)
    print("  " + res, flush=True)
    H, n, tl = _handle_P(t)
    A = mrarm.Arms(b.cal, None, None, b.waist)
    other = A.spheres("right", b.q("right"))
    p_pre = H - 0.095 * n + np.array([0.0, 0.0, 0.045])            # H lies on the door leaf
    q, X, Y = _hand_pose(A, "left", p_pre, n[:2], other)
    b.gaze(H)
    b.set_grip("left", 0.5, T=0.3)
    t.go_arm("left", q, A, speed=0.6)
    t.st["door_press"] = {"p": p_pre.tolist(), "q": q.tolist(), "X": X.tolist(), "Y": Y.tolist(), "odom": list(b.state()["odom"][:3])}
    b.peek("wrist_pre", src="wrist_left")
    try:
        t.view()
    except Exception as e:  # noqa: BLE001
        print("  view failed:", e, flush=True)
    return "WAITING | left fingertips 9.5 cm short of the door, 4.5 cm above the lever as pointed | look at wrist_pre and view, then: door press [DY DZ mm]"


def press(t, dy=0.0, dz=0.0, down=180.0, push=0.0):
    """MEASURED 2026-11-25 (first try): standing 0.55 m from the door the left fingertips get only about 4 cm past the
    pre-position plane - pushing the door with the ARM (25 mm) left it latched. The push is therefore the BASE: the
    fingers hold the lever down and the base drives `push` mm forward (the fingertips, 1.5 cm short of the leaf, take
    the door along).
    MEASURED 2026-11-25 (on the robot, operator watching): the arm is soft. Asked 60 / 110 mm down, the lever went down "a
    little" and the door stayed latched (settled error only 0.02 rad). Asked 180 mm: the error rose to 0.07 rad at 120 mm,
    the lever went all the way, the door sprang open 12 deg by itself ("压到位一碰就开了") and the error fell back. So the
    default is 180 mm down and NO base push."""
    b = t.b
    dp = t.st.get("door_press")
    if not dp:
        raise Fail("door ready first")
    # 2026-12-02: x and y only. The odometry HEADING is the torso IMU and drifts while the robot stands still (controller log
    # 15:33:37-15:34:02: +7.5 deg in 25 s, base speed 0, 20 such drifts that day) - it refused the press, and the door ready
    # sent again turned the base by the drift. x / y are the wheel speed integrated: they do not move while the base stands.
    if np.abs(np.array(b.state()["odom"][:2]) - np.array(dp["odom"][:2])).max() > 0.03:
        raise Fail("the base moved since door ready - door ready again")
    H, n, tl = _handle_P(t)
    A = mrarm.Arms(b.cal, None, None, b.waist)
    other = A.spheres("right", b.q("right"))
    X, Y = np.array(dp["X"]), np.array(dp["Y"])
    up = np.array([0.0, 0.0, 1.0])
    p0 = np.array(dp["p"])
    nd = int(max(1, round(down / 15.0)))
    q_pre = np.array(dp.get("q") or b.q("left"), float)      # the pre pose the ready saved (the plan starts there)
    last, dy_used = None, dy
    for c in (dy, dy + 10.0, dy - 10.0):                     # 2026-12-03: DY -8 was refused by its own planned line
        try:                                                 # ("off by 7 mm"); DY -19 planned and the door opened
            steps = [c / 1000.0 * tl + dz / 1000.0 * up, 0.080 * n] + [-(down / 1000.0 / nd) * up] * nd
            way = _line(A, "left", q_pre, p0, steps, X, Y, other)
            dy_used = c
            break
        except Fail as ex:
            last = ex
    else:
        raise Fail("%s - the lever point is too far to the side to reach it: point the lever again on a fresh picture "
                   "(view, then door handle U V), then door ready and press" % last)
    if abs(dy_used - dy) > 0.5:
        print("  the line as asked was refused: planned with DY %.0f mm instead of %.0f" % (dy_used, dy), flush=True)
    print("  planned: in over the lever, %d steps down (%.0f mm), then the base %.0f mm forward | largest joint step from INIT %.2f rad | lowest posture %s" % (
        nd, down, push, max(float(np.abs(q - np.array(mrarm.INIT["left"])).max()) for q, _ in way), np.round(way[-1][0], 2).tolist()), flush=True)
    if not b.dry and float(np.abs(np.array(b.q("left")) - q_pre).max()) > 0.15:
        # a second press (the first one did not open the door): the hand went back to INIT after it - put it back at
        # the pre pose before pressing, there is no `door ready` needed for this
        print("  the left hand is not at the pre pose: going back there first", flush=True)
        t.go_arm("left", q_pre, A, speed=0.6)
    b.note("压下门把手", "左手指尖伸到把手上方，往下压 %.0f mm，压住，底盘往前 %.0f mm 把门顶开一条缝" % (down, push))
    b.gaze(H)
    if abs(dy) + abs(dz) > 0.5:
        b.move(T=0.8, tol=0.08, left=way[0][0])
    e = _soft(b, 1.6, left=way[1][0])
    print("  over the lever: settled error %.3f rad" % e, flush=True)
    b.peek("wrist_over", src="wrist_left")
    for i in range(nd):
        e = _soft(b, 0.5, left=way[2 + i][0])
        print("  down %3.0f mm: settled error %.3f rad" % ((i + 1) * down / nd, e), flush=True)
    b.peek("wrist_down", src="wrist_left")
    b.peek("door_down", src="head")
    q_hold = way[-1][0]
    moved, why = 0.0, ""
    if push > 1.0:
        try:
            moved = b.drive(push / 1000.0, v=0.04)
        except Fail as ex:
            why = str(ex)
        if not b.dry:
            time.sleep(0.3)
            print("  base drove %.3f m with the lever held down | left arm pushed back by %.3f rad%s" % (
                moved, float(np.abs(b.q("left") - q_hold).max()), (" | " + why) if why else ""), flush=True)
    b.peek("wrist_push", src="wrist_left")
    b.peek("door_push", src="head")
    b.note("松开门把手", "左手抬起、收回到预备姿态")
    _soft(b, 1.0, left=way[1][0])
    _soft(b, 1.2, left=way[0][0])
    t.go_arm("left", np.array(mrarm.INIT["left"]), A, speed=0.6)
    r = _leaf_scan(t)
    deg = r[1] if (r and r[0] == "deg") else None
    if deg is not None and deg < 3.0:
        # 2026-12-03: the lever went down (180 mm) but the leaf stayed shut (1 deg); the press was popped, the next
        # press was refused with "door ready first" and a re-ready was refused too. Keep the press armed: the next
        # `door press` puts the hand back at the lever by itself.
        t.st["door_press"] = dp
        msg = ("pressed, base pushed %.3f m%s | %s | THE DOOR DID NOT OPEN: press again with `door press %+.0f 0 down %.0f push %.0f` "
               "- the hand goes back to the lever by itself, `door ready` is NOT needed" % (
                   moved, (" (" + why + ")") if why else "", angle(t), dy_used, min(220.0, down + 20.0), max(push, 5.0)))
    else:
        t.st.pop("door_press", None)
        msg = "pressed, base pushed %.3f m%s | " % (moved, (" (" + why + ")") if why else "") + angle(t)
    t.leave()
    try:
        t.view()
    except Exception as ex:  # noqa: BLE001
        print("  view failed:", ex, flush=True)
    return msg


def _leaf_scan(t):
    """numeric version of angle(): ("deg", degrees, n_points, gap_m) | ("few", n_points) | None when it cannot measure"""
    hinge, n, tl, leaf = _door_P(t)
    if t.b.dry and not os.environ.get("MR_DOOR_SCAN"):
        return None
    p = _scan(1.5)
    q = p[(p[:, 2] > 0.08) & (p[:, 2] < 0.45)]
    s = (q[:, :2] - hinge) @ tl
    d = (q[:, :2] - hinge) @ n                                # + = behind the door plane (into the room)
    m = (s > 0.06) & (s < leaf - 0.03) & (d > -0.05) & (d < leaf + 0.05) & (np.hypot(s, d) < leaf + 0.03)
    if m.sum() < 40:
        return ("few", int(m.sum()))
    ang = float(np.median(np.degrees(np.arctan2(d[m], s[m]))))
    far = m & (s > 0.6 * leaf)
    gap = float(np.median(d[far])) if far.sum() > 10 else float("nan")
    return ("deg", ang, int(m.sum()), gap)


def angle(t):
    """how far the right leaf stands open: lidar points near the floor against the kept door plane"""
    r = _leaf_scan(t)
    if r is None:
        return "door angle not measured (dry)"
    if r[0] == "few":
        return "right leaf: only %d lidar points on it (open wide, or hidden)" % r[1]
    return "right leaf open about %.0f deg (median of %d points; %.0f mm behind the door plane near the seam)" % (r[1], r[2], r[3] * 1000)


def open_(t, M=0.55, sweep=-0.50):
    b = t.b
    hd = t.st.get("door_handle") or {"z": 1.0}
    hinge, n, tl, leaf = _door_P(t)
    A = mrarm.Arms(b.cal, None, None, b.waist)
    if b.arms_hanging():
        t.arms_home()
    z = hd["z"] - (L.PELVIS_Z0 + b.lift_now / 1000.0)
    plane = float(n @ hinge)                                  # door plane this far ahead of the waist axis
    x, yr = 0.55, -0.08                                       # well ahead of the body and near its middle: farther from the hinge
    p = np.array([x, yr, z])
    other = A.spheres("left", b.q("left"))
    q, X, Y = _hand_pose(A, "right", p, n, other)
    print("  right fingertips to x %.2f y %+.2f (door plane %.2f ahead; %.2f m from the hinge)" % (x, yr, plane, float((p[:2] - hinge) @ tl)), flush=True)
    b.note("右手推门", "右手伸到身前顶住门扇，底盘慢慢往前走 %.2f m，边走边推" % M)
    b.gaze(p)
    b.set_grip("right", 0.5, T=0.3)
    e = _soft(b, max(1.5, b.arm_T("right", q, 0.6)), right=q)
    print("  right hand out: settled error %.3f rad" % e, flush=True)
    done, why = 0.0, ""
    while done < M - 0.008:                                   # (was 1e-6: a remainder under 4 mm is not driven and the loop never ended, 2026-11-25)
        step = min(0.10, M - done)
        try:
            done += b.drive(step, v=0.05)
        except Fail as ex:
            why = str(ex)
            break
        if b.dry:
            continue
        if b.faults():
            b.c.call("stop")
            raise Fail(f"MOTOR FAULT {b.faults()} - stopped")
        time.sleep(0.3)
        e = float(np.abs(b.q("right") - q).max())
        print("  drove %.2f m | right arm pushed back by %.3f rad" % (done, e), flush=True)
        if e > 0.12:
            why = "the door pushes the right arm back by %.2f rad" % e
            break
    b.peek("door_pushed", src="head")
    if why:
        return "drove %.2f of %.2f m | STOPPED: %s | right hand still out - look at the picture" % (done, M, why)
    if abs(sweep) > 0.02:
        b.note("把门扇拨开", "腰向右转，右手把门扇往墙那边推开")
        e = _soft(b, max(1.5, abs(sweep) / 0.25), waist=[float(np.clip(sweep, -0.55, 0.55))])
        print("  waist at %.2f: settled error %.3f rad | right arm pushed back by %.3f rad" % (b.waist, e, float(np.abs(b.q("right") - q).max())), flush=True)
        b.peek("door_swept", src="head")
        _soft(b, max(1.5, abs(sweep) / 0.25), waist=[0.0])
    t.go_arm("right", np.array(mrarm.INIT["right"]), A, speed=0.6)
    t.leave()
    try:
        t.view()
    except Exception as ex:  # noqa: BLE001
        print("  view failed:", ex, flush=True)
    return "pushed %.2f m with the right hand, swept the waist to %.2f and back | look at the picture: is the leaf clear of the robot's right side?" % (done, sweep)


# ---------------------------------------------------------------- out of the room, light switch (2026-11-25 noon)
SW_HAND_LEFT = 0.030         # 2026-11-30: the right hand goes this far to the LEFT of the pointed switch. MEASURED on every press so
                             # far: the pre-position stood to the right of the seam and the press needed DY +45 / +80 (11-25),
                             # +65 (11-26 night), +65 / +31 (11-27 night), +30 (11-30; operator: "没有正对" "没有对准两个按键").
                             # The smallest of them is built in; the rest is still read off the wrist picture. Cause not found.
SW_Y = -0.20                 # where the switch stands for the press: this far to the left of the waist axis (= in front of the right shoulder)


OUT_NEED = 0.03              # `door out map`: room the lidar must see on either side of the body on the line out (mrnav.lane, which
#                              takes the hanging arms as 0.27 m to a side; `squeeze` asks 0.03). MEASURED 2026-11-25 22:48, first run on
#                              the robot: the door with the right leaf as the operator had opened it leaves 68 / 70 mm (its lever
#                              stands out at 0.92 m) - it was 0.10 here and the verb refused a doorway that squeeze and
#                              `door in` had passed three times that evening.
OUT_Z = 0.08                 # ... from lidar points this far above the floor (the band the door frames are measured in)
MAP_AGE = 1800.0             # a doorway measured longer ago than this is not put into the map frame (the odometry it is kept in drifts;
#                              the map only has to bring the robot roughly in front of the doorway - the line out is the lidar's)


def keep_map(t):
    """the kept doorway into the MAP frame. Called by `here NAME` right after the lidar has confirmed the place (mr.py), so
    with a fresh map correction. Kept only when the doorway was measured within MAP_AGE and the robot stands in the room
    just inside it (= the moment after coming in through the door). -> a line to print, or None when nothing was kept.
    WHY (2026-11-25, review): `door out` drives by the doorway kept in the ODOMETRY frame. Measured: the odometry is
    off by 1-5 cm and 0.1-1 deg per 1-2 m driven and its heading drifts while the robot stands; after a patrol round
    the table the kept doorway is somewhere else, the opening is 0.80 m and the robot 0.70 m. NOT RUN ON THE ROBOT."""
    import mrmap
    dw, m = t.st.get("doorway"), t.st.get("map")
    if not dw or not m or abs(t.b.waist) > 0.03:
        return None
    age = time.time() - float(dw.get("t", 0.0))
    if age > MAP_AGE:
        return None
    hinge, n, tl, leaf = _door_P(t)
    inside, lane = -float(n @ hinge), -float(hinge @ tl)
    if not (0.30 < inside < 2.0 and -0.3 < lane < 1.2):
        return None
    T = m["T"]
    new = {"hinge": [float(v) for v in mrmap.odom2map(T, dw["hinge"])], "yaw": float(wrap(float(dw["yaw"]) + float(T[0]))),
           "leaf": float(dw.get("leaf", C_LEAF)), "width": float(dw.get("width", 2 * C_LEAF)), "t": time.time(), "age": float(age)}
    old = t.st.get("doorway_map")
    t.st["doorway_map"] = new
    msg = "doorway kept in the map frame: right frame edge at map x %.2f y %+.2f, into the room %+.0f deg (measured %.0f s ago)" % (
        new["hinge"][0], new["hinge"][1], math.degrees(new["yaw"]), age)
    if old:
        d = math.hypot(new["hinge"][0] - old["hinge"][0], new["hinge"][1] - old["hinge"][1])
        msg += " | the one kept before was %.0f cm, %+.1f deg from this%s" % (
            100 * d, math.degrees(wrap(new["yaw"] - old["yaw"])), " - MORE THAN 10 cm / 5 deg: one of the two is wrong" if d > 0.10 or abs(wrap(new["yaw"] - old["yaw"])) > math.radians(5.0) else "")
    return msg


def _doorway_from_map(t):
    """`door out map`: a lidar fix now, then the doorway from its MAP coordinates back into the odometry frame of this moment"""
    import mrmap
    dm, m = t.st.get("doorway_map"), t.st.get("map")
    if not dm or not m:
        raise Fail("no doorway kept in the map frame - it is kept by `here door_in` right after coming in through the door. Without it: door out (by the odometry, only right after coming in), or turn 180 + squeeze")
    o, a = t.pose()
    T = m["T"]
    if not t.b.dry:
        r = mrmap.localize([float(o[0]), float(o[1]), a], L.DATA)
        if not r.get("ok"):
            raise Fail("the lidar does not find the robot on the map here (rms %.3f m, %.0f%% matched) - go door_in, here door_in, then again" % (r.get("rms", 0.0), 100 * r.get("frac", 0.0)))
        was = mrmap.odom2map(T, [float(o[0]), float(o[1]), a])
        T = m["T"] = [float(v) for v in r["T"]]
        print("  lidar fix: robot at map x %.2f y %+.2f heading %+.0f deg (the odometry was off by %.0f cm, %+.1f deg; rms %.3f m, %.0f%% matched)" % (
            r["pose"][0], r["pose"][1], math.degrees(r["pose"][2]), 100 * math.hypot(r["pose"][0] - was[0], r["pose"][1] - was[1]),
            math.degrees(wrap(r["pose"][2] - was[2])), r.get("rms", 0.0), 100 * r.get("frac", 0.0)), flush=True)
    old = t.st.get("doorway") or {}
    new = dict(old)
    new.update(hinge=[float(v) for v in mrmap.map2odom(T, dm["hinge"])], yaw=float(wrap(float(dm["yaw"]) - float(T[0]))),
               leaf=float(dm["leaf"]), width=float(dm["width"]), t=time.time(), kinds=["map", "map"])
    if old.get("hinge"):
        print("  doorway from the map: %.0f cm, %+.1f deg from where the odometry had kept it" % (
            100 * math.hypot(new["hinge"][0] - old["hinge"][0], new["hinge"][1] - old["hinge"][1]), math.degrees(wrap(new["yaw"] - float(old["yaw"])))), flush=True)
    t.st["doorway"] = new


def _out_line(t, m):
    """`door out map`, after the turn toward the doorway: what the lidar sees NOW on the way out (no map, no odometry -
    mrnav.lane, the same measure `squeeze` aims by). Turns onto the line with the most room when that is another one,
    looks again, and ends the verb before any driving when a side has less than OUT_NEED."""
    import mrmap
    import mrnav
    b = t.b
    turned = 0.0
    for k in range(3):
        pb = mrmap._scan(1.5)
        r = mrnav.lane(pb[pb[:, 2] > OUT_Z], m)
        print("  lidar, the %.2f m out: going straight leaves left %.0f mm, right %.0f mm | the line with the most room is %+.1f deg from here and leaves %.0f / %.0f mm" % (
            m, 1000 * min(r["left0"], 9), 1000 * min(r["right0"], 9), math.degrees(r["theta"]), 1000 * min(r["left"], 9), 1000 * min(r["right"], 9)), flush=True)
        if max(r["left"], r["right"]) > 8.0:
            raise Fail("the lidar sees no doorway on this line (one side is open for %.2f m ahead) - the robot is not facing the open half of the door: go door_in, here door_in, door out map again" % m)
        if r["clear"] < OUT_NEED:
            raise Fail("not driving out: the best line through the doorway leaves %.0f mm on the left and %.0f mm on the right (need %.0f) - is the right leaf open all the way, is something in the doorway or just outside it?" % (
                1000 * r["left"], 1000 * r["right"], 1000 * OUT_NEED))
        if r["clear0"] >= r["clear"] - 0.015:
            return turned                                     # the present heading is within 1.5 cm of the best
        if abs(turned + r["theta"]) > math.radians(12.0):
            raise Fail("the line with the most room is %+.0f deg from where the map has the doorway - not driving out. go door_in, here door_in, then again" % math.degrees(turned + r["theta"]))
        turned += b.turn(r["theta"], w=0.12)
    raise Fail("not lined up with the doorway in 3 tries (straight leaves %.0f mm) - not driving out" % (1000 * r["clear0"]))


def out(t, M=1.60, lane=0.46, by_map=False):
    b = t.b
    if by_map:
        t.arms_walk()                                         # waist straight, arms down: the lidar fix and the line out are taken like this
        _doorway_from_map(t)
    hinge, n, tl, leaf = _door_P(t)
    inside = -float(n @ hinge)                                # waist axis this far beyond the door plane, in the room
    if inside < 0.30:
        raise Fail("by the kept doorway the robot is not inside the room (%.2f m beyond the door plane)" % inside)
    C = np.array([-WAIST_O, 0.0])
    v = hinge + float(lane) * tl - C
    d1, a1 = float(np.linalg.norm(v)), math.atan2(v[1], v[0])
    if by_map and d1 > 2.0:
        raise Fail("the doorway is %.2f m away - door out map starts within 2 m of it: go door_in first" % d1)
    print("  the door plane is %.2f m away, the robot stands %.2f m left of the right frame edge | turn %+.0f deg, drive %.2f m (crossing %.2f m left of the edge, %.2f m beyond the door)" % (
        inside, float((C - hinge) @ tl), math.degrees(a1), d1 + M, lane, M), flush=True)
    b.note("出门", "双臂下垂，转身对着开着的右半扇门洞，直行到走廊里，再转回来面对门")
    t.arms_walk()
    b.turn(wrap(a1))
    if by_map and not b.dry:
        _out_line(t, d1 + float(M))
    done = b.drive(d1 + float(M))
    hinge, n, tl, leaf = _door_P(t)
    b.turn(wrap(math.atan2(n[1], n[0])))
    t.leave()
    seen = ""
    if by_map and not b.dry:
        try:                                                  # in the corridor, facing the door: the doorway as the lidar has it now
            t.st["doorway"] = measure_open(t)
            seen = " | measured again from the corridor (lidar)"
        except Fail as ex:
            seen = " | NOT measured again from the corridor (%s) - door fix once the robot faces the door" % str(ex)[:90]
    hinge, n, tl, leaf = _door_P(t)
    return "drove %.2f m | %s: door plane %.2f m ahead of the waist axis, robot %.2f m left of the right frame edge, %+.1f deg from square%s" % (
        done, "by the lidar" if "measured again" in seen and "NOT" not in seen else "by the map" if by_map else "by the odometry",
        float(n @ hinge), -float(hinge @ tl), math.degrees(math.atan2(n[1], n[0])), seen)


def _wall_P(t, yc, sec=2.0):
    """the wall ahead round the lateral position yc (P), from the lidar points 0.15-0.45 m above the floor (close to a wall
    the lidar has nothing higher up, MEASURED 2026-11-23) -> (n, tl, c, rms, count): the wall is n @ xy = c, n into the wall,
    tl to the left. The side of the door frame is left out when a doorway is kept."""
    p = _scan(sec)
    lim = 9.0
    if t.st.get("doorway"):
        lim = float(_door_P(t)[0][1]) - 0.05
    q = p[(p[:, 0] > 0.20) & (p[:, 0] < 2.2) & (np.abs(p[:, 1] - yc) < 0.30) & (p[:, 1] < lim) & (p[:, 2] > 0.15) & (p[:, 2] < 0.45)]
    if len(q) < 150:
        raise Fail("the lidar has only %d points on the wall round y %+.2f (right of the door frame)" % (len(q), yc))
    a, k = float(np.median(q[:, 0])), 0.0
    for tol in (0.10, 0.06, 0.04, 0.03, 0.02, 0.015):
        m = np.abs(q[:, 0] - (a + k * (q[:, 1] - yc))) < tol
        if m.sum() < 100:
            raise Fail("no flat wall in the lidar points round y %+.2f (%d of %d fit)" % (yc, m.sum(), len(q)))
        k, a = [float(v) for v in np.polyfit(q[m, 1] - yc, q[m, 0], 1)]
    rms = float(np.sqrt(np.mean((q[m, 0] - (a + k * (q[m, 1] - yc))) ** 2)))
    nrm = math.hypot(1.0, k)
    n, tl = np.array([1.0, -k]) / nrm, np.array([k, 1.0]) / nrm
    return n, tl, float(n @ np.array([a, yc])), rms, int(m.sum())


def sw(t, u, v):
    b = t.b
    V = b.view()
    u, v = float(u), float(v)
    pa = V.rect_to_P(np.array([u]), np.array([v]), np.array([20.0]))[0]
    pb = V.rect_to_P(np.array([u]), np.array([v]), np.array([60.0]))[0]
    d = pb - pa
    if abs(d[0]) < 1e-6:
        raise Fail("the line of sight does not go forward")
    yc = float((pa + (0.65 - pa[0]) / d[0] * d)[1])
    if t.st.get("doorway"):                                 # first guess: where the line of sight meets the kept door plane
        hinge, dn, dtl, leaf = _door_P(t)
        if abs(float(dn @ d[:2])) > 1e-6:
            yc = float((pa + (float(dn @ hinge) - float(dn @ pa[:2])) / float(dn @ d[:2]) * d)[1])
    for _ in range(2):
        n, tl, c, rms, cnt = _wall_P(t, yc)
        den = float(n @ d[:2])
        if abs(den) < 1e-6:
            raise Fail("the line of sight runs along the wall")
        p = pa + (c - float(n @ pa[:2])) / den * d
        yc = float(p[1])
    zf = float(p[2] + L.PELVIS_Z0 + b.lift_now / 1000.0)
    o, yaw = t.pose()
    t.st["door_sw"] = {"w": [float(x) for x in t.P2W(p[:2])], "z": zf, "yaw": float(yaw + math.atan2(n[1], n[0])), "t": time.time()}
    t.st.pop("door_swp", None)
    extra = ""
    if t.st.get("doorway"):
        hinge, dn, dtl, leaf = _door_P(t)
        s = float((p[:2] - hinge) @ dtl)
        extra = " | %.3f m right of the right frame edge (wall %.0f mm nearer than the door plane) -> to stand for it from here: door face 0.72 %.2f" % (
            -s, (float(dn @ hinge) - float(dn @ p[:2])) * 1000, s - SW_Y)
    return "switch point x %.3f y %+.3f (P) | %.3f m above the floor | wall %.3f m ahead of the waist axis, %+.1f deg from square, rms %.0f mm, %d points%s" % (
        p[0], p[1], zf, c, math.degrees(math.atan2(n[1], n[0])), rms * 1000, cnt, extra)


def _sw_P(t):
    """the kept switch point in the present P frame, set onto the wall as the lidar has it now -> (S, n, tl) 3-vectors, c"""
    sw_ = t.st.get("door_sw")
    if not sw_:
        raise Fail("no switch pointed at - view, then door sw U V")
    S = t.W2P(sw_["w"])
    n, tl, c, rms, cnt = _wall_P(t, float(S[1]), sec=1.5)
    S = S + (c - float(n @ S)) * n
    z = sw_["z"] - (L.PELVIS_Z0 + t.b.lift_now / 1000.0)
    return np.r_[S, z], np.r_[n, 0.0], np.r_[tl, 0.0], c


def swready(t, D=0.50, gap=25.0, pre=60.0, up=25.0, left=None):
    b = t.b
    left = SW_HAND_LEFT if left is None else float(left) / 1000.0
    sw_ = t.st.get("door_sw")
    if not sw_:
        raise Fail("no switch pointed at - view, then door sw U V")
    b.note("准备关灯", "双臂抬到预备姿态，站到开关前 %.2f m，右手夹爪张开 %.0f mm、停在开关前 %.0f mm" % (D, gap, pre))
    t.arms_home()
    want = float(np.clip((sw_["z"] - 0.10 - L.PELVIS_Z0) * 1000.0, 20.0, 820.0))      # the switch 10 cm above the pelvis: most reach forward
    if abs(b.lift_now - want) > 15:
        b.lift_to(want)
    S, n, tl, c = _sw_P(t)
    tgt = S[:2] - (float(D) + WAIST_O) * n[:2] - SW_Y * tl[:2] + np.array([WAIST_O, 0.0])      # the turning centre goes there (P axes from the centre)
    fx, fy = float(tgt[0]), float(tgt[1])
    dist, sq = math.hypot(fx, fy), math.atan2(n[1], n[0])
    print("  wall %.3f m ahead, switch at y %+.3f, %.3f m above the pelvis (lift %.0f) | to stand %.2f m from the wall with it at y %+.2f: %.2f m ahead, %+.2f m to the left; square is %+.1f deg" % (
        c, S[1], S[2], b.lift_now, D, SW_Y, fx, fy, math.degrees(sq)), flush=True)
    if dist > 0.02 and abs(fy) < 0.02:
        b.drive(fx)
    elif dist > 0.02:
        if fx < 0.05 or abs(fy) > 0.7 * fx:
            raise Fail("that spot is %.2f m ahead and %+.2f m to the side - too much sideways for one leg: `drive -0.4`, then door swready again" % (fx, fy))
        a1 = math.atan2(fy, fx)
        b.turn(a1)
        b.drive(dist)
        b.turn(wrap(sq - a1))
    for _ in range(2):                                        # the short legs leave the body turned by 2-3 deg (2026-11-25): square up on the wall
        S, n, tl, c = _sw_P(t)
        sq = math.atan2(n[1], n[0])
        if b.dry or abs(sq) < 0.012:
            break
        b.turn(sq)
    t.leave()
    print("  standing: wall %.3f m ahead (asked %.2f) | switch at y %+.3f (asked %+.2f) | %+.1f deg from square" % (c, D, S[1], SW_Y, math.degrees(sq)), flush=True)
    A = mrarm.Arms(b.cal, None, None, b.waist)
    other = A.spheres("left", b.q("left"))
    p_pre = S - pre / 1000.0 * n + left * tl                 # + tl = to the left (the same sign as the DY of door swpress)
    # MEASURED 2026-11-25: the switch is 1.39 m above the floor = 23 cm above the pelvis with the lift at its top. Level
    # fingers get there only wound up (1.5 rad from INIT); pitched up 25 deg the arm stays bent with the wrist lifted
    # (0.47 rad from INIT, 12 cm of travel forward - found offline, 2026-11-25). Jaws level (both
    # fingertips arrive together), wrist camera on top.
    best, why = None, ""
    for th in dict.fromkeys((math.radians(up), math.radians(up) + 0.2, max(0.0, math.radians(up) - 0.2))):
        X = math.cos(th) * n + math.sin(th) * np.array([0.0, 0.0, 1.0])
        Y = tl.copy()
        for seeds in ([mrarm.INIT["right"]], A.seeds("right", p_pre, X, Y, n=4)):
            qc, info = A.ik("right", p_pre, X, Y, seeds, clear=0.0, other=other, pos_tol=0.008, ang_tol=8.0, zdir=[0.0, 0.0, 1.0])
            if qc is None:
                why = str(info)
                continue
            if any(abs(qc[4 + i]) > lim for i, lim in enumerate((1.70, 0.66, 1.15))):
                why = "wrist at its limits"
                continue
            cost = float(np.abs(qc - np.array(mrarm.INIT["right"])).max())
            if best is None or cost < best[0]:
                best = (cost, qc, X, Y, th)
        if best is not None:
            break
    if best is None:
        raise Fail("the right hand cannot get to the switch from here (%s)" % why)
    q, X, Y = best[1], best[2], best[3]
    print("  right hand: fingers pitched up %.0f deg, jaws level | largest joint step from INIT %.2f rad | joints %s" % (
        math.degrees(best[4]), best[0], np.round(q, 2).tolist()), flush=True)
    b.gaze(S)
    b.set_grip("right", L.reading_for("right", gap), T=0.7)
    if not b.dry:
        print("  right jaws: asked %.0f mm, read %.0f mm" % (gap, L.open_mm("right", b.grip("right"))), flush=True)
    t.go_arm("right", q, A, speed=0.6)
    t.st["door_swp"] = {"p": p_pre.tolist(), "q": q.tolist(), "X": X.tolist(), "Y": Y.tolist(), "n": n.tolist(), "tl": tl.tolist(), "pre": pre / 1000.0,
                        "odom": list(b.state()["odom"][:3])}
    b.peek("wrist_pre", src="wrist_right")
    try:
        t.view()
    except Exception as e:  # noqa: BLE001
        print("  view failed:", e, flush=True)
    return "WAITING | right fingertips %.0f mm short of the wall, jaws level and %.0f mm open, %.0f mm left of the point as pointed (built in: the hand has always stood to the right) | look at wrist_pre (right wrist) and view, then: door swpress [DY DZ mm] [deep MM]" % (pre, gap, left * 1000.0)


def swpress(t, dy=0.0, dz=0.0, deep=30.0, depth=None, stay=False):
    """the arm is soft (door lever, 2026-11-25): at the wall is not yet pressed. Steps of 10 mm; the touch shows as a settled
    error above what the free steps had; from there `deep` mm more are asked. Never more than pre + deep + 30 mm in all.
    MEASURED 2026-11-25 (first try): stepping forward in free air the settled error is 0.022-0.027 rad (0.009 standing) - a
    threshold of 0.018 called the first step a touch and the hand turned back 2 cm short of the wall. The free level is now
    taken from the first two steps (the hand starts 6 cm out).
    depth MM: go exactly that far forward, no touch logic. stay: do not come back - the hand stays where it got to, pictures
    are taken, and the next swpress goes on from there (DY DZ and depth count from that place): look - step - look."""
    b = t.b
    dp = t.st.get("door_swp")
    if not dp:
        raise Fail("door swready first")
    # position only: the odometry HEADING drifts while the robot stands (2026-11-25: over 0.03 rad in the 3 minutes spent on
    # the wrist picture - the press was refused although nothing had moved)
    if np.abs(np.array(b.state()["odom"][:2]) - np.array(dp["odom"][:2])).max() > 0.03:
        raise Fail("the base moved since door swready - door swready again")
    A = mrarm.Arms(b.cal, None, None, b.waist)
    other = A.spheres("left", b.q("left"))
    X, Y, n, tl = (np.array(dp[k]) for k in ("X", "Y", "n", "tl"))
    up = np.array([0.0, 0.0, 1.0])
    p0 = np.array(dp["p"])
    q0 = b.q("right") if not b.dry else np.array(dp["q"])
    way = _line(A, "right", q0, p0, [dy / 1000.0 * tl + dz / 1000.0 * up], X, Y, other)
    nmax = int(round((max(0.0, dp["pre"]) * 1000.0 + deep + 30.0) / 10.0)) if depth is None else int(math.ceil(depth / 10.0 - 1e-6))
    for i in range(nmax):
        try:
            way += _line(A, "right", way[-1][0], way[-1][1], [0.010 * n], X, Y, other)
        except Fail as ex:
            print("  the line ends after %d mm: %s" % (i * 10, ex), flush=True)
            break
    if depth is None and len(way) < 2 + int(round(max(0.0, dp["pre"]) * 100.0)):
        raise Fail("the right hand cannot reach the wall from here (the line ends %d mm ahead of the pre-position)" % ((len(way) - 1) * 10))
    print("  planned: %+.0f mm left, %+.0f mm up, then up to %d mm forward in 10 mm steps | largest joint step from INIT %.2f rad | deepest posture %s" % (
        dy, dz, (len(way) - 1) * 10, max(float(np.abs(q - np.array(mrarm.INIT["right"])).max()) for q, _ in way), np.round(way[-1][0], 2).tolist()), flush=True)
    b.note("按灯的开关", "右手两根手指各对着一个翘板的上半边，一步 1 cm 往前，碰到以后再往里送 %.0f mm，然后直线退回" % deep)
    S = p0 + dp["pre"] * n
    b.gaze(S)
    e0 = _soft(b, 0.9, right=way[0][0])
    print("  at the corrected pre-position: settled error %.3f rad" % e0, flush=True)
    b.peek("wrist_over", src="wrist_right")
    touch, last, free = None, 0, [e0]
    for i in range(1, len(way)):
        e = _soft(b, 0.5, right=way[i][0])
        last = i
        tag = ""
        if depth is None and touch is None and i > 2 and e > max(free[1:]) + 0.012 and not b.dry:
            touch = i
            tag = "  <- touch"
        elif touch is None and i <= 2:
            free.append(e)
        print("  forward %3d mm: settled error %.3f rad%s" % (i * 10, e, tag), flush=True)
        if e > 0.12:
            print("  error above 0.12 rad - not going deeper", flush=True)
            break
        if touch is not None and (i - touch) * 10 >= deep - 1e-6:
            break
        if depth is None and b.dry and i * 10 >= dp["pre"] * 1000.0 + deep - 1e-6:
            break
    time.sleep(0.3)
    b.peek("wrist_deep", src="wrist_right")
    b.peek("sw_deep", src="head")
    if stay:
        dp.update(p=way[last][1].tolist(), q=way[last][0].tolist(), pre=dp["pre"] - last * 0.010, back=float(dp.get("back", 0.0)) + last * 0.010)
        t.st["door_swp"] = dp
        return "WAITING | right hand stays %d mm further in (in all %.0f mm from the first pre-position; the fitted wall would be %.0f mm ahead) | look at wrist_deep / sw_deep, then: door swpress [DY DZ] depth MM [stay]" % (
            last * 10, dp["back"] * 1000.0, dp["pre"] * 1000.0)
    b.note("收回右手", "沿原路直线退出，回到预备姿态")
    for i in sorted({last // 2, 0}, reverse=True):
        if i < last:
            _soft(b, 0.8, right=way[i][0])
    _soft(b, 0.6, right=q0)
    if dp.get("back"):                                        # earlier `stay` steps: straight out by as much before the arm folds
        try:
            for qb, _ in _line(A, "right", q0, p0, [-0.020 * n] * int(math.ceil(dp["back"] / 0.020 - 1e-6)), X, Y, other):
                _soft(b, 0.5, right=qb)
        except Fail as ex:
            print("  straight way out ends early: %s" % ex, flush=True)
    t.go_arm("right", np.array(mrarm.INIT["right"]), A, speed=0.6)
    b.set_grip("right", 0.5, T=0.5)
    t.st.pop("door_swp", None)
    t.leave()
    try:
        t.view()
    except Exception as ex:  # noqa: BLE001
        print("  view failed:", ex, flush=True)
    return "pressed: %s | deepest %d mm ahead of the pre-position (the fitted wall is at %.0f mm) | look at sw_deep / wrist_deep, then the room: view -0.09 0.7" % (
        ("touch felt at %d mm" % (touch * 10)) if touch else "NO touch felt", last * 10, dp["pre"] * 1000.0)


# ---------------------------------------------------------------- closing the door (2026-11-25 afternoon)
# Operator 12:40: "机器人背冲着门口，先用右手的夹爪夹住门把手，动右手拉向自己，然后差不多了左手再夹住门把手，边后退边动手把门关住"
# (and: "后退注意避障"). The robot stands IN the doorway facing the room; the right leaf, open about 85 deg, is at its right
# front with the corridor-side lever toward the robot.
#
#   door in [DEPTH] [LANE]   from the corridor, arms down: measure the doorway with the right leaf OPEN (plane = the closed
#                            left leaf, hinge = right end of the gap), go to the lane (default 0.52 m left of the hinge line; was 0.48 m left of the right
#                            frame edge) 0.85 m before the door, square up, drive straight in until the waist axis is
#                            DEPTH (default 0.30) m beyond the door plane (the comment said 0.23 until 2026-12-18; in_()
#                            has used 0.30).
#   door leaf                measure only: the open right leaf by the lidar -> its angle, the lever middle. Kept.
#   door cpre right|left [pinch|level|top]
#                            default right hand = pinch: lever 10 cm above the pelvis, fingers level along the leaf from
#                            the hinge side, jaws 55 mm open and closing SIDEWAYS across the lever (one finger goes
#                            between lever and leaf), wrist camera on top, fingertips 7 cm short of the lever middle.
#                            default left hand = level: fingers level and square to the door, jaws closing up-down; the
#                            waist turns toward the lever first.
#                            top (not usable: offline a plumb hand does not reach 0.5 m ahead): lift so that the lever is 13 cm below the pelvis; that hand above the
#                            lever, fingers down and leaning 20 deg toward the door, jaws 45 mm open and closing across
#                            the lever (one finger goes between lever and leaf), fingertips 7 cm short of the lever.
#                            level: the first version (lever 10 cm above the pelvis, fingers level, jaws closing up-down;
#                            2026-11-25: closed beside the lever 4 times - not used).
#                            Pictures wrist_pre (that wrist) and view. WAITING.
#   door cgrip [DS DZ [DM]] [ins MM] [look]
#                            DS DZ DM mm read off wrist_pre (+DS = along the leaf away from the hinge, +DZ = up, +DM = off
#                            the leaf's face toward the robot). `ins -70 look` = only the correction, no way in. Fingers go
#                            in until the tips are ins (default 25) mm past the lever, jaws close. look = stop before
#                            closing (picture wrist_in), the next cgrip closes.
#   door cpull [DEG] [xt M] [step DEG] [shut]
#                            the holding hand takes the lever along the door's arc (4 deg steps) until the leaf stands at
#                            DEG (default: right hand 64, left hand 0; the comment said 50 until 2026-12-18, cpull() has
#                            used 64.0). The base stays while the lever is more than xt
#                            ahead (right 0.42, left 0.47), then reverses (lidar looks behind) so that the lever stays
#                            there; never lets the leaf come within 4 cm of the base's front right corner.
#                            shut: keep pulling past the target angle until the leaf is shut (the stop rule is the arm
#                            torque; MR_DOOR_SHUT_ERR=1 switches it back to the old error-based one).
#   door crel                jaws open, hand straight back out 9 cm; the right hand then waits in front of the belly
#                            (the leaf stands across its way down), the left arm goes to INIT.
#   door latch [down MM] [back MM]
#                            the holding hand presses the lever down (default 150 mm asked), the base backs (default 30 mm),
#                            the hand comes up again - for a leaf that stops on its latch.
C_R = 0.74                   # middle of the lever from the hinge (measured this morning)
C_LEAF = 0.87
C_INS = 0.025                # fingertips this far past the middle line of the lever when the jaws close
C_PRE = 0.07                 # fingertips this far short of it at the pre-position
C_CORNER = np.array([0.168, -0.25])     # front right corner of the base (P)
C_WRIST = (1.70, 0.66, 1.15)            # = mr.WRIST_SAFE
UPV = np.array([0.0, 0.0, 1.0])
# MEASURED 2026-11-25 13:50 (first try, right hand, wrist picture at the pre-position and again 10 cm further along the
# leaf): the lever was about 10 cm further along the leaf, 10 cm further off the leaf's face and 1.5 cm higher than the
# lidar fit + the arm model put it (the lidar saw the leaf only to 0.84 m of its 0.87 and fits faces 2-4 cm too far; the
# head picture showed the real fingertips 6-9 cm lower right of where the model drew them in this far-right posture).
# These are added to the lever point before the hand goes there (metres: along the leaf, off its face, up); the wrist
# picture still decides. The left-hand numbers are a guess from the same first try (the part that is not the right arm's).
# level grasp (operator 14:45: the jaws take the lever's TOP and BOTTOM faces). From the one real grip of 14:34 (jaws
# sideways, same hand, same standing place): against the lidar's lever point the lever really was 5 cm further along
# the leaf, 24 mm further off its face and 5 mm higher.
C_FIX = {"right": (0.05, -0.030, 0.010), "left": (0.065, 0.024, 0.005)}    # left: 17:10 and 17:20 held at once with 35 mm more along the leaf     # right: as it held at 15:20, 15:38 and 16:30 (cgrip 0 5..25 -40..-55 after the first numbers)
C_FIX_PINCH = {"right": (0.0, 0.035, 0.01), "left": (0.0, 0.035, 0.01)}
C_FIX_TOP = {"right": (0.0, 0.03, 0.0), "left": (0.0, 0.03, 0.0)}       # top grasp: only the lidar's "faces 2-4 cm too far" to start with
# where the right hand waits after it let go at about 50 deg: in front of the belly, fingers 30 deg inward, 0.38 rad from
# INIT. Found offline (dev/t_close_park.py): the hanging posture cannot be reached from the lever without sweeping through
# the leaf, which by then stands across the robot's right front; this one stays clear while the left hand shuts the door.
C_PARK_R = [0.035, -0.489, 0.412, -0.344, -0.300, 0.014, -0.010]


def measure_open(t, sec=2.5, quiet=False):
    """the doorway seen from the corridor while the right leaf stands open: the wall line, then the widest empty stretch
    of it (0.70-1.05 m) = the open half; its right end is the right frame edge (hinge), its left end the seam; the door
    plane is the closed left leaf. Same dict as measure()."""
    p = _scan(sec)
    q = p[(p[:, 0] > 0.25) & (p[:, 0] < 3.5) & (np.abs(p[:, 1]) < 2.6) & (p[:, 2] > 0.08) & (p[:, 2] < 0.45)]
    if len(q) < 400:
        raise Fail("the lidar has only %d points ahead near the floor - is the robot facing the door wall?" % len(q))
    h, e = np.histogram(q[np.abs(q[:, 1]) < 2.0, 0], bins=np.arange(0.25, 3.5, 0.03))
    a, k = float(e[int(np.argmax(h))] + 0.015), 0.0
    for tol in (0.20, 0.10, 0.06, 0.04):
        m = np.abs(q[:, 0] - (a + k * q[:, 1])) < tol
        if m.sum() < 200:
            raise Fail("no flat wall ahead in the lidar points (%d fit)" % m.sum())
        k, a = [float(v) for v in np.polyfit(q[m, 1], q[m, 0], 1)]
    for it in range(2):
        n, tl, dist, bins, s, d = _profile(q, a, k)
        occ = sorted(i for i, bb in bins.items() if abs(bb[0]) < 0.09)
        best = None
        for i0, i1 in zip(occ[:-1], occ[1:]):
            w = (i1 - i0) * 0.02
            if 0.70 < w < 1.05 and (best is None or w > best[2]):
                best = (i0, i1, w)
        if best is None:
            raise Fail("no open half of the doorway in the wall ahead (an empty stretch of 0.7-1.05 m) - is the right leaf open, is the robot facing the door?")
        sr, sl = (best[0] + 0.5) * 0.02, (best[1] - 0.5) * 0.02
        m = (s > sl + 0.04) & (s < sl + 0.80) & (np.abs(d) < 0.06)       # the closed left leaf
        if m.sum() < 150:
            raise Fail("the closed left leaf is not in the lidar points (%d)" % m.sum())
        k, a = [float(v) for v in np.polyfit(q[m, 1], q[m, 0], 1)]
    n, tl, dist, bins, s, d = _profile(q, a, k)
    m = (s > sl + 0.04) & (s < sl + 0.80) & (np.abs(d) < 0.03)
    rms = float(np.sqrt(np.mean(d[m] ** 2))) if m.sum() else 0.0
    # MEASURED 2026-11-25: the empty stretch is 0.80 m, not 0.87 - the open leaf's own thickness stands in its right end.
    # The hinge line is therefore taken one leaf width (0.87, measured this morning with both leaves shut) right of the seam.
    W = sl - sr
    sh = sl - C_LEAF
    o, yaw = _pose0(t)
    r = {"hinge": [float(v) for v in _P2W0(t, dist * n + sh * tl)], "yaw": float(yaw + math.atan2(n[1], n[0])), "width": float(2 * C_LEAF),
         "leaf": float(C_LEAF), "kinds": ["seam - leaf width", "seam"], "t": time.time(), "open": True, "gap": float(W),
         "now": {"dist": float(dist), "lane": float(-sh), "skew": float(math.atan2(n[1], n[0])), "rms": rms}}
    if not quiet:
        print("  door plane (closed left leaf) %.3f m ahead of the waist axis | robot turned %+.1f deg from square | rms %.0f mm, %d points" % (
            dist, math.degrees(math.atan2(n[1], n[0])), rms * 1000, int(m.sum())), flush=True)
        print("  open half: empty from %+.3f to %+.3f m (+ = left; %.3f m wide) | seam %.3f m to the left -> hinge line %+.3f m" % (sr, sl, W, sl, sh), flush=True)
    return r


def here_(t, sec=2.5):
    """the doorway measured from INSIDE it (robot in the doorway or just inside, facing the room, waist straight): the
    closed left leaf is the wall behind on the left; its right end is the seam; the hinge line of the right leaf is one
    leaf width right of the seam. For a robot that was put there by hand / after a restart (2026-11-25 15:10)."""
    b = t.b
    p = _scan(sec)
    q = p[(p[:, 0] < -0.02) & (p[:, 0] > -1.3) & (p[:, 1] > 0.25) & (p[:, 1] < 1.05) & (p[:, 2] > 0.08) & (p[:, 2] < 1.30)]       # this close the lidar has the leaf only higher up
    if len(q) < 200:
        raise Fail("the lidar has only %d points behind on the left near the floor - is the robot in the doorway facing the room?" % len(q))
    h, e = np.histogram(q[:, 0], bins=np.arange(-1.3, 0.0, 0.03))
    a, k = float(e[int(np.argmax(h))] + 0.015), 0.0
    for tol in (0.12, 0.06, 0.04, 0.03):
        m = np.abs(q[:, 0] - (a + k * q[:, 1])) < tol
        if m.sum() < 120:
            raise Fail("no flat leaf behind on the left (%d points fit)" % m.sum())
        k, a = [float(v) for v in np.polyfit(q[m, 1], q[m, 0], 1)]
    nrm = math.hypot(1.0, k)
    n, tl = np.array([1.0, -k]) / nrm, np.array([k, 1.0]) / nrm       # n into the room, tl to the left
    c = a / nrm                                                       # the room face of the leaf: n @ xy = c (negative: behind)
    s_ = q[m, :2] @ tl
    seam = float(np.percentile(s_, 1))
    c -= 0.045                                                        # the door plane of the morning is the corridor face, one leaf thickness further out
    hinge = c * n + (seam - C_LEAF) * tl
    o, yaw = _pose0(t)
    t.st["doorway"] = {"hinge": [float(v) for v in _P2W0(t, hinge)], "yaw": float(yaw + math.atan2(n[1], n[0])), "width": 2 * C_LEAF, "leaf": C_LEAF,
                       "kinds": ["seam - leaf width", "seam (from inside)"], "t": time.time(), "open": True}
    t.st.pop("door_close", None)
    _dc(t)
    return "from inside: waist axis %.3f m beyond the door plane | seam %.3f m to the left -> %.3f m left of the hinge line | %+.1f deg from square (%d points on the left leaf) | next: door leaf, door cpre right" % (
        -c, seam, C_LEAF - seam, math.degrees(math.atan2(n[1], n[0])), int(m.sum()))


def _wide(t, A, side):
    """while the other arm hangs at the side, the working hand may reach 30 cm across the middle of the body (the 16 cm of
    the arm model is there for two raised arms; it stopped the left hand 3 cm short of the lever, 2026-11-25 16:00)"""
    o = "right" if side == "left" else "left"
    if side in ("left", "right") and t.b.q(o)[3] > 1.1:
        A.midline = 0.30
    return A


def _leaf_dirs(n, tl, th):
    """u along the leaf from the hinge, m out of its corridor-side face (the side the robot is on)"""
    n, tl = np.asarray(n, float)[:2], np.asarray(tl, float)[:2]
    return math.sin(th) * n + math.cos(th) * tl, -math.cos(th) * n + math.sin(th) * tl


def _pose0(t):
    """odometry pose with the heading of the BASE. MEASURED 2026-11-20: the odometry heading turns with the waist (waist
    -0.30 rad -> heading -0.297), so everything kept in world coordinates is read with the waist angle taken out."""
    o, a = t.pose()
    return o, a - t.b.waist


def _W2P0(t, xy):
    o, a = _pose0(t)
    return R2(-a) @ (np.asarray(xy, float)[:2] - o) - np.array([WAIST_O, 0.0])


def _P2W0(t, xy):
    o, a = _pose0(t)
    return R2(a) @ (np.asarray(xy, float)[:2] + np.array([WAIST_O, 0.0])) + o


def _door_P0(t):
    dw = t.st.get("doorway")
    if not dw:
        raise Fail("no door measured - door in (or door look) first")
    o, a = _pose0(t)
    y = dw["yaw"] - a
    n = np.array([math.cos(y), math.sin(y)])
    return _W2P0(t, dw["hinge"]), n, np.array([-n[1], n[0]]), float(dw["leaf"])


def _finger_dir(side, n, tl, th, w=0.0):
    """horizontal direction of the fingers (angle from the door normal, + = to the left). Found offline 2026-11-25
    (dev/t_close_land.py): the right hand reaches the lever of the wide-open leaf with the fingers 20 deg outward, and
    follows it toward the middle of the body only when they turn inward on the way (35 deg inward at 57 deg of leaf);
    the left hand takes the lever in front of the body with the fingers 35 deg to the right and ends straight at the
    shut door. The lever turns between the up-down jaws."""
    d = math.degrees(th)
    if side == "right":
        # 2026-11-25 15:30 (operator: the right hand keeps hold all the way, no hand-over): the fingers stay along the
        # lever, 25 deg into the leaf, whatever the leaf's angle - the pull is then always ACROSS the fingers (that held;
        # the left hand, square to the door, was pulled straight off the lever). + w: the waist turned with it.
        phi = math.radians(float(np.clip((90.0 - d) - 25.0, -25.0, 65.0))) + w
    else:
        # MEASURED 2026-11-25 16:55: the left hand's fingers used to follow the WAIST (35 deg right of the upper body):
        # while the leaf turned 25 deg they turned 6 - the jaws twisted the flat lever by 19 deg, the error went to
        # 0.15-0.19 rad and the lever came out (three times, at 44-61 deg). The fingers now keep ONE angle to the leaf:
        # 20 deg left of square-on to its face, turning with it degree for degree; the waist only helps the reach.
        phi = math.radians(C_LSQ - d)
    n, tl = np.asarray(n, float)[:2], np.asarray(tl, float)[:2]
    return np.r_[math.cos(phi) * n + math.sin(phi) * tl, 0.0]


C_TILT = 0.35                # top grasp: the fingers lean this far (rad) from plumb, tips toward the door, so that the gripper body stays off the leaf
C_OPEN = {"top": 45.0, "level": 62.0, "pinch": 55.0}      # jaw opening (mm) before the fingers go round the lever
C_LSQ = 20.0                 # left hand: fingers this many deg left of square-on to the leaf's face
C_CGAP = 0.02                # the leaf passes the base's front right corner no nearer than this (0.04 until 16:45)
C_HINGE_FIT = False          # 16:30: moving the hinge to fit the held point (5.5 cm) made the first step fight the door (error 0.13 rad); the
#                              measured hinge line gave 0.01-0.03 rad from 90 to 67 deg at 15:20. Off.
# 2026-11-27: the end of the closing (left hand). From C_STRAIGHT deg (by the hand) on, or when the arm finds no posture for
# the next step of the arc below C_STRAIGHT_IK deg, the arm is held as it is and the base reverses straight, C_SSTEP at a time,
# until the frame holds the leaf: the settled error of the held arm stands C_SHUT_E above what the way here had. Why: the
# angle "0" of the kept door plane is 0-9 deg off from one day to the next (so no target angle means "shut"), and the arc
# ended at 5 deg with "cannot follow" from a stance 3.6 cm nearer the hinge line than the one of 11-25. Over these last
# degrees the lever moves along the door normal within 1-3 cm, and it turns freely between the up-down jaws.
C_STRAIGHT = 8.0
C_STRAIGHT_IK = 15.0
C_SSTEP = 0.02
C_SHUT_E = 0.006             # MEASURED 2026-11-27 16:13 (first run, threshold then 0.03, never met): the straight steps stood at 0.004-0.006 rad; with
                             # the leaf on its frame 0.014, 0.014, 0.014, 0.012 ... - no more, because the wheels then slip on the corridor floor (the
                             # odometry went on counting 15 cm while the base stood). So: two steps in a row this far above the last quiet step.
C_SHUT_TQ = 1.5              # MEASURED 16:31 and 16:41: the holding torque of the held arm (norm of the change since the first straight step) creeps by
                             # 0.0-0.3 a step on the way and jumps by 1.9-2.5 on the step that meets the frame (1.11 -> 3.59 -> 4.16; 1.75 -> 3.63 -> 4.38).
                             # 16:41 the error rule alone (against the MEDIAN of the steps before) missed by a hair: the first straight steps still carry
                             # the error of the arc (0.059, 0.027 ...), which kept the median up. Now each step is compared with the last quiet one.
C_THICK = 20.0               # mm between the closed jaws above which they are on the tall end of the lever (31 mm on 11-27), not on its flat part (10-15 mm)
C_WR = 0.50                  # waist turn (rad, left) for the right hand's last part of the closing
C_PSI = math.radians(15.0)   # pinch: the fingers point along the leaf, this much into it (the gripper body, 15 cm back, then stays 4 cm off the face)


def _axes(mode, side, n, tl, th, w=0.0, dphi=0.0):
    """(finger direction, closing axis) for a hand at the lever of the leaf standing at th.
    top (2026-11-25 14:20, after the up-down jaws closed beside the lever 4 times): the hand comes from above, fingers
    pointing down and leaning toward the door, jaws closing ACROSS the lever along the leaf's normal - one finger goes
    into the gap between lever and leaf and takes the lever along when the hand pulls; the wrist camera looks straight
    down the fingers at lever and leaf.
    level: fingers level (see _finger_dir), jaws closing up-down."""
    if mode == "top":
        u, m = _leaf_dirs(n, tl, th)
        return mrarm.unit(np.r_[-math.sin(C_TILT) * m, -math.cos(C_TILT)]), np.r_[m, 0.0]
    if mode == "pinch":
        # 2026-11-25 14:40: fingers level along the leaf (from the hinge side, over the tip of the lever), jaws closing
        # SIDEWAYS across the lever, wrist camera on top: the door-side finger slides into the gap between lever and
        # leaf and takes the lever along when the hand pulls. The hand turns with the leaf.
        u, m = _leaf_dirs(n, tl, th)
        X = np.r_[math.cos(C_PSI + math.radians(dphi)) * u - math.sin(C_PSI + math.radians(dphi)) * m, 0.0]
        return X, np.cross(UPV, X)
    X = _finger_dir(side, n, tl, th, w)
    return np.r_[R2(math.radians(dphi)) @ X[:2], 0.0], UPV.copy()


def _clear(A, side, q, hinge, n, tl, th, c0=0.0, fingers=False):
    """smallest gap (m) between the arm (forearm, gripper body, wrist camera; fingers on request) and: the right leaf
    standing at th, the closed left leaf / the wall right of the frame. Negative = through it."""
    S = A.spheres(side, q)
    if not fingers:
        S = np.vstack([S[:9], S[12:13]])
    u, m = _leaf_dirs(n, tl, th)
    v = S[:, :2] - np.asarray(hinge, float)[:2]
    al, pe = v @ u, v @ m
    on = (al > -0.03) & (al < C_LEAF + 0.03)
    c = 9.0
    if on.any():
        c = float((pe[on] - c0 - S[on, 3]).min())
    dn, dt = v @ np.asarray(n, float)[:2], v @ np.asarray(tl, float)[:2]
    slab = np.abs(dn) < 0.07 + S[:, 3]
    if slab.any():
        c = min(c, float(np.minimum(dt[slab] - S[slab, 3], C_LEAF - dt[slab] - S[slab, 3]).min()))
    return c


def _vpose(A, side, tip, X, other=None, door=None, need=0.0, cd=None, zup=False):
    """jaws closing up-down, fingers along X, fingertips at tip: the answer nearest INIT with the wrist inside its safe
    range and the arm clear of the door -> (q, closing axis)"""
    INIT = np.array(mrarm.INIT[side])
    best, why = None, "no solution"
    top = cd is not None
    cd = UPV if cd is None else np.asarray(cd, float)
    for sg in ((-1.0, 1.0) if side == "right" else (1.0, -1.0)):       # first the way round that can follow the door (wrist camera on the inner side)
        if best is not None and not top:
            break
        for seeds in ([INIT], A.seeds(side, tip, X, sg * cd, n=6)):
            q, info = A.ik(side, tip, X, sg * cd, seeds, clear=0.0, other=other, pos_tol=0.008, ang_tol=8.0, fixed_sign=True, zdir=[0.0, 0.0, 1.0] if zup else None)
            if q is None:
                why = str(info)
                continue
            if any(abs(q[4 + i]) > lim for i, lim in enumerate(C_WRIST)):
                why = "wrist at its limits"
                continue
            if door is not None:
                c = _clear(A, side, q, *door)
                if c < need:
                    why = "the arm would be %.0f mm into the door" % (-c * 1000)
                    continue
            cost = float(np.abs(q - INIT).max())
            if best is None or cost < best[0]:
                best = (cost, q, sg)
    if best is None:
        raise Fail("the %s hand cannot get to the lever from here (%s)" % (side, why))
    return best[1], best[2] * cd, best[0]


def _path_clear(A, side, q0, q1, door, other=None):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    k = max(4, int(math.ceil(float(np.abs(q1 - q0).max()) / 0.06)))
    c = 9.0
    for i in range(1, k + 1):
        qq = q0 + (q1 - q0) * i / k
        c = min(c, _clear(A, side, qq, *door, fingers=True))
        if other is not None:
            S = A.spheres(side, qq)
            c = min(c, float((np.linalg.norm(S[:, None, :3] - other[None, :, :3], axis=2) - S[:, None, 3] - other[None, :, 3]).min()))
    return c


def _arm_route(t, A, side, q1, door, T=None, only_straight=False):
    """bring one arm from where it is to q1 on joint-space legs that stay clear of the door: straight, or over INIT, or
    over a tucked INIT (upper arm against the body). Prints the route and its smallest gap."""
    b = t.b
    o = "right" if side == "left" else "left"
    other = A.spheres(o, b.q(o))
    q0 = b.q(side)
    INIT = np.array(mrarm.INIT[side])
    tuck = INIT.copy(); tuck[1] *= 0.2
    best = None
    for name, via in ((("straight", []),) if only_straight else (("straight", []), ("over INIT", [INIT]), ("over a tucked INIT", [tuck]))):
        pts = [q0] + via + [np.asarray(q1, float)]
        c = min(_path_clear(A, side, pts[i], pts[i + 1], door, other) for i in range(len(pts) - 1))
        if best is None or c > best[0] + 0.01:
            best = (c, name, via)
        if c > 0.03:
            break
    c, name, via = best
    print("  %s arm route: %s | smallest gap to the door / the other arm %.0f mm" % (side, name, c * 1000), flush=True)
    if c < -0.025:                                            # the arm model is 1.5-2 cm fatter than the arm (forearm 5 cm, gripper body 3.5 cm radius)
        raise Fail("no route for the %s arm that stays clear of the door (best: %s, %.0f mm into it)" % (side, name, -c * 1000))
    for qv in via + [np.asarray(q1, float)]:
        b.move(T=T or max(1.6, b.arm_T(side, qv, 0.55)), tol=0.08, **{side: qv})


def leaf_fit(t, sec=1.5):
    """the right leaf as the lidar has it now (points 0.08-0.60 m above the floor round the kept hinge) ->
    dict(th, c0 = its corridor face from the hinge line, lo, hi = stretch of the leaf seen, n) or None"""
    hinge, n, tl, lf = _door_P0(t)
    p = _scan(sec)
    q = p[(p[:, 2] > 0.08) & (p[:, 2] < 0.60)]
    v = q[:, :2] - hinge
    sn, st_ = v @ n, v @ tl
    r, ang = np.hypot(sn, st_), np.arctan2(sn, st_)
    k = (r > 0.15) & (r < lf - 0.02) & (ang > math.radians(-8)) & (ang < math.radians(93))
    if k.sum() < 60:
        return None
    th = float(np.median(ang[k & (r > 0.30)])) if (k & (r > 0.30)).sum() > 20 else float(np.median(ang[k]))
    c0, kk = 0.0, k
    for tol in (0.10, 0.05, 0.03, 0.02):
        u, m = _leaf_dirs(n, tl, th)
        al, pe = v @ u, v @ m
        kk = k & (np.abs(pe - c0) < tol) & (al > 0.05)
        if kk.sum() < 40:
            break
        c1, c0 = [float(x) for x in np.polyfit(al[kk], pe[kk], 1)]
        th -= math.asin(max(-0.5, min(0.5, c1)))
    u, m = _leaf_dirs(n, tl, th)
    al, pe = v @ u, v @ m
    kk = k & (np.abs(pe - c0) < 0.025) & (al > 0.05)
    if kk.sum() < 40:
        return None
    return {"th": th, "c0": float(np.median(pe[kk])), "lo": float(np.percentile(al[kk], 1)), "hi": float(np.percentile(al[kk], 99)), "n": int(kk.sum())}


def _dc(t):
    dc = t.st.setdefault("door_close", {})
    dc.setdefault("th", math.radians(85.0))
    dc.setdefault("z", float((t.st.get("door_handle") or {}).get("z", 0.98)))
    dc.setdefault("c0", 0.06)                                 # MEASURED 2026-11-25 from the corridor: the open leaf fills the right 7 cm of its half
    return dc


def leaf(t, quiet=False):
    b = t.b
    hinge, n, tl, lf = _door_P0(t)
    dc = _dc(t)
    f = None if (b.dry and not os.environ.get("MR_DOOR_SCAN")) else leaf_fit(t)
    how = "kept angle (no lidar fit)"
    c0 = dc["c0"]
    if f:
        dc["th"], c0 = f["th"], f["c0"]
        dc["c0"] = c0
        how = "lidar: %d points, leaf seen from %.2f to %.2f m from the hinge, face %+.0f mm off the hinge line" % (f["n"], f["lo"], f["hi"], c0 * 1000)
    u, m = _leaf_dirs(n, tl, dc["th"])
    s = C_R
    if f and 0.80 < f["hi"] < 0.93:                          # the free end is in view: the lever is 0.13 m before it
        s = f["hi"] - (C_LEAF - C_R)
        how += " | lever taken 0.13 m before the free end"
    H = hinge + s * u + (c0 + OFF_LEVER) * m
    dc["lever_w"] = [float(x) for x in _P2W0(t, H)]
    dc["t"] = time.time()
    cc = float((C_CORNER - hinge) @ m) - c0
    print("  " + how, flush=True)
    return "right leaf open %.0f deg | lever middle at x %.3f y %+.3f (P), %.2f m above the floor | waist axis %.2f m beyond the door plane, %.2f m left of the right frame edge | leaf %.0f mm from the base's front right corner" % (
        math.degrees(dc["th"]), H[0], H[1], dc["z"], -float(n @ hinge), -float(hinge @ tl), cc * 1000)


def rest_(t, side):
    """the arm that is not working hangs down (operator 2026-11-25 15:55: "右手可以放下啊，举着很累赘")"""
    b = t.b
    if side not in ("left", "right"):
        raise Fail("door rest right|left")
    dc = _dc(t)
    if dc.get("hand") == side or (dc.get("pre") or {}).get("side") == side:
        raise Fail("the %s hand is at the lever" % side)
    if b.q(side)[3] > 1.1:
        return "%s arm already hangs" % side
    import mr as _mr
    rest = (b.state().get("rest") or {}).get(side) if not b.dry else None
    rest = np.array(rest if rest is not None else _mr.REST[side], float)
    A = _wide(t, mrarm.Arms(b.cal, None, None, b.waist), side)
    src = dc.get("grip") or dc.get("pre")
    if src:
        door = (np.array(src["hinge"]), np.array(src["n"]), np.array(src["tl"]), dc["th"], dc["c0"])
    else:
        hinge, n, tl, lf = _door_P0(t)
        door = (hinge, n, tl, dc["th"], dc["c0"])
    b.note("放下%s手" % ("右" if side == "right" else "左"), "不干活的那只手自然下垂")
    _arm_route(t, A, side, rest, door, T=3.0)
    return "%s arm hangs" % side


def close_(t, to=-16.0):
    """the whole closing in one command, as it was done at 17:20 (operator: "这次关门关的非常完美"), without the stops for
    looking: measure from inside - idle arm down - waist right, left hand to the lever - fingers in - close - pull while
    backing until the leaf stands against its frame - let go - arms down. NOT RUN ON THE ROBOT as one command yet."""
    b = t.b
    t0 = time.time()
    print("  " + here_(t), flush=True)
    try:
        print("  " + rest_(t, "right"), flush=True)
    except Fail as ex:
        print("  right arm: %s" % ex, flush=True)
    cpre(t, "left")
    cgrip(t, 0.0, 0.0, 50.0, True)
    r = ""
    ds, tried = 0.0, 0
    while tried < 3:                                          # along the lever: as planned; on its tall end -> 3 cm toward the plate; on nothing -> 2 cm toward the plate, then 2 cm toward the tip
        r = cgrip(t, ds, 0.0, 68.0)
        print("  " + r, flush=True)
        tried += 1
        if r.startswith("lever held"):
            break
        ds = 30.0 if "tall end" in r else (20.0 if tried == 1 else -40.0)
    if not r.startswith("lever held"):
        return "NOT CLOSED: the left jaws did not get the lever in 3 tries - hand still in, jaws open | look at wrist_grip, then door cgrip DS DZ / door crel"
    r = cpull(t, to, 0.40, 4.0, True)                          # 4 deg steps as on 17:20 (6 deg: offline the arm cannot follow)
    print("  " + r, flush=True)
    ok = "SHUT" in r or "taken to %.0f deg" % to in r
    if "slipped" in r or "cannot follow" in r or "holds the hand back" in r:
        return "NOT CLOSED: %s | hand still on / at the lever: look at door_pull, then door cpull / door crel" % r[:160]
    if not ok:                                                # 2026-11-25 review: a pull that ended early for another reason (no room behind) was let go and reported as shut
        return "NOT CLOSED: the pull ended early - %s | hand still on the lever: look at door_pull, then door cpull -16 xt 0.40 shut (goes on from here) / door crel" % r[:200]
    print("  " + crel(t), flush=True)
    t.arms_walk()
    f = None if b.dry else leaf_fit(t)
    return "door pulled shut by the left hand in %.0f s | lidar: %s | look at the picture: the two leaves flush, the seam dark" % (
        time.time() - t0, ("leaf at %.0f deg by the kept door plane" % math.degrees(f["th"])) if f else "leaf not seen (shut)")


def fix_(t):
    """measure only, from the corridor: the doorway with the right leaf open (any angle that leaves 0.7 m of the half
    empty in the wall line) - kept; the closing state starts anew. No motion."""
    if abs(t.b.waist) > 0.03:
        raise Fail("waist turned %.2f rad - straighten it first (down)" % t.b.waist)
    t.st["doorway"] = r = measure_open(t)
    t.st.pop("door_close", None)
    _dc(t)
    return "doorway kept: waist axis %.3f m before the door plane, %.3f m left of the hinge line, %+.1f deg from square | next: door leaf" % (
        r["now"]["dist"], r["now"]["lane"], math.degrees(r["now"]["skew"]))


def in_(t, depth=0.30, lane=0.52, pre=0.85):
    b = t.b
    b.note("进门洞", "垂臂，量开着右扇的门洞，走到右半扇门洞中线前，站正，直行进门洞，面朝屋里")
    t.arms_walk()
    t.st.pop("door_close", None)
    for it in range(4):
        t.st["doorway"] = measure_open(t)
        hinge, n, tl, lf = _door_P0(t)
        tgt = hinge + lane * tl - (pre + WAIST_O) * n + np.array([WAIST_O, 0.0])
        fx, fy = float(tgt[0]), float(tgt[1])
        dist, sq = math.hypot(fx, fy), math.atan2(n[1], n[0])
        lat = float(tgt @ tl)                               # sideways off the lane
        print("  lane point (%.2f m before the door, %.2f m left of the right frame edge): %.2f m ahead, %+.2f m to the left; square is %+.1f deg" % (
            pre, lane, fx, fy, math.degrees(sq)), flush=True)
        if b.dry and it >= 1:
            break
        if abs(lat) > 0.035 or float(tgt @ n) > 0.30 or float(tgt @ n) < -0.60:
            a1 = math.atan2(fy, fx)
            b.turn(wrap(a1))
            b.drive(dist)
            hinge, n, tl, lf = _door_P0(t)
            b.turn(wrap(math.atan2(n[1], n[0])))
        elif abs(sq) > 0.012:
            b.turn(sq)
        else:
            break
    hinge, n, tl, lf = _door_P0(t)
    go = float(n @ hinge) + float(depth)
    if abs(-float(hinge @ tl) - lane) > 0.06 or abs(math.atan2(n[1], n[0])) > 0.05:
        raise Fail("not on the lane after 4 tries (%.2f m left of the hinge line, asked %.2f; %+.1f deg) - not driving in" % (-float(hinge @ tl), lane, math.degrees(math.atan2(n[1], n[0]))))
    print("  on the lane: door plane %.3f m ahead, %.3f m left of the right frame edge, %+.1f deg | driving %.2f m straight in" % (
        float(n @ hinge), -float(hinge @ tl), math.degrees(math.atan2(n[1], n[0])), go), flush=True)
    done = b.drive(go)
    t.leave()
    hinge, n, tl, lf = _door_P0(t)
    _dc(t)
    return "drove %.2f m in | by the odometry: waist axis %.2f m beyond the door plane, %.2f m left of the right frame edge, %+.1f deg from square | next: view -0.09 0 (the lights), door leaf, door cpre right" % (
        done, -float(n @ hinge), -float(hinge @ tl), math.degrees(math.atan2(n[1], n[0])))


def cpre(t, side, wopt=None, nofix=False, mode=None):
    b = t.b
    if side not in ("left", "right"):
        raise Fail("door cpre right|left")
    dc = _dc(t)
    if dc.get("hand"):
        raise Fail("the %s hand holds the lever - door crel first" % dc["hand"])
    mode = mode or "level"                                    # operator 2026-11-25 14:45: jaws on the top and bottom faces of the lever
    if abs(b.waist) > 0.03:
        _soft(b, max(1.5, abs(b.waist) / 0.25), waist=[0.0])
    print("  " + leaf(t), flush=True)
    hinge, n, tl, lf = _door_P0(t)
    th = dc["th"]
    dc["rear_free"], near = _rear_free(t)
    print("  behind: %s" % ("nothing within 2.8 m" if near is None else "nearest thing %.2f m behind the body -> may reverse %.2f m" % (near, dc["rear_free"])), flush=True)
    b.note("准备夹门把手", "%s手夹爪张开，%s，停在离把手 7 cm 处" % ("右" if side == "right" else "左", "从上往下、一指伸到把手和门之间" if mode == "top" else "手指顺着门扇、左右夹，一指伸到把手和门之间" if mode == "pinch" else "手指水平、上下夹"))
    # top: the lever 13 cm below the pelvis = where the hands pick things off the table (lift about 770)
    want = float(np.clip((dc["z"] + (0.13 if mode == "top" else -0.10) - L.PELVIS_Z0) * 1000.0, 20.0, 820.0))
    if abs(b.lift_now - want) > 15:
        b.lift_to(want)
    H = np.r_[_W2P0(t, dc["lever_w"]), dc["z"] - (L.PELVIS_Z0 + b.lift_now / 1000.0)]
    fu, fm = _leaf_dirs(n, tl, th)
    fx = {"top": C_FIX_TOP, "pinch": C_FIX_PINCH, "level": C_FIX}[mode][side] if not nofix else (0.0, 0.0, 0.0)
    H = H + fx[0] * np.r_[fu, 0.0] + fx[1] * np.r_[fm, 0.0] + fx[2] * UPV
    print("  lever point moved by the kept corrections for the %s hand: %+.0f mm along the leaf, %+.0f mm off its face, %+.0f mm up" % (side, fx[0] * 1000, fx[1] * 1000, fx[2] * 1000), flush=True)
    o = "right" if side == "left" else "left"
    door = (hinge, n, tl, th, dc["c0"])
    w = 0.0
    if side == "left" and mode != "top":
        # the lever is still right of the middle of the body when the right hand has to let go (offline: its arm lies along
        # the leaf from about 68 deg on). The waist turns right until the lever stands where the left hand takes it
        # naturally (0.48 m ahead, 4 cm left, in the frame of the upper body) and turns back while the door closes.
        w = float(np.clip(math.atan2(H[1], H[0]) - math.atan2(0.04, 0.48), -0.50, 0.0)) if wopt is None else float(np.clip(wopt, -0.55, 0.55))
        if abs(w) < 0.03:
            w = 0.0
    if side == "right" and mode == "level":
        w = C_WR * float(np.clip((math.radians(68.0) - th) / math.radians(28.0), 0.0, 1.0)) if wopt is None else float(np.clip(wopt, -0.55, 0.55))
    X, cd0 = _axes(mode, side, n, tl, th, w)
    A = _wide(t, mrarm.Arms(b.cal, None, None, w), side)
    if abs(w) > 0.0:
        print("  waist to %+.2f rad: gap of the %s arm (as it is) to the door after the turn %.0f mm" % (w, o, _clear(A, o, b.q(o), *door, fingers=True) * 1000), flush=True)
        y0 = b.state()["odom"][2]
        _soft(b, max(1.5, abs(w) / 0.25), waist=[w])
        print("  odometry heading before / after the waist turn: %+.3f / %+.3f (it follows the waist; the door is kept in the base frame)" % (y0, b.state()["odom"][2]), flush=True)
    other = A.spheres(o, b.q(o))
    X0, got, why = X, None, ""
    for dphi in ((0.0,) if mode == "top" else (0.0, 10.0, -8.0, 20.0) if mode == "pinch" else (0.0, 10.0, 20.0, -10.0, 30.0, -20.0, 40.0)):  # the scheduled finger direction first, then turned a little
        X, cdx = _axes(mode, side, n, tl, th, w, dphi)
        try:
            q, Y, cost = _vpose(A, side, H - C_PRE * X, X, other, door, need=0.0, cd=None if mode == "level" else cdx, zup=mode == "pinch")
            _line(A, side, q, H - C_PRE * X, [(C_PRE + C_INS) * X], X, Y, other)       # the way in must exist
            got = dphi
            break
        except Fail as ex:
            why = str(ex)
    if got is None:
        raise Fail("the %s hand cannot take the lever from here (%s)" % (side, why))
    if got:
        print("  fingers turned %+.0f deg from the planned direction (the planned one cannot be reached)" % got, flush=True)
    print("  %s hand (%s grasp): lever at x %.2f y %+.2f z %+.2f (P) | fingers %s | largest joint step from INIT %.2f rad | gap to the door %.0f mm | joints %s" % (
        side, mode, H[0], H[1], H[2], ("down, leaning %.0f deg toward the door, jaws across the lever" % math.degrees(C_TILT)) if mode == "top" else
        ("along the leaf (%.0f deg into it), jaws sideways across the lever, camera on top" % (math.degrees(C_PSI) + got)) if mode == "pinch" else
        ("%.0f deg to the right of straight ahead, jaws up-down" % -math.degrees(math.atan2(X[1], X[0]))), cost, _clear(A, side, q, *door) * 1000, np.round(q, 2).tolist()), flush=True)
    b.gaze(H)
    _arm_route(t, A, side, q, door)
    b.set_grip(side, L.reading_for(side, C_OPEN[mode]), T=0.7)
    if not b.dry:
        print("  %s jaws: asked %.0f mm, read %.0f mm" % (side, C_OPEN[mode], L.open_mm(side, b.grip(side))), flush=True)
    dc["pre"] = {"side": side, "p": (H - C_PRE * X).tolist(), "q": q.tolist(), "X": X.tolist(), "Y": Y.tolist(), "th": th, "adv": 0.0,
                 "odom": list(b.state()["odom"][:3]), "hinge": hinge.tolist(), "n": n.tolist(), "tl": tl.tolist(), "w": w, "dphi": got, "mode": mode}
    b.peek("wrist_pre", src="wrist_" + side)
    try:
        t.view()
    except Exception as e:  # noqa: BLE001
        print("  view failed:", e, flush=True)
    return "WAITING | %s fingertips 7 cm short of the lever (%s), jaws open | look at wrist_pre and view, then: door cgrip [DS DZ DM mm] [look]" % (
        side, "above it, one finger to go between lever and leaf" if mode == "top" else "in line with it, one finger to go between lever and leaf" if mode == "pinch" else "one finger to go over it and one under")


def cgrip(t, ds=0.0, dz=0.0, ins=25.0, look=False, dm=0.0, thin=False):
    b = t.b
    dc = _dc(t)
    pr = dc.get("pre")
    if not pr:
        raise Fail("door cpre right|left first")
    if np.abs(np.array(b.state()["odom"][:2]) - np.array(pr["odom"][:2])).max() > 0.03:
        raise Fail("the base moved since door cpre - door cpre again")
    side = pr["side"]
    hinge, n, tl = np.array(pr["hinge"]), np.array(pr["n"]), np.array(pr["tl"])
    u, m = _leaf_dirs(n, tl, pr["th"])
    A = _wide(t, mrarm.Arms(b.cal, None, None, b.waist), side)
    o = "right" if side == "left" else "left"
    other = A.spheres(o, b.q(o))
    X, Y = np.array(pr["X"]), np.array(pr["Y"])
    p0 = np.array(pr["p"])
    q0 = b.q(side) if not b.dry else np.array(pr["q"])
    more = C_PRE + ins / 1000.0 - pr["adv"]
    steps = [ds / 1000.0 * np.r_[u, 0.0] + dm / 1000.0 * np.r_[m, 0.0] + dz / 1000.0 * UPV]
    if more > 0.004:
        steps += [0.5 * more * X, 0.5 * more * X]
    way = _line(A, side, q0, p0, steps, X, Y, other)
    b.note("夹住门把手", "修正：沿门扇 %+.0f、上下 %+.0f、离门面 %+.0f mm，手指伸到把手上下，合爪" % (ds, dz, dm))
    b.gaze(p0 + C_PRE * X)
    for i, (qq, pp) in enumerate(way):
        if i == 0 and abs(ds) + abs(dz) + abs(dm) < 0.5:
            continue
        e = _soft(b, 0.8, **{side: qq})
        print("  %s: settled error %.3f rad" % ("corrected" if i == 0 else "in %.0f mm" % ((pr["adv"] + more * i / 2) * 1000), e), flush=True)
    pr.update(p=way[-1][1].tolist(), q=way[-1][0].tolist(), adv=pr["adv"] + max(0.0, more))
    b.peek("wrist_in", src="wrist_" + side)
    if look:
        return "WAITING | %s fingers are in (tips %.0f mm past the lever line), jaws still open | look at wrist_in, then: door cgrip [DS DZ] (closes) or door crel" % (side, ins)
    held, wmm, rd = b.close_on(side, squeeze=5.0)              # the jaws stay asked fully shut: all the squeeze the gripper has
    time.sleep(0.2)
    b.peek("wrist_grip", src="wrist_" + side)
    b.peek("door_grip", src="head")
    if held and rd > 3.5:                                     # jaws stalled wide open on something (16:50: on the lever's tip) - that is not a hold
        held = False
    if held and wmm > C_THICK and not thin and not b.dry:
        # 2026-11-27: closed at 31 mm, the pull began with errors of 0.06-0.09 rad and "slipped" (the jaws then closed to 13 mm)
        b.set_grip(side, L.reading_for(side, C_OPEN[pr.get("mode", "level")]), T=0.7)
        return "NOT HELD: the %s jaws stopped at %.0f mm (reading %.2f) - on the tall end of the lever, not on its flat part (10-15 mm) - jaws open again, hand still in | door cgrip 30 0 0 ins %.0f (3 cm toward the plate), or door crel" % (side, wmm, rd, ins)
    if not held and thin:
        # MEASURED 2026-11-25 14:25: the lever is a flat blade a few mm thick toward its tip - the jaws close on it down to a
        # reading of 0.50 ("nothing") while the wrist picture shows it between the fingers. thin = the picture decides:
        # the jaws stay shut on it, asked a little further than shut so that they keep squeezing.
        b.c.move(T=0.3, wait=False, **{"grip_" + side: 0.47})
        time.sleep(0.4)
        held, wmm = True, max(0.0, L.open_mm(side, b.grip(side)))
    if not held:
        b.set_grip(side, L.reading_for(side, C_OPEN[pr.get("mode", "level")]), T=0.7)
        return "NOT HELD: the %s jaws closed on nothing (reading %.2f) - jaws open again, hand still in | look at wrist_in / wrist_grip, then door cgrip DS DZ again, or door crel" % (side, rd)
    dc["hand"] = side
    mode = pr.get("mode", "level")
    cdr = _axes(mode, side, n, tl, pr["th"], pr.get("w", 0.0), pr.get("dphi", 0.0))[1]
    dc["grip"] = {"X": X.tolist(), "sg": 1.0 if float(Y @ cdr) > 0 else -1.0, "mode": mode, "thin": bool(thin and rd < 0.62), "q": way[-1][0].tolist(), "p": way[-1][1].tolist(),
                  "hinge": hinge.tolist(), "n": n.tolist(), "tl": tl.tolist(), "w": pr.get("w", 0.0), "th": pr["th"], "dphi": pr.get("dphi", 0.0)}
    t.st["door"] = {"hand": side, "pulled": 0.0}
    return "lever held by the %s hand | %.0f mm between the jaws (reading %.2f) | next: door cpull" % (side, wmm, rd)


def _rear_free(t):
    """metres the body may reverse by what the lidar sees behind it now (the corridor and the doorway are not in the map)"""
    if t.b.dry:
        return 2.0, None
    import mrmap
    pb = mrmap._scan(0.8)
    # MEASURED 2026-11-25 15:05: the shared rear check looks at a strip +-0.30 m wide; with the arms hanging the robot is
    # wider (about +-0.36) and its left side met the edge of the closed left leaf while backing out. Here: +-0.38.
    q = pb[(pb[:, 2] > 0.03) & (pb[:, 2] < 1.3) & (np.abs(pb[:, 1]) < 0.28) & (pb[:, 0] < -0.31) & (pb[:, 0] > -2.8)]      # 0.38 took the two sides of the doorway itself (0.36 and 0.46 away) for things behind
    if len(q) < 3:
        return 2.0, None
    near = float(np.sort(-q[:, 0])[2]) - 0.303
    return max(0.0, near - 0.10), near


def _back(t, m, side=None, q=None, v=0.05, w=None):
    """reverse m metres slowly while (optionally) one arm goes to q in the same time -> metres by the odometry"""
    b = t.b
    tg = {} if q is None else {side: [float(x) for x in q], "grip_" + side: [0.5]}
    if w is not None:
        tg["waist"] = [float(w)]
    if b.dry:
        if tg:
            b.move(T=m / v + 0.4, **tg)
        b.drive(-m)
        return m
    o0 = np.array(b.state()["odom"], float)
    if tg:
        b.c.move(T=m / v + 0.5, wait=False, **tg)
    b.c.drive(-float(m), v=v)
    time.sleep(0.3)
    if b.faults():
        b.c.call("stop")
        raise Fail(f"MOTOR FAULT {b.faults()} - stopped")
    o1 = np.array(b.state()["odom"], float)
    return -float((o1[:2] - o0[:2]) @ np.array([math.cos(o0[2]), math.sin(o0[2])]))


def cpull(t, to=None, xt=None, step=4.0, shut=False):
    b = t.b
    dc = _dc(t)
    side = dc.get("hand")
    if not side:
        raise Fail("no hand holds the lever - door cpre, door cgrip first")
    g = dc["grip"]
    to = (64.0 if side == "right" else 0.0) if to is None else float(to)      # operator 15:50: the right hand starts, the left hand finishes
    xt = (0.42 if side == "right" else 0.47) if xt is None else float(xt)
    o = "right" if side == "left" else "left"
    # the door in the base frame as it was taken at cpre (waist straight); from here on only the base's own straight
    # reverse changes it - no odometry heading (it turns with the waist and drifts while the robot stands)
    hinge, n, tl = np.array(g["hinge"], float), np.array(g["n"], float), np.array(g["tl"], float)
    w = float(b.waist)
    wg, thg = float(g.get("w", 0.0)), float(g.get("th", dc["th"]))
    A = _wide(t, mrarm.Arms(b.cal, None, None, w), side)
    q = b.q(side) if not b.dry else np.array(g["q"])
    tip = A.tip(side, q) if not b.dry else np.array(g["p"])
    G = tip - C_INS * np.array(g["X"])                        # the middle line of the lever as the hand has it
    c0 = float(dc["c0"])
    if C_HINGE_FIT and g.get("th") is not None and not g.get("pulled"):
        # MEASURED 2026-11-25 15:40: with the hinge from the doorway measurement the hand had the lever "0.78 m from the
        # hinge" (it is 0.74), the hand's arc left the door's arc and from 42 deg on pulled the lever out of the jaws.
        # The hinge is therefore put where the held point and the leaf direction (lidar, at cpre) say it is.
        u0, m0 = _leaf_dirs(n, tl, float(g["th"]))
        h_new = G[:2] - C_R * u0 - (c0 + OFF_LEVER) * m0
        print("  hinge moved by %+.0f mm ahead, %+.0f mm left to fit the held point (lever 0.74 m from it)" % ((h_new - hinge)[0] * 1000, (h_new - hinge)[1] * 1000), flush=True)
        hinge = h_new
    g["pulled"] = True
    grip0 = b.grip(side) if not b.dry else 0.0
    v = G[:2] - hinge
    rho, al = float(np.linalg.norm(v)), math.atan2(float(v @ n), float(v @ tl))
    dl = -math.atan2(c0 + OFF_LEVER, C_R)                     # the lever stands off the hinge line: its polar angle is that much less than the leaf's
    z = float(G[2])
    mode = g.get("mode", "level")
    print("  the hand has the lever %.3f m from the hinge, leaf at %.0f deg (by the hand) | to %.0f deg in %.0f deg steps, base backs once the lever is nearer than %.2f m | waist %+.2f" % (
        rho, math.degrees(al - dl), to, step, xt, w), flush=True)
    b.note("拉门" if side == "right" else "边后退边带门", "%s手带着把手沿门的弧线走到门扇 %.0f°；把手近于身前 %.2f m 时底盘后退" % ("右" if side == "right" else "左", to, xt))
    b.gaze(G)
    free = float(dc.get("rear_free", 0.0))
    if abs(w) < 0.03:
        free, near = _rear_free(t)
        print("  behind: %s" % ("nothing within 2.8 m" if near is None else "nearest thing %.2f m behind the body -> may reverse %.2f m" % (near, free)), flush=True)
    al_to = math.radians(to) + dl
    th_end = math.radians(50.0)                               # the waist is straight again by here
    why, backed, e, since, errs, pushes, er = "", 0.0, 0.0, 0.0, [], 0, 0.0
    straight = False
    s_ok = side == "left" and mode != "top" and not os.environ.get("MR_DOOR_NOSTRAIGHT")
    while al > al_to + 1e-3:
        if s_ok and al - dl <= math.radians(C_STRAIGHT) + 1e-6:
            straight = True
            break
        al2 = max(al_to, al - math.radians(step))
        th2 = al2 - dl
        u2, m2 = _leaf_dirs(n, tl, th2)
        G2 = hinge + rho * (math.sin(al2) * n + math.cos(al2) * tl)
        back = max(0.0, xt - float(G2[0]))
        while float((C_CORNER - (hinge + np.array([back, 0.0]))) @ m2) - c0 < C_CGAP and back < 0.5:      # the leaf must not reach the base's corner
            back += 0.01
        if back < 0.012:
            back = 0.0
        if back > free and abs(w) < 0.03:
            free, near = _rear_free(t)
        if back > free:
            why = "no room behind to back off %.2f m (the lidar saw room for %.2f m)" % (back, free)
            break
        w2 = 0.0
        if side == "left" and mode != "top":
            # MEASURED 2026-11-25 16:20 and 16:40: with the waist straight again at 50 deg the left arm was all but
            # stretched out (lever 0.52-0.53 m ahead, error 0.075 rad) and the lever slid out of the jaws at 47-50 deg,
            # twice. Operator: "不能光靠底盘，手臂应该灵活一点". The waist now stays turned right (left shoulder forward)
            # longer: it comes back between 70 and 30 deg (offline it cannot stay fully turned below 60 deg), and the leaf may pass
            # the base's corner at 2 cm instead of 4, so that the lever stays 3-4 cm nearer.
            w0 = wg if abs(wg) > 0.0 else -C_WR
            w2 = w0 * float(np.clip((th2 - math.radians(30.0)) / math.radians(40.0), 0.0, 1.0))      # full at 70 deg and above, half at 50, straight at 30
            if abs(wg) < 1e-6:                                # taken at a smaller angle with the waist straight: never further than that
                w2 = max(w2, -abs(w) - math.radians(4.0) * 2.0) if th2 < thg else w2
        if side == "right" and mode == "level":
            # the lever comes across the front of the body to its left side: the waist turns left with it (0 at 68 deg,
            # C_WR at 40 deg and below) so that the right hand keeps working in front of its own shoulder
            w2 = max(wg, C_WR * float(np.clip((math.radians(68.0) - th2) / math.radians(28.0), 0.0, 1.0)))
        A2 = _wide(t, mrarm.Arms(b.cal, None, None, w2), side)
        other = A2.spheres(o, b.q(o))
        X2, cd = _axes(mode, side, n, tl, th2, w2, float(g.get("dphi", 0.0)))
        cd = g["sg"] * cd
        h2 = hinge + np.array([back, 0.0])
        tip2 = np.r_[G2 + np.array([back, 0.0]), z] + C_INS * X2
        q2, info = A2.ik(side, tip2, X2, cd, [q], clear=0.0, other=other, pos_tol=0.008, ang_tol=8.0, fixed_sign=True, ref=q, near=0.7)
        if q2 is None:
            if s_ok and al - dl <= math.radians(C_STRAIGHT_IK):
                print("  no posture for the next step of the arc (%s) - the rest is pulled straight" % info, flush=True)
                straight = True
                break
            why = "the %s arm cannot follow the door any further (%s)" % (side, info)
            break
        got = 0.0
        # 2026-11-25 15:50 (inference from the readings: after a slip the jaws stayed at 1.08-1.15 instead of closing to what
        # was asked): an arm command freezes the gripper where it is, so the squeeze asked after closing was gone with
        # the first arm step and the lever slid out. Every command of the pull now carries the jaws "fully shut".
        tg = {side: q2, "grip_" + side: [0.5]}
        if abs(w2 - w) > 1e-4:
            tg["waist"] = [w2]
        if back > 0.0:
            got = _back(t, back, side, q2, w=w2 if "waist" in tg else None)
            backed += got
            free -= got
            since += got
            if not b.dry and abs(got - back) > 0.008:         # the base went a little short / long: the hand goes where the lever really is
                h2 = hinge + np.array([got, 0.0])
                q3, info = A2.ik(side, np.r_[G2 + np.array([got, 0.0]), z] + C_INS * X2, X2, cd, [q2], clear=0.0, other=other, pos_tol=0.008, ang_tol=8.0,
                                 fixed_sign=True, ref=q2, near=0.7)
                if q3 is not None:
                    q2 = q3
                    tg[side] = q2
            e = _soft(b, 0.35, **tg)
        else:
            e = _soft(b, 0.5 if "waist" not in tg else max(0.5, abs(w2 - w) / 0.25), **tg)
        hinge, al, q, w, A = h2, al2, q2, w2, A2
        if not b.dry:
            # 2026-11-25 17:05: the hinge is known to 3-5 cm only (the hand "has the lever 0.775-0.79 m from the hinge", it
            # is 0.74) and a hand led round a circle about the wrong centre pushes into the door or pulls off it: errors
            # of 0.16-0.22 rad, the lever out of the jaws. The door itself shows where its circle is: the soft arm is held
            # on it. After every step the centre moves by the part of (where the hand is - where it was sent) that lies
            # along the leaf.
            ta = A.tip(side, b.q(side))
            ur = (G2 - (hinge - np.array([back if back > 0.0 else 0.0, 0.0]) + np.array([got, 0.0])))
            ur = ur / max(1e-9, float(np.linalg.norm(ur)))
            er = float((ta - A.tip(side, q))[:2] @ ur)
            er = float(np.clip(er, -0.03, 0.03))
            hinge = hinge + er * ur
            fitmsg = " | centre moved %+.0f mm along the leaf" % (er * 1000)
        else:
            fitmsg = ""
        g.update(q=np.asarray(q).tolist(), p=A.tip(side, q).tolist(), X=X2.tolist(), hinge=hinge.tolist(), w=w)
        dc["th"] = th2
        ga = _clear(A, side, q, hinge, n, tl, th2, c0)
        go = _clear(A, o, b.q(o), hinge, n, tl, th2, c0, fingers=True)
        print("  leaf %3.0f deg | base back %.3f m (asked %.3f; waist axis %+.2f m beyond the door plane) | waist %+.2f | lever at x %.2f y %+.2f | settled error %.3f rad | jaws %.2f | gaps: corner %.0f, this arm %.0f, other arm %.0f mm" % (
            math.degrees(th2), got, back, -float(n @ hinge), w, float(A.tip(side, q)[0]), float(A.tip(side, q)[1]), e, b.grip(side) if not b.dry else 0.0,
            (float((C_CORNER - hinge) @ m2) - c0) * 1000, ga * 1000, go * 1000) + fitmsg, flush=True)
        errs.append(e)
        if shut and th2 < math.radians(10.0) and len(errs) > 4:
            # the leaf against its frame: the hand is held back (error above what the way here had) or the centre keeps
            # being pulled the same way. 17:20: from 0 to -8 deg by the kept numbers the centre moved +2, +3, +6 mm.
            pushes = pushes + 1 if (not b.dry and er >= 0.005) else 0
            if e > float(np.median(errs[:-1])) + 0.02 or pushes >= 2:
                why = "SHUT - the leaf stands against its frame (error %.3f rad, way here %.3f)" % (e, float(np.median(errs[:-1])))
                break
        if e > 0.20:                                          # (0.12 until 16:30: the left hand took the door along 45 deg at 0.07-0.11)
            why = "the door holds the hand back (error %.2f rad)" % e
            break
        if not b.dry and (not b.still_held(side) or b.grip(side) < grip0 - 0.30) and not g.get("thin"):
            why = "the lever slipped out of the jaws (reading %.2f, was %.2f)" % (b.grip(side), grip0)
            break
        if since > 0.25 and abs(w) < 0.03 and al > al_to + 1e-3:       # a fresh look behind every 25 cm of reverse
            free, near = _rear_free(t)
            since = 0.0
    if straight and not why:
        lim = rho * (math.sin(al) - math.sin(al_to))
        print("  from %.0f deg: arm held as it is, base straight back in %.0f mm steps until the frame holds the leaf (two steps in a row with the error %.3f rad or the arm torque %.1f above the last quiet step), at most %.2f m" % (
            math.degrees(al - dl), C_SSTEP * 1000, C_SHUT_E, C_SHUT_TQ, lim), flush=True)
        pulled, hits, qe, qt = 0.0, 0, None, 0.0

        def _tau():
            return np.mean([np.array(b.state()["tau_est"][side], float) for _ in range(4)], axis=0) if not b.dry else np.zeros(7)
        tau0 = _tau()
        while pulled < lim - 0.003:
            stp = min(C_SSTEP, lim - pulled)
            if stp > free and abs(w) < 0.03:
                free, near = _rear_free(t)
            if stp > free:
                why = "no room behind to back off %.2f m (the lidar saw room for %.2f m)" % (stp, free)
                break
            got = _back(t, stp, side, q, v=0.04)
            e = _soft(b, 0.25, **{side: q, "grip_" + side: [0.5]})
            backed += got
            free -= got
            since += got
            pulled += got if got > 0.002 else stp             # a base that does not move must not keep this going for ever
            hinge = hinge + np.array([got, 0.0])
            al = math.asin(max(-1.0, min(1.0, math.sin(al) - got / rho)))
            dc["th"] = al - dl
            g.update(hinge=hinge.tolist())
            tq = float(np.linalg.norm(_tau() - tau0))
            if qe is None:
                qe, qt = e, tq
            # 2026-12-02 20:04 (operator: "继续往后点，没拉上！" "一直往后拉！到拉不动"): with the arm strained along the arc (settled error
            # 0.06-0.07 rad all the way, as on 11-30) the error half of this rule fired on noise (0.064 -> 0.076) at 3 deg, three
            # pulls in a row, while the base still backed its full 5 cm each time and the leaf went 2 -> -2 -> -6 deg; the torque
            # stayed 0.6-1.4. Every pull that really met the frame shows the torque: 2.27 -> 4.02 -> 4.65 (11-27), 2.48 -> 6.92 ->
            # 8.33 (11-30), 2.19 -> 5.25 (12-02 20:41). So the torque alone decides. MR_DOOR_SHUT_ERR=1 = the rule as it was.
            hit = tq > qt + C_SHUT_TQ or (bool(os.environ.get("MR_DOOR_SHUT_ERR")) and e > qe + C_SHUT_E)
            hits = hits + 1 if hit else 0
            print("  straight back %.3f m, %.3f in all (leaf about %.0f deg by the hand; waist axis %+.2f m beyond the door plane) | settled error %.3f rad (last quiet step %.3f) | arm torque since the first step %.2f (%.2f)%s | jaws %.2f" % (
                got, pulled, math.degrees(al - dl), -float(n @ hinge), e, qe, tq, qt, " | held back" if hit else "", b.grip(side) if not b.dry else 0.0), flush=True)
            if hits >= 2 or (bool(os.environ.get("MR_DOOR_SHUT_ERR")) and e > qe + 0.03):
                why = "SHUT - the leaf stands against its frame (error %.3f rad, torque %.2f; last quiet step %.3f, %.2f)" % (e, tq, qe, qt)
                break
            if not hit:
                qe, qt = e, tq
            if not b.dry and (not b.still_held(side) or b.grip(side) < grip0 - 0.30) and not g.get("thin"):
                why = "the lever slipped out of the jaws (reading %.2f, was %.2f)" % (b.grip(side), grip0)
                break
            if since > 0.25 and abs(w) < 0.03:
                free, near = _rear_free(t)
                since = 0.0
    b.peek("wrist_pull", src="wrist_" + side)
    b.peek("door_pull", src="head")
    dc["rear_free"] = free
    if True:                                                  # put the door back into world coordinates as the base now stands
        # (also with the waist turned: _pose0 takes the waist out of the heading. 16:55: skipping this left the doorway
        # 4 cm off after a pull that had backed 9 cm with the waist turned, and the next pull fought the door)
        o_, a_ = _pose0(t)
        dw = t.st["doorway"]
        dw["hinge"] = [float(x) for x in _P2W0(t, hinge)]
        dw["yaw"] = float(a_ + math.atan2(n[1], n[0]))
    t.leave()
    f = None if (b.dry or abs(b.waist) > 0.03) else leaf_fit(t)
    return "leaf taken to %.0f deg by the %s hand, base backed %.2f m%s | lidar: %s | hand still on the lever (door crel lets go%s)" % (
        math.degrees(al - dl), side, backed, (" | STOPPED: " + why) if why else "",
        ("leaf at %.0f deg (%d points)" % (math.degrees(f["th"]), f["n"])) if f else "leaf not measured",
        "; door cpre left takes over" if side == "right" else "; door latch if it is not shut")


def crel(t):
    b = t.b
    dc = _dc(t)
    side = dc.get("hand") or (dc.get("pre") or {}).get("side")
    if not side:
        raise Fail("no hand at the lever")
    A = _wide(t, mrarm.Arms(b.cal, None, None, b.waist), side)
    o = "right" if side == "left" else "left"
    other = A.spheres(o, b.q(o))
    src = dc.get("grip") or dc.get("pre")
    X = np.array(src["X"])
    q = b.q(side) if not b.dry else np.array(src["q"])
    Y = A.dex(side, q)[:3, 1]
    b.note("松开门把手", "张开夹爪，手沿原方向直线退出，%s" % ("右手收到身前等着" if side == "right" else "左臂回预备姿态"))
    b.set_grip(side, L.reading_for(side, C_OPEN[src.get("mode", "level")]), T=0.7, wait=0.2)
    try:
        for qq, _ in _line(A, side, q, A.tip(side, q), [-0.045 * X, -0.045 * X], X, Y, other):
            _soft(b, 0.6, **{side: qq})
    except Fail as ex:
        print("  straight way out ends early: %s" % ex, flush=True)
    b.peek("wrist_out", src="wrist_" + side)
    hinge, n, tl = (np.array(src[k], float) for k in ("hinge", "n", "tl"))
    door = (hinge, n, tl, dc["th"], dc["c0"])
    dc.pop("hand", None); dc.pop("grip", None); dc.pop("pre", None)
    t.st.pop("door", None)
    if side == "right":
        _arm_route(t, A, side, np.array(C_PARK_R), door, T=2.0, only_straight=True)
    else:
        _arm_route(t, A, side, np.array(mrarm.INIT[side]), door)
    b.set_grip(side, 0.5, T=0.5)
    t.leave()
    try:
        t.view()
    except Exception as ex:  # noqa: BLE001
        print("  view failed:", ex, flush=True)
    f = None if (b.dry or abs(b.waist) > 0.03) else leaf_fit(t)
    return "%s hand off the lever, arm %s | %s" % (side, "waiting in front of the belly (it comes down with `down` once the door is shut)" if side == "right" else "at INIT",
                                                ("leaf at %.0f deg by the lidar" % math.degrees(f["th"])) if f else "leaf not seen by the lidar")


def latch(t, down=150.0, back=30.0):
    b = t.b
    dc = _dc(t)
    side = dc.get("hand")
    if not side:
        raise Fail("no hand holds the lever")
    g = dc["grip"]
    A = _wide(t, mrarm.Arms(b.cal, None, None, b.waist), side)
    o = "right" if side == "left" else "left"
    other = A.spheres(o, b.q(o))
    q = b.q(side) if not b.dry else np.array(g["q"])
    X = np.array(g["X"])
    Y = A.dex(side, q)[:3, 1]
    nd = int(max(1, round(down / 15.0)))
    way = _line(A, side, q, A.tip(side, q), [-(down / 1000.0 / nd) * UPV] * nd, X, Y, other)
    b.note("压着把手把门带严", "把手往下压 %.0f mm，底盘再退 %.0f mm，然后抬手让锁舌弹出" % (down, back))
    for i, (qq, _) in enumerate(way):
        e = _soft(b, 0.5, **{side: qq})
        print("  down %3.0f mm: settled error %.3f rad" % ((i + 1) * down / nd, e), flush=True)
    got = 0.0
    if back > 1.0:
        free, near = _rear_free(t)
        if free < back / 1000.0:
            print("  not backing: the lidar sees something %.2f m behind" % (near or 0.0), flush=True)
        else:
            got = _back(t, back / 1000.0, v=0.04)
            time.sleep(0.4)
    b.peek("door_latch", src="head")
    q_up = np.asarray(q, float)
    _soft(b, 1.0, **{side: way[len(way) // 2][0]})
    e = _soft(b, 1.0, **{side: q_up})
    g.update(q=q_up.tolist())
    f = None if b.dry else leaf_fit(t)
    return "lever pressed %.0f mm (asked), base backed %.3f m, lever let up (error %.3f rad) | %s | hand still on the lever: door crel" % (
        down, got, e, ("leaf at %.0f deg by the lidar" % math.degrees(f["th"])) if f else "leaf not seen by the lidar (shut, or hidden)")


def close_run(t, op, a, pos, opt):
    if op == "in":
        return in_(t, pos[0] if pos else 0.30, pos[1] if len(pos) > 1 else 0.52)
    if op == "leaf":
        return leaf(t)
    if op == "here":
        return here_(t)
    if op == "fix":
        return fix_(t)
    if op == "close":
        return close_(t, pos[0] if pos else -16.0)
    if op == "rest":
        return rest_(t, next((v for v in a if v in ("left", "right")), ""))
    if op == "cpre":
        return cpre(t, next((v for v in a if v in ("left", "right")), ""), opt.get("waist"), "nofix" in a, next((v for v in a if v in ("level", "top", "pinch")), None))
    if op == "cgrip":
        return cgrip(t, pos[0] if pos else 0.0, pos[1] if len(pos) > 1 else 0.0, opt.get("ins", 25.0), "look" in a, pos[2] if len(pos) > 2 else 0.0, "thin" in a)
    if op == "cpull":
        return cpull(t, pos[0] if pos else None, opt.get("xt"), opt.get("step", 4.0), "shut" in a)
    if op == "crel":
        return crel(t)
    if op == "latch":
        return latch(t, opt.get("down", 150.0), opt.get("back", 30.0))
    raise Fail("door in | leaf | cpre | cgrip | cpull | crel | latch")


def run(t, op, a):
    nums, rest = [], []
    for v in a:
        try:
            nums.append(float(v))
        except ValueError:
            rest.append(v)
    opt = {}
    a = list(a)
    for key in ("down", "push", "sweep", "deep", "gap", "pre", "up", "depth", "ins", "back", "xt", "step", "open", "waist", "left"):
        if key == "left" and op != "swready":             # 2026-12-02: `door cpre left` crashed here (IndexError) - `left MM` is swready's option only
            continue
        if key in a:
            i = a.index(key)
            if i + 1 >= len(a):
                raise Fail("door %s: `%s` needs a number after it" % (op, key))
            opt[key] = float(a[i + 1])
            a[i + 1] = key                                    # not a positional number any more
    pos = []
    for v in a:
        try:
            pos.append(float(v))
        except ValueError:
            pass
    if op == "look":
        return look(t)
    if op == "angle":
        return angle(t)
    if op == "face":
        return face(t, pos[0] if pos else 1.0, pos[1] if len(pos) > 1 else None)
    if op == "handle":
        if len(pos) < 2:
            raise Fail("door handle U V")
        return handle(t, pos[0], pos[1])
    if op == "ready":
        return ready(t, pos[0] if pos else 0.52)
    if op == "press":
        return press(t, pos[0] if pos else 0.0, pos[1] if len(pos) > 1 else 0.0, opt.get("down", 180.0), opt.get("push", 0.0))
    if op == "open":
        return open_(t, pos[0] if pos else 0.55, opt.get("sweep", -0.50))
    if op == "out":
        bad = [v for v in rest if v != "map"]
        if bad:                                               # a mistyped `map` must not fall back to the drive by the odometry
            raise Fail("door out [M] [LANE] [map] - not understood: %s" % " ".join(bad))
        return out(t, pos[0] if pos else 1.60, pos[1] if len(pos) > 1 else 0.46, "map" in rest)
    if op == "sw":
        if len(pos) < 2:
            raise Fail("door sw U V")
        return sw(t, pos[0], pos[1])
    if op == "swready":
        return swready(t, pos[0] if pos else 0.50, opt.get("gap", 25.0), opt.get("pre", 60.0), opt.get("up", 25.0), opt.get("left"))
    if op == "swpress":
        return swpress(t, pos[0] if pos else 0.0, pos[1] if len(pos) > 1 else 0.0, opt.get("deep", 30.0), opt.get("depth"), "stay" in a)
    if op in ("in", "leaf", "here", "fix", "rest", "close", "cpre", "cgrip", "cpull", "crel", "latch"):
        return close_run(t, op, a, pos, opt)
    raise Fail("door in [DEPTH] [LANE] | leaf | cpre right|left [waist RAD] [nofix] [pinch|level|top] | cgrip [DS DZ] [ins MM] [look] [thin] | cpull [DEG] [shut] [xt M] [step DEG] | crel | latch [down MM] [back MM] | door look | face [D] [LANE] | handle U V | ready [D] | press [DY DZ] [down MM] [push MM] | open [M] [sweep RAD] | angle | out [M] [LANE] | sw U V | swready [D] [gap MM] [pre MM] [up DEG] [left MM] | swpress [DY DZ] [deep MM | depth MM [stay]]")
