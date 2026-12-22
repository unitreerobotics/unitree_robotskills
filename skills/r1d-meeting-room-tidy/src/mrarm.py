"""mrarm - arm geometry for the meeting-room task: calibrated IK, reach checks, named postures.

Frames: P = pelvis frame of selfcal (x forward, y left, z up, origin on the waist axis, rides the lift).
Gripper (dex) frame: +x along the fingers (tip at Cal.tip_x), +y the closing axis, +z the camera side.
Joint values are READINGS (what r1ctl reports and takes); the calibrated model adds its zero offsets itself.

  A = Arms(cal, table_z, edge_x)             table plane z_P and the near table edge x_P (for the reach / collision test)
  A.ik(side, p_tip, down, close_dir, seeds)  fingertip at p_tip (P), fingers along `down`, closing axis along close_dir
                                             (horizontal direction, taken modulo 180 deg) -> (q, info) or (None, why)
  A.top(side, xy, z, yaw, tilt, seeds)       the usual top-down grasp pose: fingers down (leaning `tilt` rad toward the
                                             robot's outside), closing across yaw -> (q, info) or (None, why)
  A.ok(side, q, clear, other)                inside joint limits, not in the torso / base / table / other arm
  A.path(side, q0, q1, clear, other)         straight joint-space line free? (sampled every 0.05 rad)
"""
import math

import numpy as np
# scipy.optimize is imported where a posture is solved (Arms.ik): at the top it cost every command 0.42 s on the robot
# computer, also the three quarters of them that never solve one (measured 2026-12-01)

INIT = {"left": [0.038, 0.735, -0.028, -0.108, -0.053, -0.287, -0.173],
        "right": [0.038, -0.735, 0.028, -0.108, 0.053, -0.287, 0.173]}
MIRROR = np.array([1, -1, -1, 1, -1, 1, -1], float)
# joint ranges: the controller's own (URDF - 0.05; wrist pitch +-0.72 measured), a little inside. Shoulder pitch is
# kept to the range that was actually driven on 2026-11-18 (-1.3 .. +0.79).
LIM = {"left": np.array([[-1.30, 0.78], [-0.16, 2.40], [-1.86, 1.86], [-0.90, 2.12], [-1.86, 1.86], [-0.70, 0.70], [-1.50, 1.50]])}
LIM["right"] = np.array([[LIM["left"][i][0], LIM["left"][i][1]] if MIRROR[i] > 0 else [-LIM["left"][i][1], -LIM["left"][i][0]] for i in range(7)])
TORSO = dict(x0=-0.22, x1=0.13, y=0.115, z0=-0.70, z1=0.52)      # box in the waist frame that forearm / hand stay out of


def unit(v):
    v = np.asarray(v, float)
    return v / max(1e-12, float(np.linalg.norm(v)))


class Arms:
    def __init__(self, cal, table_z=None, edge_x=None, waist=0.0):
        self.cal, self.M = cal, cal.M
        self.table_z, self.edge_x, self.waist = table_z, edge_x, float(waist)
        self.lo = {s: LIM[s][:, 0].copy() for s in LIM}
        self.hi = {s: LIM[s][:, 1].copy() for s in LIM}

    # ------------------------------------------------------------ forward
    def dex(self, side, q, waist=None):
        return self.cal.dex(side, np.asarray(q, float), self.waist if waist is None else waist)

    def tip(self, side, q, waist=None):
        return self.cal.tip(side, np.asarray(q, float), self.waist if waist is None else waist)

    def spheres(self, side, q, waist=None):
        """(N,4) x, y, z, r in P: forearm (5), gripper body (4), fingers (3), camera (1); calibrated kinematics."""
        w = self.waist if waist is None else waist
        q = np.asarray(q, float)
        Tw = self.M.waist(w * self.cal.kw) @ self.cal.B[side]
        T = Tw.copy(); pe = pw = None
        off = self.cal.off[side]
        for i, j in enumerate(self.M.arm[side]):
            T = T @ j["T"] @ _axis_T(j["axis"], q[i] + off[i])
            if i == 3:
                pe = T[:3, 3].copy()
            if i == 6:
                pw = T[:3, 3].copy()
        D = T @ self.M.dexT[side]
        o, X, Y, Z = D[:3, 3], D[:3, 0], D[:3, 1], D[:3, 2]
        out = [np.r_[pe + f * (pw - pe), 0.05] for f in (0.0, 0.3, 0.55, 0.8, 1.0)]
        for x in (0.0, 0.05):
            for y in (-0.05, 0.05):
                out.append(np.r_[o + x * X + y * Y, 0.035])
        for x in (0.085, 0.115, 0.14):
            out.append(np.r_[o + x * X, 0.018])
        out.append(np.r_[o + 0.07 * X + 0.05 * Z, 0.035])
        return np.array(out)

    # ------------------------------------------------------------ checks
    def ok(self, side, q, clear=0.03, other=None, limits=True, why=False):
        q = np.asarray(q, float)

        def no(reason):
            return (False, reason) if why else False
        if limits and (np.any(q < self.lo[side] - 1e-6) or np.any(q > self.hi[side] + 1e-6)):
            return no("joint limit")
        S = self.spheres(side, q)
        c, s = math.cos(self.waist), math.sin(self.waist)
        Sw = S.copy()                                           # in the waist frame for the torso box
        Sw[:, 0] = c * S[:, 0] + s * S[:, 1]; Sw[:, 1] = -s * S[:, 0] + c * S[:, 1]
        T = TORSO
        dx = np.maximum(np.maximum(T["x0"] - Sw[:, 0], Sw[:, 0] - T["x1"]), 0)
        dy = np.maximum(np.abs(Sw[:, 1]) - T["y"], 0)
        dz = np.maximum(np.maximum(T["z0"] - Sw[:, 2], Sw[:, 2] - T["z1"]), 0)
        if np.any(np.sqrt(dx ** 2 + dy ** 2 + dz ** 2) < Sw[:, 3] + getattr(self, "torso_gap", 0.0)):
            return no("torso")
        sgn = 1.0 if side == "left" else -1.0
        if np.any(sgn * Sw[5:, 1] < -getattr(self, "midline", 0.16)):      # (mrdoor sets 0.30 while the other arm hangs: operator 2026-11-25, no limits of our own)
            return no("hand across the midline")
        # mobile base: 0.5 m square whose top is about 0.46 m below the pelvis at lift 530; it does not turn with the waist
        if np.any((S[:, 2] - S[:, 3] < -0.46) & (np.abs(S[:, 1]) < 0.27 + S[:, 3]) & (S[:, 0] > -0.40) & (S[:, 0] < 0.19 + S[:, 3])):
            return no("base")
        if self.table_z is not None and self.edge_x is not None:
            past = S[:, 0] + S[:, 3] - self.edge_x
            low = S[:, 2] - S[:, 3] - self.table_z
            need = np.where(np.arange(len(S)) < 5, clear, clear)       # (the forearm's extra 2 cm was taken out 2026-11-20: operator - no margins of our own)
            if np.any((past > 0) & (low < need)):
                return no("table")
        if other is not None:
            dd = np.linalg.norm(S[:, None, :3] - other[None, :, :3], axis=2) - S[:, None, 3] - other[None, :, 3]
            if dd.min() < 0.0:
                return no("other arm")
        return (True, "") if why else True

    def path(self, side, q0, q1, clear=0.03, other=None):
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        n = max(3, int(math.ceil(float(np.abs(q1 - q0).max()) / 0.05)))
        for i in range(1, n + 1):
            r = self.ok(side, q0 + (q1 - q0) * i / n, clear, other, why=True)
            if not r[0]:
                return False, f"{r[1]} at {i}/{n}"
        return True, ""

    # ------------------------------------------------------------ inverse
    def ik(self, side, p_tip, down, close_dir, seeds, clear=0.0, other=None, pos_tol=0.004, ang_tol=6.0, prefer=None, fixed_sign=False,
           ref=None, near=None, zdir=None):
        """q with the fingertip at p_tip, the fingers along `down` and the closing axis parallel to close_dir (either
        sense). Best = closest to its seed (plus `prefer` posture weights). Returns (q, info) or (None, reason)."""
        p_tip, down, cd = np.asarray(p_tip, float), unit(down), np.asarray(close_dir, float)
        cd = unit(cd - (cd @ down) * down)                      # make it perpendicular to the finger direction
        lo, hi = self.lo[side], self.hi[side]
        from scipy.optimize import least_squares        # here, not at the top: see the note at the imports
        best, why = None, "no solution"
        if down[2] < -0.3:
            # quick answer for points the arm cannot get near: the nearest of 20 000 known postures with the fingers
            # pointing roughly this way
            dn = self.near(side, p_tip, down)
            if dn > 0.09:
                return None, f"out of reach (the nearest posture the arm can take is {dn * 100:.0f} cm away)"
        for s in seeds:
            for sg in ((1.0,) if fixed_sign else (1.0, -1.0)):
                s = np.clip(np.asarray(s, float), lo + 1e-3, hi - 1e-3)

                def res(q, s=s, sg=sg):
                    T = self.dex(side, q)
                    p = T[:3, 3] + self.cal.tip_x * T[:3, 0] + np.array([0.0, 0.0, self.cal.tip_dz[side]])
                    return np.r_[(p - p_tip) * 20.0, (T[:3, 0] - down) * 2.0, (T[:3, 1] - sg * cd) * 1.5, 0.02 * (q - s)]
                r = least_squares(res, s, bounds=(lo, hi), xtol=1e-9, ftol=1e-10, max_nfev=80)
                T = self.dex(side, r.x)
                p = T[:3, 3] + self.cal.tip_x * T[:3, 0] + np.array([0.0, 0.0, self.cal.tip_dz[side]])
                pe = float(np.linalg.norm(p - p_tip))
                ae = math.degrees(math.acos(max(-1.0, min(1.0, float(T[:3, 0] @ down)))))
                ye = math.degrees(math.acos(max(-1.0, min(1.0, abs(float(T[:3, 1] @ cd))))))
                if pe > pos_tol or ae > ang_tol or ye > ang_tol:
                    why = f"not reachable (off by {pe * 1000:.0f} mm, {ae:.0f} / {ye:.0f} deg)"
                    continue
                if zdir is not None and float(T[:3, 2] @ np.asarray(zdir, float)) < 0:
                    why = "only with the hand the other way up (wrist camera on the wrong side)"
                    continue
                if near is not None and ref is not None and float(np.abs(r.x - np.asarray(ref, float)).max()) > near:
                    why = "only with the arm folded the other way round"        # a follow-on pose must stay near the one before
                    continue
                o = self.ok(side, r.x, clear, other, why=True)
                if not o[0]:
                    why = "blocked: " + o[1]
                    continue
                cost = float(np.sum((r.x - s) ** 2))
                if prefer is not None:
                    cost += float(np.sum((np.asarray(prefer, float) - r.x) ** 2)) * 0.3
                return r.x, {"pos_mm": pe * 1000, "tilt_err": ae, "yaw_err": ye, "cost": cost}
        return None, why

    def top(self, side, xy, z, yaw, tilt=0.0, lean=None, seeds=None, **kw):
        """top-down pose: fingertip at (x, y, z), closing axis along the horizontal direction `yaw` (rad in P, modulo
        pi), fingers leaning `tilt` rad from the vertical toward the horizontal direction `lean` (default: away from
        the shoulder, i.e. pointing forward-outward so the wrist stays behind the hand)."""
        if lean is None:
            sh = np.array([0.0, 0.20 if side == "left" else -0.20])
            lean = unit(np.asarray(xy, float) - sh)
        l = np.r_[unit(lean), 0.0]
        down = unit(np.array([0.0, 0.0, -1.0]) * math.cos(tilt) + l * math.sin(tilt))
        cd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        p = np.r_[np.asarray(xy, float), z]
        seeds = list(seeds or []) + self.seeds(side, p, down, cd, n=4)
        return self.ik(side, p, down, cd, seeds, **kw)

    # ------------------------------------------------------------ seed library
    def _query(self, side, p, down):
        c, s = math.cos(-self.waist), math.sin(-self.waist)
        p2 = np.array([c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]])
        d2 = np.array([c * down[0] - s * down[1], s * down[0] + c * down[1], down[2]])
        if side == "right":
            p2[1], d2[1] = -p2[1], -d2[1]
        return p2, d2

    def near(self, side, p, down):
        """distance (m) from p to the nearest fingertip of the posture table whose fingers point within ~35 deg of down"""
        Lb = seed_table(self.cal)
        p2, d2 = self._query(side, np.asarray(p, float), np.asarray(down, float))
        m = Lb["X"] @ d2 > 0.82
        if not m.any():
            return 9.0
        return float(np.linalg.norm(Lb["tip"][m] - p2, axis=1).min())

    def seeds(self, side, p, down, cd, n=4):
        """joint seeds for a pose from a table of random postures (built once, ~40 s, cached in $R1D_MR_HOME/data): the n
        entries whose fingertip, finger direction and closing axis are nearest."""
        L = seed_table(self.cal)
        m = MIRROR if side == "right" else 1.0
        pp = np.array([p[0], p[1] if side == "left" else -p[1], p[2]])           # the table is the left arm at waist 0
        c, s = math.cos(-self.waist), math.sin(-self.waist)
        if abs(self.waist) > 1e-4:                                              # bring the query into the waist frame
            p2 = np.array([c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]])
            pp = np.array([p2[0], p2[1] if side == "left" else -p2[1], p2[2]])
            down = np.array([c * down[0] - s * down[1], s * down[0] + c * down[1], down[2]])
            cd = np.array([c * cd[0] - s * cd[1], s * cd[0] + c * cd[1], cd[2]])
        dn = np.array([down[0], down[1] if side == "left" else -down[1], down[2]])
        cdm = np.array([cd[0], cd[1] if side == "left" else -cd[1], cd[2]])
        d = np.linalg.norm(L["tip"] - pp, axis=1) * 6.0 + np.linalg.norm(L["X"] - dn, axis=1) + 0.5 * (1.0 - np.abs(L["Y"] @ cdm))
        idx = np.argsort(d)[:n]
        return [L["q"][i] * m for i in idx]


_SEEDS = None


def seed_table(cal, n=160000, path=None):
    """random left-arm postures (waist 0) with the fingers pointing somewhere below the horizon, inside the working
    volume in front of the robot: q, fingertip, finger axis X, closing axis Y."""
    global _SEEDS
    if _SEEDS is not None:
        return _SEEDS
    import os
    path = path or os.path.join(os.environ.get("R1D_MR_HOME") or os.path.expanduser("~/mr"), "data", "seeds_left_v1.npz")
    if os.path.exists(path):
        z = np.load(path)
        _SEEDS = {k: z[k] for k in ("q", "tip", "X", "Y")}
        return _SEEDS
    rng = np.random.default_rng(7)
    lo, hi = LIM["left"][:, 0], LIM["left"][:, 1]
    A = Arms(cal)
    Q, T_, X_, Y_ = [], [], [], []
    for _ in range(n):
        q = lo + (hi - lo) * rng.random(7)
        T = cal.dex("left", q, 0.0)
        if T[2, 0] > -0.25:                                     # fingers at least 15 deg below the horizon
            continue
        tip = T[:3, 3] + cal.tip_x * T[:3, 0]
        if not (0.15 < tip[0] < 0.95 and -0.35 < tip[1] < 0.85 and -0.45 < tip[2] < 0.55):
            continue
        if not A.ok("left", q, clear=0.0):
            continue
        Q.append(q); T_.append(tip); X_.append(T[:3, 0].copy()); Y_.append(T[:3, 1].copy())
    _SEEDS = {"q": np.array(Q), "tip": np.array(T_), "X": np.array(X_), "Y": np.array(Y_)}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez_compressed(path, **_SEEDS)
    return _SEEDS


def _axis_T(axis, q):
    from kin import rodrigues
    T = np.eye(4); T[:3, :3] = rodrigues(np.asarray(axis, float) * q)
    return T
