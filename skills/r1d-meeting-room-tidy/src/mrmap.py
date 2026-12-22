"""mrmap - lidar survey of the meeting room (Livox Mid-360 on the base, passive capture, the robot does not move).

MAP frame = the controller's odometry world frame as it was at the first survey (reset=True): x, y in metres, yaw + = CCW.
All points are stored in the MAP frame, z = height above the floor.

odom -> map transform  T = [dyaw, dx, dy]:
    xy_map  = R(dyaw) @ xy_odom + [dx, dy]          yaw_map = yaw_odom + dyaw
    (R(a) = [[cos a, -sin a], [sin a, cos a]]).  After reset T = [0, 0, 0].  Use odom2map(T, pose) / map2odom(T, xy_or_pose).
"fix" of a survey = the same transform as found by this survey's registration (dyaw, dx, dy) + rms, n, frac, ok.

API
  survey(odom, table_h, data_dir, peek_dir, reset=False, sec=2.0) -> dict   (see survey.__doc__)
  localize(odom, data_dir, sec=1.5) -> {"pose", "T", "rms", "n", "frac", "ok"}
  path_free(p0, p1, half_w, data_dir) -> (ok, dist | None, [x, y] | None)
  odom2map(T, pose), map2odom(T, xy)
CLI (on the robot):  python mrmap.py survey [reset] | localize | path X0 Y0 X1 Y1 [HALF_W]

Geometry used: lidar 0.178 m ahead of the base turning centre, levelled with lidar_reg.floor (fresh fit, cached fit as fallback);
the levelled lidar x axis is taken as the base forward axis (a lidar mounting yaw would show up as a constant heading offset).
"""
import json
import math
import os
import sys
import time

import numpy as np

for _p in (os.path.dirname(os.path.abspath(__file__)),):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)
import cv2  # noqa: E402
import lidar_reg as LR  # noqa: E402

LIDAR_AHEAD = 0.178          # lidar ahead of the turning centre, m (selfcal model.json "base")
SELF_R = 0.35                # points nearer than this to the turning centre are the robot itself
VOX = 0.02                   # map voxel, m
G = 0.05                     # analysis grid, m
ZMAX = 2.3                   # everything above is ceiling
ROBOT_W = 0.56
GAP_MIN = 0.62
PRE = 1.2
EDGE_REL = 0.3               # table edge: underside support needed, relative to the best-supported line near that side
STOP_DEPTH = 1.0             # what stands within this of a table edge is in the way of a robot standing at that edge (base rear 0.9 m out)
FLOOR_CACHE = os.environ.get("R1D_FLOOR_CACHE", os.path.expanduser("~/selfcal/data/lidar_floor.json"))


ROOM = None                  # [x0, y0, x1, y1] of the map: the room the table stands in (kept in map.json as "room" by `survey room`);
#                              the table is looked for inside it only. None = anywhere (as before 2026-11-26).


def _inrect(xy, r):
    return (xy[:, 0] > r[0]) & (xy[:, 0] < r[2]) & (xy[:, 1] > r[1]) & (xy[:, 1] < r[3])


def R2(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def wrap(a, period=2 * math.pi):
    return (a + period / 2) % period - period / 2


def odom2map(T, pose):
    """pose [x, y] or [x, y, yaw] in the odometry frame -> the same in the MAP frame."""
    p = R2(T[0]) @ np.asarray(pose[:2], float) + np.array(T[1:3], float)
    return [float(p[0]), float(p[1])] + ([float(wrap(pose[2] + T[0]))] if len(pose) > 2 else [])


def map2odom(T, xy):
    """[x, y] or [x, y, yaw] in the MAP frame -> the same in the odometry frame (what the controller drives in)."""
    p = R2(-T[0]) @ (np.asarray(xy[:2], float) - np.array(T[1:3], float))
    return [float(p[0]), float(p[1])] + ([float(wrap(xy[2] - T[0]))] if len(xy) > 2 else [])


# ---------------------------------------------------------------------------------------------- capture
def _floor(v):
    fl = None
    try:
        f = LR.floor(v)
        if f["n_in"] > 3000 and abs(f["pitch_deg"] - 29.8) < 4.0 and abs(f["h"] - 0.2) < 0.04:
            fl = f
    except Exception:
        fl = None
    if fl is None and os.path.exists(FLOOR_CACHE):
        j = json.load(open(FLOOR_CACHE))
        fl = {"R_lev": np.array(j["R_lev"]), "h": j["h"], "cached": True}
    if fl is None:
        raise RuntimeError("mrmap: no floor plane in the lidar capture and no cached floor fit")
    return fl


def _scan(sec, xyz=None):
    """-> points (N,3) in the BASE frame (origin = turning centre on the floor, x forward, y left, z up), robot removed."""
    if xyz is None:
        import livox_cap
        o = livox_cap.capture(sec, want_imu=False)
        v = o["xyz"].astype(np.float64)
        nz = np.abs(v).sum(1) > 0
        ok = nz & ((o["tag"] & 0x3F) == 0)
        v = v[ok] if ok.sum() > 0.3 * len(v) else v[nz]
    else:
        v = np.asarray(xyz, float)
        v = v[np.abs(v).sum(1) > 0]
    if len(v) < 20000:
        raise RuntimeError("mrmap: only %d lidar points in %.1f s - is the Livox streaming?" % (len(v), sec))
    fl = _floor(v)
    p = LR.level(v, fl)
    p[:, 0] += LIDAR_AHEAD
    r = np.hypot(p[:, 0], p[:, 1])
    return p[(r > SELF_R) & (r < 12.0) & (p[:, 2] > -0.06) & (p[:, 2] < ZMAX)]


def _to(p, pose):
    q = p.copy()
    q[:, :2] = p[:, :2] @ R2(pose[2]).T + np.asarray(pose[:2], float)
    return q


def _vox(P, cnt=None, g=VOX):
    k = np.floor(P / g).astype(np.int64) + (1 << 19)
    key = (k[:, 0] << 40) | (k[:, 1] << 20) | k[:, 2]
    _, idx, inv = np.unique(key, return_index=True, return_inverse=True)
    c = np.bincount(inv.ravel(), weights=cnt, minlength=len(idx))
    return P[idx], c


def _cells2(xy, g, w=None, wmin=0.0):
    """unique 2D cells of xy -> representative points (first of each cell) [with summed weight >= wmin]."""
    k = np.floor(xy / g).astype(np.int64) + (1 << 19)
    key = (k[:, 0] << 20) | k[:, 1]
    _, idx, inv = np.unique(key, return_index=True, return_inverse=True)
    if w is None:
        return xy[idx]
    c = np.bincount(inv.ravel(), weights=w, minlength=len(idx))
    return xy[idx[c >= wmin]]


def _reg2d(P, cnt):
    m = (P[:, 2] > 0.25) & (P[:, 2] < 2.1)
    return _cells2(P[m, :2], 0.02, cnt[m], 3.0)


def _register(A2, B2, c):
    """rigid 2D correction with p_map = R(yaw) p_guess + t, searched about the robot position c."""
    c = np.asarray(c, float)
    B2 = B2[np.hypot(*(B2 - c).T) < 9.0]
    r = LR.register(A2 - c, B2 - c, (0.0, 0.0, 0.0))
    t = np.array(r["t"]) + c - R2(r["yaw"]) @ c
    ok = r["n"] >= 300 and r["frac"] >= 0.35 and r["rms"] < 0.03 and abs(r["yaw"]) < 0.5 and np.hypot(*(R2(r["yaw"]) @ c + t - c)) < 0.8
    return r["yaw"], t, r, bool(ok)


def _compose(yaw, t, T0):
    d = R2(yaw) @ np.array(T0[1:3], float) + t
    return [float(wrap(yaw + T0[0])), float(d[0]), float(d[1])]


# ---------------------------------------------------------------------------------------------- storage
def _load(data_dir):
    f = data_dir + "/map.npz"
    if not os.path.exists(f) or not os.path.exists(data_dir + "/map.json"):
        return None
    d = np.load(f)
    global ROOM
    try:
        ROOM = json.load(open(data_dir + "/map.json")).get("room")
    except Exception:  # noqa: BLE001
        ROOM = None
    return {"P": d["pts"].astype(np.float64), "cnt": d["cnt"].astype(np.float64), "floor": d["floor"].astype(np.int64),
            "meta": json.load(open(data_dir + "/map.json"))}


def _save(data_dir, P, cnt, floor, meta):
    os.makedirs(data_dir, exist_ok=True)
    tmp = data_dir + "/map_tmp.npz"
    np.savez_compressed(tmp, pts=P.astype(np.float32), cnt=np.minimum(cnt, 65535).astype(np.uint16), floor=floor.astype(np.int32))
    os.replace(tmp, data_dir + "/map.npz")
    with open(data_dir + "/map.json.tmp", "w") as f:
        json.dump(meta, f, indent=1, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else float(o))
    os.replace(data_dir + "/map.json.tmp", data_dir + "/map.json")


# ---------------------------------------------------------------------------------------------- analysis
class _Grid:
    def __init__(self, xy, g=G, pad=0.6):
        self.g = g
        lo, hi = xy.min(0) - pad, xy.max(0) + pad
        self.x0, self.y0 = float(lo[0]), float(lo[1])
        self.w, self.h = int(math.ceil((hi[0] - lo[0]) / g)), int(math.ceil((hi[1] - lo[1]) / g))

    def ij(self, xy):
        i = np.clip(((xy[:, 0] - self.x0) / self.g).astype(int), 0, self.w - 1)
        j = np.clip(((xy[:, 1] - self.y0) / self.g).astype(int), 0, self.h - 1)
        return j, i

    def img(self, xy, w=None):
        im = np.zeros((self.h, self.w), np.float32)
        if len(xy):
            np.add.at(im, self.ij(xy), 1.0 if w is None else w)
        return im

    def xy(self, j, i):
        return np.stack([self.x0 + (np.asarray(i) + 0.5) * self.g, self.y0 + (np.asarray(j) + 0.5) * self.g], 1)

    def at(self, im, xy):
        return im[self.ij(xy)]


def _support(a, b, lo, hi, cell=0.05):
    m = (a >= lo) & (a < hi)
    return len(np.unique(np.floor(b[m] / cell))) * cell if m.any() else 0.0


def _edge(u, v, vlo, vhi, core, sign):
    """where the seen underside of the table top ends on the `sign` side: u, v = cells of the underside slab (z within 2 cm of
    the underside height, nothing standing above them). Support = metres along the line that carry such cells.
    The edge is the outermost line u = const with support >= max(0.3 m, EDGE_REL x the best line in the window) whose inner
    neighbours (6..12 cm further in) are supported as well - chair armrests / seat backs outside the table make an isolated
    line at about that height, the underside does not.  -> (position, support m)"""
    m = (v > vlo) & (v < vhi)
    s, vv = sign * u[m], v[m]
    c = sign * core
    xs = np.arange(c - 0.45, c + 0.95, 0.03)
    sp = np.array([_support(s, vv, x - 0.03, x + 0.03) for x in xs])
    thr = max(0.3, EDGE_REL * float(sp.max()))
    best = None
    for k in range(len(xs)):
        inner = sp[max(0, k - 4):max(0, k - 1)]
        if sp[k] >= thr and (len(inner) == 0 or inner.mean() >= 0.5 * thr):
            best = k
    if best is None:
        return core, 0.0
    q = s[(s >= xs[best] - 0.03) & (s < xs[best] + 0.03)]
    return sign * float(np.percentile(q, 90)), float(sp[best])


def _find_table(P, cnt, table_h, gr, robot_xy, prev):
    z = P[:, 2]
    win = (z > table_h - 0.09) & (z < table_h + 0.05)
    if ROOM is not None:
        win = win & _inrect(P[:, :2], ROOM)
    if win.sum() < 200:
        return None, None
    # 2026-11-25 late (before the corridor is added to the map): once a table is known, its height is read from the points round
    # THAT table and the table stays the flat thing lying where it was - a counter, a sill or a bench somewhere along the
    # corridor must not take its place by being larger or by having more points at its own height. A table that was moved
    # away from its old place is found as before (the largest flat thing of the map). NOT YET RUN ON THE ROBOT.
    foot = None
    if prev and prev.get("corners"):
        pc = np.array(prev["corners"], float)[:, :2]
        nearp = (P[:, 0] > pc[:, 0].min() - 0.5) & (P[:, 0] < pc[:, 0].max() + 0.5) & (P[:, 1] > pc[:, 1].min() - 0.5) & (P[:, 1] < pc[:, 1].max() + 0.5)
        if (win & nearp).sum() >= 200:
            win = win & nearp
        foot = np.zeros((gr.h, gr.w), np.uint8)
        cv2.fillPoly(foot, [np.round((pc - np.array([gr.x0, gr.y0])) / gr.g).astype(np.int32)], 1)
    hh, ee = np.histogram(z[win], bins=np.arange(table_h - 0.09, table_h + 0.0501, 0.005), weights=cnt[win])
    hs = np.convolve(hh, [1, 1, 1], "same")
    zu = float(ee[int(np.argmax(hs))] + 0.0025)
    above = gr.img(P[(z > zu + 0.06) & (z < zu + 0.9), :2]) > 0
    above_d = cv2.dilate(above.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0     # chair backs, walls, people: not table
    slab = np.abs(z - zu) <= 0.02
    U = (gr.img(P[slab, :2], cnt[slab]) >= 2) & ~above_d
    if ROOM is not None:                                    # the table is in the room, not in the corridor
        jj_, ii_ = np.mgrid[0:gr.h, 0:gr.w]
        U &= _inrect(np.stack([gr.x0 + (ii_ + 0.5) * gr.g, gr.y0 + (jj_ + 0.5) * gr.g], -1).reshape(-1, 2), ROOM).reshape(gr.h, gr.w)
    closed = cv2.morphologyEx(U.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab = cv2.connectedComponents(closed, connectivity=8)
    if n < 2:
        return None, zu
    area = np.bincount(lab[U], minlength=n).astype(float)
    area[0] = 0
    k = int(np.argmax(area))
    if foot is not None:
        on = np.bincount(lab[U & (foot > 0)], minlength=n).astype(float)
        on[0] = 0
        if on.max() * G * G >= 0.25:
            k = int(np.argmax(on))
    if area[k] * G * G < 0.25:
        return None, zu
    M = lab == k
    region = cv2.dilate(M.astype(np.uint8), np.ones((37, 37), np.uint8)) > 0
    band = (z > zu - 0.10) & (z < zu + 0.045)
    band &= gr.at(region, P[:, :2]) & ~gr.at(above_d, P[:, :2])
    mid = gr.img(P[(z > 0.16) & (z < 0.55), :2]) > 0
    rail = (z > 0.03) & (z < 0.12) & gr.at(region, P[:, :2]) & ~gr.at(mid, P[:, :2])
    Bxy = _cells2(P[band, :2], 0.02)
    apr = band & ((z < zu - 0.025) | (z > zu + 0.02))      # apron below the board, board edge above the underside
    Lxy = _cells2(np.vstack([P[apr, :2], P[rail, :2]]), 0.02) if (apr.sum() + rail.sum()) else np.zeros((0, 2))
    jj, ii = np.nonzero(M & U)
    Uxy = gr.xy(jj, ii)
    # orientation: sharpest projections of the table-band cells + floor rails
    pts = np.vstack([Bxy, Lxy]) - Uxy.mean(0)

    def sharp(th):
        c, s = math.cos(th), math.sin(th)
        a, b = pts @ np.array([c, s]), pts @ np.array([-s, c])
        ha = np.bincount(((a - a.min()) / 0.02).astype(int)).astype(float)
        hb = np.bincount(((b - b.min()) / 0.02).astype(int)).astype(float)
        return (ha ** 2).sum() + (hb ** 2).sum()

    ths = np.radians(np.arange(0, 90, 0.5))
    th = ths[int(np.argmax([sharp(t) for t in ths]))]
    fine = th + np.radians(np.arange(-0.5, 0.501, 0.05))
    th = float(fine[int(np.argmax([sharp(t) for t in fine]))])
    ea, eb = np.array([math.cos(th), math.sin(th)]), np.array([-math.sin(th), math.cos(th)])
    ua, ub = Uxy @ ea, Uxy @ eb
    ca0, ca1 = np.percentile(ua, [3, 97])
    cb0, cb1 = np.percentile(ub, [3, 97])
    a, b = Bxy @ ea, Bxy @ eb
    und = slab & gr.at(region, P[:, :2]) & ~gr.at(above_d, P[:, :2])
    Sxy = _cells2(P[und, :2], 0.02)
    ua_, ub_ = Sxy @ ea, Sxy @ eb
    a0, a1, b0, b1 = ca0, ca1, cb0 - 0.9, cb1 + 0.9
    for it in range(3):
        if it != 1:
            a0, s3 = _edge(ua_, ub_, b0 - 0.05, b1 + 0.05, ca0, -1)
            a1, s1 = _edge(ua_, ub_, b0 - 0.05, b1 + 0.05, ca1, +1)
        else:
            b0, s0 = _edge(ub_, ua_, a0 - 0.05, a1 + 0.05, cb0, -1)
            b1, s2 = _edge(ub_, ua_, a0 - 0.05, a1 + 0.05, cb1, +1)
    # is there an edge LINE there (apron / board edge / floor rail of the frame), or does the seen underside just end?
    la, lb = (Lxy @ ea, Lxy @ eb) if len(Lxy) else (np.zeros(0), np.zeros(0))

    def line_m(u, v, pos, lo, hi):
        m = (v > lo - 0.05) & (v < hi + 0.05)
        return _support(u[m], v[m], pos - 0.045, pos + 0.045)

    def lines():
        return [line_m(lb, la, b0, a0, a1), line_m(la, lb, a1, b0, b1), line_m(lb, la, b1, a0, a1), line_m(la, lb, a0, b0, b1)]

    lin = lines()
    g0, g1, g2, g3 = [lin[i] >= max(0.4, 0.2 * ((a1 - a0) if i % 2 == 0 else (b1 - b0))) for i in range(4)]
    # an edge without a line of its own: the ends of the edge lines that run into it mark the corner
    how_end = [False] * 4

    def ends(u, v, pos):                                   # extent along u of the band cells lying on the line v = pos
        q = u[np.abs(v - pos) < 0.04]
        return (float(np.percentile(q, 1)), float(np.percentile(q, 99))) if len(q) > 10 else None

    eb_ = [ends(a, b, b0) if g0 else None, ends(a, b, b1) if g2 else None]      # lines along a
    ea_ = [ends(b, a, a0) if g3 else None, ends(b, a, a1) if g1 else None]      # lines along b
    if not g3 and any(eb_):
        v = min(e[0] for e in eb_ if e)
        if a0 - 0.6 <= v <= a0 + 0.25:
            a0, how_end[3] = v, True
    if not g1 and any(eb_):
        v = max(e[1] for e in eb_ if e)
        if a1 - 0.25 <= v <= a1 + 0.6:
            a1, how_end[1] = v, True
    if not g0 and any(ea_):
        v = min(e[0] for e in ea_ if e)
        if b0 - 0.6 <= v <= b0 + 0.25:
            b0, how_end[0] = v, True
    if not g2 and any(ea_):
        v = max(e[1] for e in ea_ if e)
        if b1 - 0.25 <= v <= b1 + 0.6:
            b1, how_end[2] = v, True
    strong = [g0, g1, g2, g3]

    # edges CCW: 0: b = b0, 1: a = a1, 2: b = b1, 3: a = a0
    cor = [ea * a0 + eb * b0, ea * a1 + eb * b0, ea * a1 + eb * b1, ea * a0 + eb * b1]
    nrm = [-eb, ea, eb, -ea]
    lin = lines()
    bnd = [s0, s1, s2, s3]
    cen = (cor[0] + cor[2]) / 2
    mids = [(cor[i] + cor[(i + 1) % 4]) / 2 for i in range(4)]
    if prev and prev.get("edges"):
        pm = np.array(prev["edges"][0]["mid"])
        pn = np.array(prev["edges"][0]["n"])
        k0 = int(np.argmin([np.hypot(*(mids[i] - pm)) + 2.0 * (1 - nrm[i] @ pn) for i in range(4)]))
    else:
        k0 = int(np.argmin([np.hypot(*(mids[i] - np.asarray(robot_xy))) for i in range(4)]))
    order = [(k0 + i) % 4 for i in range(4)]
    edges, n_seen = [], 0
    for new, i in enumerate(order):
        p0, p1 = cor[i], cor[(i + 1) % 4]
        L = float(np.hypot(*(p1 - p0)))
        seen = bool(strong[i])
        n_seen += seen
        edges.append({"id": new, "p0": p0.tolist(), "p1": p1.tolist(), "mid": mids[i].tolist(), "n": nrm[i].tolist(), "len": L,
                      "line_m": float(lin[i]), "band_m": float(bnd[i]), "seen": bool(seen),
                      "how": ("edge line seen along %.1f of %.1f m" % (min(L, lin[i]), L)) if seen else
                             "INFERRED from the ends of the neighbouring edge lines (+-5 cm, could reach further if those are cut off)" if how_end[i] else
                             ("INFERRED from where the seen underside ends (%.1f m of support) - the table may reach further" % bnd[i])})
    sa, sb = a1 - a0, b1 - b0
    pa, pb_ = P[band, :2] @ ea, P[band, :2] @ eb
    on = np.zeros(len(pa), bool)
    for g, u, pos in ((g0, pb_, b0), (g2, pb_, b1), (g3, pa, a0), (g1, pa, a1)):
        if g:
            on |= np.abs(u - pos) < 0.03
    on &= (pa > a0 - 0.03) & (pa < a1 + 0.03) & (pb_ > b0 - 0.03) & (pb_ < b1 + 0.03)
    top_z = float(np.percentile(P[band, 2][on], 98)) if on.sum() > 30 else None
    yaw = th if sa >= sb else th + math.pi / 2
    tab = {"corners": [edges[i]["p0"] for i in range(4)], "centre": cen.tolist(), "size": [float(max(sa, sb)), float(min(sa, sb))],
           "yaw": float(wrap(yaw, math.pi)), "height": zu, "edges": edges, "underside_m2": float(area[k] * G * G), "top_z": top_z,
           "frame": {"th": th, "a": [float(a0), float(a1)], "b": [float(b0), float(b1)]},
           "conf": "%d of 4 edges seen as lines (%s); underside seen on %.1f of %.1f m2; height = underside z" % (
               n_seen, ", ".join("E%d %s" % (e["id"], "seen" if e["seen"] else "inferred") for e in edges),
               area[k] * G * G, sa * sb)}
    return tab, zu


def _dout(tab, xy):
    """distance outside the table rectangle (negative inside), Chebyshev-like."""
    f = tab["frame"]
    ea, eb = np.array([math.cos(f["th"]), math.sin(f["th"])]), np.array([-math.sin(f["th"]), math.cos(f["th"])])
    a, b = np.asarray(xy) @ ea, np.asarray(xy) @ eb
    da = np.maximum(f["a"][0] - a, a - f["a"][1])
    db = np.maximum(f["b"][0] - b, b - f["b"][1])
    return np.where((da > 0) & (db > 0), np.hypot(da, db), np.maximum(da, db))


def _walls(P, cnt, gr, tab):
    """straight vertical surfaces: >= 1.0 m long where something stands above 1.05 m, or >= 1.5 m long at any height
    (away from the table and its chairs). -> (mask of cells within ~8 cm of such a line, segments [x0, y0, x1, y1])"""
    tall = (gr.img(P[P[:, 2] > 1.05, :2], cnt[P[:, 2] > 1.05]) >= 2).astype(np.uint8) * 255
    anyh = gr.img(P[P[:, 2] > 0.20, :2], cnt[P[:, 2] > 0.20]) >= 2
    if tab is not None:
        jj, ii = np.nonzero(anyh)
        near = _dout(tab, gr.xy(jj, ii)) < 1.0
        anyh[jj[near], ii[near]] = False
    mask = np.zeros_like(tall)
    out = []
    for im, lmin in ((tall, 1.0), (anyh.astype(np.uint8) * 255, 1.5)):
        segs = cv2.HoughLinesP(im, 1, np.pi / 360, threshold=14, minLineLength=int(lmin / G), maxLineGap=int(0.3 / G))
        if segs is None:
            continue
        for x0, y0, x1, y1 in segs.reshape(-1, 4):
            cv2.line(mask, (int(x0), int(y0)), (int(x1), int(y1)), 255, 3)
            out.append([gr.x0 + (x0 + 0.5) * G, gr.y0 + (y0 + 0.5) * G, gr.x0 + (x1 + 0.5) * G, gr.y0 + (y1 + 0.5) * G])
    return mask > 0, out


def _guess(a, b, h):
    big, small = max(a, b), min(a, b)
    if 0.12 <= big <= 0.45 and 0.18 <= h <= 0.48:
        return "bin?"
    if h < 0.35 and 0.2 <= big <= 0.7:
        return "box?"
    if 0.35 <= h <= 0.8 and 0.25 <= big <= 0.8:
        return "stool?"
    if 0.6 <= h < 1.5 and big >= 0.5:
        return "person/desk?"
    if h >= 1.4 and big <= 1.0:
        return "aircon/tall?"
    return ""


def _analyse(P, cnt, floor_cells, table_h, pose, prev_tab):
    gr = _Grid(P[:, :2])
    z = P[:, 2]
    tab, zu = _find_table(P, cnt, table_h, gr, pose[:2], prev_tab)
    wall, wall_segs = _walls(P, cnt, gr, tab)
    lowm = (z > 0.05) & (z < 1.3)
    O = gr.img(P[lowm, :2], cnt[lowm]) >= 2
    O &= ~wall
    jj, ii = np.nonzero(O)
    cxy = gr.xy(jj, ii)
    if tab is not None and len(cxy):
        keep = _dout(tab, cxy) > 0.06
        O[jj[~keep], ii[~keep]] = False
    zm = np.zeros((gr.h, gr.w), np.float32)
    np.maximum.at(zm, gr.ij(P[:, :2]), z.astype(np.float32))
    closed = cv2.morphologyEx(O.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab = cv2.connectedComponents(closed, connectivity=8)
    lab = np.where(O, lab, 0)
    chairs, things, wall_bits = [], [], []
    for k in range(1, n):
        jj, ii = np.nonzero(lab == k)
        if len(jj) < 4:
            continue
        xy = gr.xy(jj, ii)
        c = xy.mean(0)
        _, _, vt = np.linalg.svd(xy - c, full_matrices=False)
        pr = (xy - c) @ vt.T
        ext = pr.max(0) - pr.min(0) + G
        h = float(np.percentile(zm[jj, ii], 95))
        d = float(_dout(tab, c[None])[0]) if tab is not None else 99.0
        if tab is not None and d < 0.9 and h >= 0.3 and 0.2 <= ext[0] and h < 1.35:
            kk = max(1, int(round(ext[0] / 0.62))) if ext[0] > 0.85 else 1
            t = pr[:, 0]
            edges = np.linspace(t.min(), t.max() + 1e-6, kk + 1)
            for q in range(kk):
                m = (t >= edges[q]) & (t < edges[q + 1] + (1e-6 if q == kk - 1 else 0))
                if m.sum() < 3:
                    continue
                cc = xy[m].mean(0)
                r = float(np.clip(np.hypot(*(xy[m] - cc).T).max() + G / 2, 0.2, 0.45))
                chairs.append({"xy": cc.tolist(), "r": r, "h": h, "d_edge": float(_dout(tab, cc[None])[0])})
        elif ext[0] >= 0.35 and ext[1] <= 0.13 and (h > 0.5 or ext[0] > 0.8):
            wall_bits.append(np.concatenate([c - vt[0] * ext[0] / 2, c + vt[0] * ext[0] / 2]).tolist())   # thin and straight: wall / panel
        elif ext[0] >= 0.12 and len(jj) >= 5 and ext[0] <= 2.5:
            things.append({"xy": c.tolist(), "size": [float(ext[0]), float(ext[1])], "h": h, "guess": _guess(ext[0], ext[1], h),
                           "d_robot": float(np.hypot(*(c - np.asarray(pose[:2])))), "cells": int(len(jj))})
    merged = True                                           # pieces of one chair (legs / seat / back seen apart)
    while merged:
        merged = False
        for i in range(len(chairs)):
            for j in range(i + 1, len(chairs)):
                a, b = np.array(chairs[i]["xy"]), np.array(chairs[j]["xy"])
                dd = float(np.hypot(*(a - b)))
                if dd < 0.45:
                    c = (a + b) / 2
                    chairs[i] = {"xy": c.tolist(), "r": float(min(0.5, dd / 2 + max(chairs[i]["r"], chairs[j]["r"]))),
                                 "h": max(chairs[i]["h"], chairs[j]["h"]), "d_edge": float(_dout(tab, c[None])[0])}
                    del chairs[j]
                    merged = True
                    break
            if merged:
                break
    ref = np.array(tab["centre"]) if tab is not None else np.asarray(pose[:2])
    if tab is not None:
        f = tab["frame"]
        ang = lambda c: math.atan2(c["xy"][1] - ref[1], c["xy"][0] - ref[0])  # noqa: E731
        chairs.sort(key=ang)
    for i, c in enumerate(chairs):
        c["id"] = i + 1
    things.sort(key=lambda t: np.hypot(*(np.array(t["xy"]) - ref)))
    things = things[:24]
    for i, t in enumerate(things):
        t["id"] = i + 1
    # stations: free gaps along every table edge
    stations, narrow, free = [], [], {}
    if tab is not None:
        jj, ii = np.nonzero(O | wall)
        oxy = gr.xy(jj, ii)
        oxy = oxy[_dout(tab, oxy) > 0.06]
        fset = set((floor_cells[:, 0] * 100000 + floor_cells[:, 1]).tolist()) if len(floor_cells) else set()
        for e in tab["edges"]:
            p0, p1, nn = np.array(e["p0"]), np.array(e["p1"]), np.array(e["n"])
            L = e["len"]
            u = (p1 - p0) / L
            s, dd = (oxy - p0) @ u, (oxy - p0) @ nn
            m = (dd > 0.06) & (dd < PRE + 0.1) & (s > -0.3) & (s < L + 0.3)
            nb = int(math.ceil(L / 0.01))
            blocked = np.zeros(nb, bool)
            for sv in s[m]:
                blocked[max(0, int((sv - 0.035) / 0.01)):max(0, int((sv + 0.035) / 0.01) + 1)] = True
            # for the patrol stops (2026-11-25): the stretches free of everything the BODY meets while it stands at the edge,
            # i.e. within STOP_DEPTH of it. The 1.3 m band above also counts the stool with the water carton, 1.3 m off the
            # west edge, and cuts the west side in two at its very middle.
            b2 = np.zeros(nb, bool)
            for sv in s[m & (dd < STOP_DEPTH)]:
                b2[max(0, int((sv - 0.035) / 0.01)):max(0, int((sv + 0.035) / 0.01) + 1)] = True
            k2 = np.flatnonzero(np.diff(np.r_[1, b2.astype(int), 1]))        # starts and ends of the free runs
            free[e["id"]] = [[float(a_ * 0.01), float(b_ * 0.01)] for a_, b_ in zip(k2[::2], k2[1::2])]
            i = 0
            while i < nb:
                if blocked[i]:
                    i += 1
                    continue
                j = i
                while j < nb and not blocked[j]:
                    j += 1
                s0, s1 = i * 0.01, j * 0.01
                if s1 - s0 >= GAP_MIN:
                    sm = (s0 + s1) / 2
                    xy = p0 + u * sm
                    # how much of the corridor floor was actually seen
                    ss, ds = np.meshgrid(np.arange(sm - ROBOT_W / 2, sm + ROBOT_W / 2, 0.05), np.arange(0.15, PRE, 0.05))
                    q = p0 + ss.ravel()[:, None] * u + ds.ravel()[:, None] * nn
                    fc = np.floor(q / 0.05).astype(np.int64)
                    seen = float(np.mean([(int(a) * 100000 + int(b)) in fset for a, b in fc])) if fset else 0.0
                    stations.append({"edge": e["id"], "xy": xy.tolist(), "yaw": float(math.atan2(-nn[1], -nn[0])), "gap": float(s1 - s0),
                                     "pre": (xy + PRE * nn).tolist(), "s": [float(s0), float(s1)], "floor_seen": seen,
                                     "edge_seen": e["seen"]})
                elif s1 - s0 >= 0.35:
                    narrow.append({"edge": e["id"], "xy": (p0 + u * (s0 + s1) / 2).tolist(), "gap": float(s1 - s0)})
                i = j
        for i, s in enumerate(stations):
            s["id"] = i + 1
    return {"table": tab, "chairs": chairs, "things": things, "stations": stations, "narrow": narrow, "walls": wall_segs + wall_bits, "zu": zu,
            "free": free}


# ---------------------------------------------------------------------------------------------- picture
def _txt(img, s, p, col, scale=0.7, th=2):
    p = (int(p[0]), int(p[1]))
    cv2.putText(img, s, p, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), th + 4, cv2.LINE_AA)
    cv2.putText(img, s, p, cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


def _draw(path, P, floor_cells, an, pose, table_h, title="", places=None):
    z = P[:, 2]
    tab = an["table"]
    core = P[(z > 0.05)]
    lo, hi = np.percentile(core[:, :2], 0.3, axis=0) - 0.5, np.percentile(core[:, :2], 99.7, axis=0) + 0.5
    ext = [np.asarray(pose[:2], float)[None]] + ([np.array(tab["corners"])] if tab else []) + [np.array([s["pre"] for s in an["stations"]]).reshape(-1, 2)]
    ext = np.vstack(ext)
    lo, hi = np.minimum(lo, ext.min(0) - 0.6), np.maximum(hi, ext.max(0) + 0.6)
    S = min(1400.0 / (hi[0] - lo[0]), 1500.0 / (hi[1] - lo[1]))
    W, H = int((hi[0] - lo[0]) * S), int((hi[1] - lo[1]) * S)
    img = np.full((H, W, 3), 225, np.uint8)

    def px(xy):
        xy = np.asarray(xy, float)
        return np.stack([(xy[..., 0] - lo[0]) * S, (hi[1] - xy[..., 1]) * S], -1)

    def ipt(xy):
        q = px(xy)
        return int(round(q[0])), int(round(q[1]))

    if len(floor_cells):                                   # seen floor = white, never seen = grey
        q = px((floor_cells + 0.5) * 0.05).astype(int)
        r = max(1, int(math.ceil(0.05 * S / 2)))
        ok = (q[:, 0] >= r) & (q[:, 0] < W - r) & (q[:, 1] >= r) & (q[:, 1] < H - r)
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                img[q[ok, 1] + dy, q[ok, 0] + dx] = 255
    for g in np.arange(math.floor(lo[0] * 2) / 2, hi[0], 0.5):
        cv2.line(img, ipt((g, lo[1])), ipt((g, hi[1])), (170, 170, 170) if abs(g - round(g)) < 1e-6 else (205, 205, 205), 1)
    for g in np.arange(math.floor(lo[1] * 2) / 2, hi[1], 0.5):
        cv2.line(img, ipt((lo[0], g)), ipt((hi[0], g)), (170, 170, 170) if abs(g - round(g)) < 1e-6 else (205, 205, 205), 1)
    zt = an["zu"] if an["zu"] is not None else table_h
    bands = [(1.3, ZMAX, (190, 150, 190)), (zt + 0.05, 1.3, (0, 140, 255)), (0.03, 0.35, (0, 0, 0)), (0.35, zt - 0.10, (230, 60, 0)),
             (zt - 0.10, zt + 0.05, (0, 150, 0))]
    for a, b, col in bands:
        q = px(P[(z >= a) & (z < b), :2]).astype(int)
        ok = (q[:, 0] >= 0) & (q[:, 0] < W - 1) & (q[:, 1] >= 0) & (q[:, 1] < H - 1)
        q = q[ok]
        for dx, dy in ((0, 0), (1, 0), (0, 1), (1, 1)):
            img[q[:, 1] + dy, q[:, 0] + dx] = col
    for x0, y0, x1, y1 in an["walls"]:
        cv2.line(img, ipt((x0, y0)), ipt((x1, y1)), (120, 60, 120), 3, cv2.LINE_AA)
    if tab:
        for e in tab["edges"]:
            p0, p1 = np.array(e["p0"]), np.array(e["p1"])
            if e["seen"]:
                cv2.line(img, ipt(p0), ipt(p1), (0, 0, 230), 3, cv2.LINE_AA)
            else:
                nseg = max(2, int(e["len"] / 0.08))
                for k in range(0, nseg, 2):
                    cv2.line(img, ipt(p0 + (p1 - p0) * k / nseg), ipt(p0 + (p1 - p0) * (k + 1) / nseg), (0, 0, 230), 2, cv2.LINE_AA)
            m = np.array(e["mid"]) - 0.22 * np.array(e["n"])
            q = ipt(m)
            _txt(img, "E%d" % e["id"], (q[0] - 16, q[1] + 8), (0, 0, 200), 0.8, 2)
        for i, c in enumerate(tab["corners"]):
            cv2.circle(img, ipt(c), 5, (0, 0, 230), -1)
    for c in an["chairs"]:
        cv2.circle(img, ipt(c["xy"]), int(c["r"] * S), (200, 0, 200), 2, cv2.LINE_AA)
        q = ipt(c["xy"])
        _txt(img, "C%d" % c["id"], (q[0] - 14, q[1] + 7), (160, 0, 160), 0.65, 2)
    for t in an["things"]:
        q = ipt(t["xy"])
        r = int(max(t["size"]) * S / 2) + 4
        cv2.rectangle(img, (q[0] - r, q[1] - r), (q[0] + r, q[1] + r), (140, 110, 0), 2)
        lab = "T%d %s %.2fx%.2f h%.2f" % (t["id"], t["guess"], t["size"][0], t["size"][1], t["h"])
        tw = cv2.getTextSize(lab, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)[0][0]
        lx = q[0] + r + 3 if q[0] + r + 3 + tw < W - 4 else max(4, q[0] + r - tw)      # keep the label on the canvas
        ly = q[1] + 5 if lx > q[0] else max(34, q[1] - r - 6)
        _txt(img, lab, (lx, ly), (120, 90, 0), 0.5, 1)
    for s in an["stations"]:
        col = (0, 120, 0) if s["floor_seen"] >= 0.5 and s["edge_seen"] else (0, 140, 160)
        cv2.arrowedLine(img, ipt(s["pre"]), ipt(s["xy"]), col, 3, cv2.LINE_AA, tipLength=0.12)
        cv2.circle(img, ipt(s["pre"]), 6, col, -1)
        q = ipt(np.array(s["pre"]) + 0.0)
        _txt(img, "S%d" % s["id"], (q[0] + 8, q[1] - 8), col, 0.8, 2)
    pls = places or {}
    for nm, pl in pls.items():                              # the way in: from the point before a gap to the stop between the chairs
        if nm.endswith("_pre") and nm[:-4] + "_mid" in pls:
            t = pls[nm[:-4] + "_mid"]
            cv2.line(img, ipt((pl["x"], pl["y"])), ipt((t["x"], t["y"])), (200, 90, 0), 2, cv2.LINE_AA)
    for nm, pl in pls.items():
        if nm.startswith("_"):
            continue
        q = ipt((pl["x"], pl["y"]))
        h_ = np.array([math.cos(pl["yaw"]), math.sin(pl["yaw"])])
        col = (200, 90, 0) if nm.endswith("_pre") else (190, 0, 0)
        cv2.arrowedLine(img, q, ipt(np.array([pl["x"], pl["y"]]) + 0.32 * h_), col, 2, cv2.LINE_AA, tipLength=0.35)
        cv2.circle(img, q, 4 if nm.endswith("_pre") else 7, col, -1, cv2.LINE_AA)
        _txt(img, nm, (q[0] + 9, q[1] - 7), col, 0.6, 2)
    p = np.asarray(pose[:2], float)
    hd = np.array([math.cos(pose[2]), math.sin(pose[2])])
    cv2.circle(img, ipt(p), int(0.28 * S), (0, 0, 255), 2, cv2.LINE_AA)
    cv2.arrowedLine(img, ipt(p), ipt(p + 0.55 * hd), (0, 0, 255), 4, cv2.LINE_AA, tipLength=0.3)
    q = ipt(p)
    _txt(img, "ROBOT (%.2f, %.2f) %+.0f deg" % (p[0], p[1], math.degrees(pose[2])), (q[0] + 12, q[1] + int(0.28 * S) + 22), (0, 0, 220), 0.65, 2)
    for g in np.arange(math.ceil(lo[0] * 2) / 2, hi[0], 0.5):
        q = ipt((g, hi[1]))
        _txt(img, "%g" % g, (q[0] + 3, 20), (60, 60, 60), 0.55, 1)
        _txt(img, "%g" % g, (q[0] + 3, H - 8), (60, 60, 60), 0.55, 1)
    for g in np.arange(math.ceil(lo[1] * 2) / 2, hi[1], 0.5):
        q = ipt((lo[0], g))
        _txt(img, "%g" % g, (4, q[1] - 4), (60, 60, 60), 0.55, 1)
        _txt(img, "%g" % g, (W - 44, q[1] - 4), (60, 60, 60), 0.55, 1)
    leg = ["MAP frame: x right, y up, grid 0.5 m. " + title,
           "points: black 0.03-0.35 m, blue 0.35-%.2f, green table band, orange above table, pink > 1.3 m; purple lines = walls" % (zt - 0.10),
           "red = table (dashed edge = inferred), E0-3 edges, C = chair, T = thing, S = station (arrow pre -> edge), white = floor seen"
           + ("; dark blue dot + arrow = saved place and the way it faces" if places else "")]
    bar = np.full((22 * len(leg) + 10, W, 3), 255, np.uint8)
    for i, s in enumerate(leg):
        cv2.putText(bar, s, (8, 22 * (i + 1)), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 1, cv2.LINE_AA)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, np.vstack([img, bar]), [cv2.IMWRITE_JPEG_QUALITY, 88])


# ---------------------------------------------------------------------------------------------- text
def _lines(an, pose, fix, T, n_pts, n_surveys):
    L = ["MAP survey #%d: %d map points; robot in map (%.3f, %.3f) yaw %+.1f deg" % (n_surveys, n_pts, pose[0], pose[1], math.degrees(pose[2]))]
    if fix is None:
        L.append("fix: none (map reset, MAP = odometry frame now); T = [0, 0, 0]" if not any(T) else
                 "fix: none (fresh points, the frame of the map before is kept); T = [%.4f, %.3f, %.3f]" % (T[0], T[1], T[2]))
    else:
        L.append("fix: %s dyaw %+.2f deg dx %+.3f dy %+.3f (rms %.3f, n %d, %.0f%% of the scan matched); T = [%.4f, %.3f, %.3f]" % (
            "OK" if fix["ok"] else "REJECTED - odometry kept, scan NOT merged;", math.degrees(fix["dyaw"]), fix["dx"], fix["dy"], fix["rms"], fix["n"],
            100 * fix["frac"], T[0], T[1], T[2]))
    tab = an["table"]
    if tab is None:
        L.append("TABLE: not found (no flat underside near z %.2f)" % (an["zu"] if an["zu"] is not None else -1))
    else:
        L.append("TABLE: centre (%.2f, %.2f) size %.2f x %.2f m, long axis %+.1f deg, underside z %.3f m" % (
            tab["centre"][0], tab["centre"][1], tab["size"][0], tab["size"][1], math.degrees(tab["yaw"]), tab["height"]))
        L.append("  conf: " + tab["conf"])
        if tab.get("top_z"):
            L.append("  board edge seen up to z %.3f m (a rough check of the table top height, the lidar looks from below)" % tab["top_z"])
        for e in tab["edges"]:
            L.append("  E%d: (%.2f, %.2f) -> (%.2f, %.2f) len %.2f, %s" % (e["id"], e["p0"][0], e["p0"][1], e["p1"][0], e["p1"][1], e["len"], e["how"]))
    L.append("CHAIRS: %d" % len(an["chairs"]))
    for c in an["chairs"]:
        L.append("  C%d (%.2f, %.2f) r %.2f, %.2f m outside the table edge, top %.2f" % (c["id"], c["xy"][0], c["xy"][1], c["r"], c["d_edge"], c["h"]))
    L.append("STATIONS: %d (free gaps >= %.2f m along the table edges)" % (len(an["stations"]), GAP_MIN))
    for s in an["stations"]:
        note = []
        if not s["edge_seen"]:
            note.append("edge inferred")
        if s["floor_seen"] < 0.5:
            note.append("corridor mostly UNSEEN")
        L.append("  S%d E%d at (%.2f, %.2f) yaw %+.1f deg gap %.2f m, pre (%.2f, %.2f), floor seen %.0f%%%s" % (
            s["id"], s["edge"], s["xy"][0], s["xy"][1], math.degrees(s["yaw"]), s["gap"], s["pre"][0], s["pre"][1], 100 * s["floor_seen"],
            (" [" + ", ".join(note) + "]") if note else ""))
    for g in an["narrow"]:
        L.append("  (too narrow for a station: E%d gap %.2f m at (%.2f, %.2f))" % (g["edge"], g["gap"], g["xy"][0], g["xy"][1]))
    L.append("THINGS: %d (floor-standing, not walls, not at the table)" % len(an["things"]))
    for t in an["things"]:
        L.append("  T%d (%.2f, %.2f) %.2f x %.2f m, top %.2f m, %.1f m from the robot %s" % (
            t["id"], t["xy"][0], t["xy"][1], t["size"][0], t["size"][1], t["h"], t["d_robot"], t["guess"]))
    return L


# ---------------------------------------------------------------------------------------------- API
def survey(odom, table_h, data_dir, peek_dir, reset=False, sec=2.0, _xyz=None, T0=None, clear=None):
    """capture, level, put into the MAP frame with `odom` ([x, y, yaw] of the turning centre), register against the stored map
    (init = stored T applied to odom), merge (2 cm voxels), analyse, draw peek_dir/map.jpg, store data_dir/map.npz + map.json.
    Returns {"pose", "fix", "T", "table", "chairs", "things", "stations", "lines"}:
      pose  [x, y, yaw] of the turning centre in the MAP frame
      T     [dyaw, dx, dy]: xy_map = R(dyaw) xy_odom + [dx, dy], yaw_map = yaw_odom + dyaw   (odom2map / map2odom)
      fix   None after reset, else {"dyaw", "dx", "dy" (= T as measured now), "rms", "n", "frac", "ok"}; when ok is False the
            registration was rejected: the previous T is kept and the scan is NOT merged (the analysis is of the old map)
      reset with T0 = [dyaw, dx, dy] (2026-11-25): the stored points are thrown away but the MAP frame stays the one T0
            describes (the caller has just confirmed T0 with `localize`), so places saved in the old map keep their meaning.
            The files of the map before are kept as map_prev.npz / map_prev.json.
      table corners CCW, edge i = corners[i] -> corners[i+1]; extra keys "edges" (per edge: seen / inferred), "frame"
      stations extra keys: "s" (free interval along the edge from corners[edge]), "floor_seen" (0..1), "edge_seen"."""
    odom = [float(v) for v in odom[:3]]
    global ROOM
    room = None
    try:
        room = json.load(open(data_dir + "/map.json")).get("room")
    except Exception:  # noqa: BLE001
        pass
    old = None if reset else _load(data_dir)
    if clear is not None:
        # 2026-11-26 `survey room`: the things in the room were moved (another table, other chairs), the walls and the
        # corridor were not. The stored points inside the rectangle go; the scan is registered by what lies outside it.
        if old is None:
            raise RuntimeError("survey room needs the stored map (the corridor and the walls are taken from it)")
        room = [float(v) for v in clear[:4]]
        keep = ~_inrect(old["P"][:, :2], room)
        n_out = int((~keep).sum())
        old = dict(old)
        old["P"], old["cnt"] = old["P"][keep], old["cnt"][keep]
    ROOM = None if (reset and T0 is None) else room
    pb = _scan(sec, _xyz)
    if reset:                                               # after the capture: a failed capture leaves the old map alone
        for f in ("map.npz", "map.json"):
            if os.path.exists(data_dir + "/" + f):
                try:
                    import shutil
                    shutil.copy2(data_dir + "/" + f, data_dir + "/" + f.replace("map.", "map_prev."))
                except Exception:  # noqa: BLE001
                    pass
    T = ([float(v) for v in T0[:3]] if (reset and T0 is not None) else [0.0, 0.0, 0.0]) if old is None else list(old["meta"]["T"])
    pose = odom2map(T, odom)
    pw = _to(pb, pose)
    obs = pw[:, 2] >= 0.03
    Pn, cn = _vox(pw[obs])
    fl = pb[:, 2] < 0.03
    near = np.hypot(pb[fl, 0], pb[fl, 1]) < 7.0
    fix = None
    if old is not None:
        if clear is not None:
            mk = ~_inrect(Pn[:, :2], room)
            yaw, t, r, ok = _register(_reg2d(old["P"], old["cnt"]), _reg2d(Pn[mk], cn[mk]), pose[:2])
            if not ok:                                      # nothing has been written yet: the stored map is as it was
                raise RuntimeError("survey room: the scan does not fit the walls of the stored map (rms %.3f m, %d points, %.0f%% matched) - "
                                   "nothing changed. `here NAME` / `here X Y DEG` first, or stand where more of the walls is in sight" % (
                                       float(r["rms"]), int(r["n"]), 100 * float(r["frac"])))
            for f in ("map.npz", "map.json"):
                try:
                    import shutil
                    shutil.copy2(data_dir + "/" + f, data_dir + "/" + f.replace("map.", "map_prev."))
                except Exception:  # noqa: BLE001
                    pass
        else:
            yaw, t, r, ok = _register(_reg2d(old["P"], old["cnt"]), _reg2d(Pn, cn), pose[:2])
        Tn = _compose(yaw, t, T)
        fix = {"dyaw": Tn[0], "dx": Tn[1], "dy": Tn[2], "rms": float(r["rms"]), "n": int(r["n"]), "frac": float(r["frac"]), "ok": ok,
               "step": [float(yaw), float(t[0]), float(t[1])]}
        if ok:
            T = Tn
            pose = odom2map(T, odom)
            pw = _to(pb, pose)
            Pn, cn = _vox(pw[obs])
            P, cnt = _vox(np.vstack([old["P"], Pn]), np.concatenate([old["cnt"], cn]))
            fcell = np.unique(np.vstack([old["floor"], np.floor(pw[fl][near][:, :2] / 0.05).astype(np.int64)]), axis=0)
        else:
            P, cnt, fcell = old["P"], old["cnt"], old["floor"]
    else:
        P, cnt = Pn, cn
        fcell = np.unique(np.floor(pw[fl][near][:, :2] / 0.05).astype(np.int64), axis=0)
    prev_tab = old["meta"].get("table") if (old is not None and clear is None) else None
    an = _analyse(P, cnt, fcell, float(table_h), pose, prev_tab)
    nsv = (old["meta"].get("n_surveys", 0) if old is not None else 0) + 1
    lines = _lines(an, pose, fix, T, len(P), nsv)
    out = {"pose": pose, "fix": fix, "T": T, "table": an["table"], "chairs": an["chairs"], "things": an["things"],
           "stations": an["stations"], "narrow": an["narrow"], "lines": lines}
    hist = (old["meta"].get("surveys", []) if old is not None else []) + [{"t": time.time(), "odom": odom, "pose": pose, "fix": fix}]
    if clear is not None:
        lines.insert(0, "room cleared: %d stored points inside x %.2f … %.2f, y %+.2f … %+.2f dropped, %d kept (walls, corridor); the table is looked for inside this rectangle from now on" % (
            n_out, room[0], room[2], room[1], room[3], int(keep.sum())))
    meta = {"room": ROOM, "T": T, "n_surveys": nsv, "surveys": hist[-50:], "table_h": float(table_h), "table": an["table"], "chairs": an["chairs"],
            "things": an["things"], "stations": an["stations"], "walls": an["walls"]}
    _save(data_dir, P, cnt, fcell, meta)
    try:
        _draw(peek_dir + "/map.jpg", P, fcell, an, pose, float(table_h), "survey #%d, %s" % (nsv, time.strftime("%H:%M:%S")))
    except Exception as e:                                  # the numbers matter more than the picture
        lines.append("map.jpg NOT drawn: %r" % (e,))
    return out


def localize(odom, data_dir, sec=1.5, _xyz=None):
    """capture + register against the stored map only (no merge, no picture). -> {"pose", "T", "rms", "n", "frac", "ok"}.
    When the registration is rejected ("ok" False) pose / T are the stored T applied to odom. A good T is stored in map.json."""
    old = _load(data_dir)
    if old is None:
        raise RuntimeError("mrmap.localize: no map in %s - run survey(reset=True) first" % data_dir)
    odom = [float(v) for v in odom[:3]]
    T = list(old["meta"]["T"])
    pose = odom2map(T, odom)
    pw = _to(_scan(sec, _xyz), pose)
    Pn, cn = _vox(pw[pw[:, 2] >= 0.03])
    yaw, t, r, ok = _register(_reg2d(old["P"], old["cnt"]), _reg2d(Pn, cn), pose[:2])
    if ok:
        T = _compose(yaw, t, T)
        pose = odom2map(T, odom)
        old["meta"]["T"] = T
        with open(data_dir + "/map.json.tmp", "w") as f:
            json.dump(old["meta"], f, indent=1)
        os.replace(data_dir + "/map.json.tmp", data_dir + "/map.json")
    return {"pose": pose, "T": T, "rms": float(r["rms"]), "n": int(r["n"]), "frac": float(r["frac"]), "ok": ok}


# ---------------------------------------------------------------------------------------------- patrol stops
D_OPEN = 0.59                # turning centre to the table edge at a stop on an open side (the west-side places of 2026-11-20: 0.58-0.59)
D_IN = 0.34                  # ... at a stop between two chairs (n_mid / s_mid of 2026-11-20: 0.32-0.36)
PRE_RUN = 0.82               # the straight drive from the point before a gap to the stop (MEASURED 2026-11-20: go + squeeze 0.82, twice)
GAP_OPEN = 1.10              # free width along the edge from which `go` drives straight to the stop
GAP_SQ = 0.55                # ... from which `squeeze` is worth trying (the map reads gaps 5-10 cm narrower than the live lidar;
#                              squeeze measures for itself and refuses under 0.60 m)
CORNER_OUT = 0.66            # a corner look-out stands this far outside BOTH edges of the corner (0.93 m off the corner; ne / nw / se of 2026-11-20)
BIN_OUT = 0.88               # the place in front of a waste bin: this far from its middle (bin_a / bin_b of 2026-11-20)


def _compass(n):
    """name of a table side from its outward normal in the MAP frame: +x = e, +y = n (as in the picture)"""
    return "enws"[int(round(math.atan2(n[1], n[0]) / (math.pi / 2))) % 4]


def _room_fn(data_dir):
    import mrnav
    dist, lo = mrnav._grid(data_dir, None)
    h, w = dist.shape

    def room(xy):
        j, i = int((xy[1] - lo[1]) / mrnav.G), int((xy[0] - lo[0]) / mrnav.G)
        return float(dist[j, i]) if 0 <= j < h and 0 <= i < w else 9.0
    return room


def _interval(free, s, wmin=0.35, reach=0.6):
    """the free stretch of an edge for position s: the one that holds s, else the nearest one at least wmin wide whose
    nearer end is within `reach` of s. -> [s0, s1] | None"""
    for a, b in free:
        if a <= s <= b:
            return [a, b]
    best = None
    for a, b in free:
        if b - a < wmin:
            continue
        d = a - s if s < a else s - b
        if d <= reach and (best is None or d < best[0]):
            best = (d, [a, b])
    return best[1] if best else None


def _edge_stop(e, free, s_want, room):
    """where the robot stands at edge e to have position s_want (metres along the edge from p0) straight ahead, and how it
    gets there. -> dict(how = go | squeeze | narrow | blocked, x, y, yaw, gap, s, off (how far along the edge the stop is
    from s_want, + = toward p1 = the robot's RIGHT), pre (the point before the gap), room (m to the nearest thing))"""
    p0, p1, n = np.array(e["p0"]), np.array(e["p1"]), np.array(e["n"])
    L = float(e["len"])
    u = (p1 - p0) / L
    yaw = float(math.atan2(-n[1], -n[0]))
    iv = _interval(free, s_want)
    out = {"yaw": yaw, "edge": int(e["id"]), "side": _compass(n), "seen": bool(e.get("seen", True))}
    if iv is None:
        out.update(how="blocked", text="something stands in front of this part of the edge (no free stretch within 0.6 m)")
        return out
    s0, s1 = iv
    # the end of an edge is open floor round the corner as far as this analysis goes: only a chair / thing counts as a side
    lo_open, hi_open = s0 <= 0.011, s1 >= L - 0.02
    gap = s1 - s0
    wide = gap + (1.0 if lo_open else 0.0) + (1.0 if hi_open else 0.0)       # room to either side as the body meets it
    if wide >= GAP_OPEN:
        a = -9.0 if lo_open else s0 + 0.5 * GAP_OPEN
        b = 9.0 if hi_open else s1 - 0.5 * GAP_OPEN
        s = float(np.clip(s_want, a, b)) if a <= b else 0.5 * (s0 + s1)
        s = float(np.clip(s, -0.20, L + 0.20))              # never further round the corner than the base still faces this edge
        how, D = "go", D_OPEN
    elif gap >= GAP_SQ:
        s, how, D = 0.5 * (s0 + s1), "squeeze", D_IN
    else:
        s, how, D = 0.5 * (s0 + s1), "narrow", D_IN
    xy = p0 + u * s + n * D
    out.update(how=how, x=float(xy[0]), y=float(xy[1]), gap=float(gap), s=float(s), off=float(s - s_want), room=room(xy),
               open_ends=[bool(lo_open), bool(hi_open)])
    if how != "go":
        pre = p0 + u * s + n * (D + PRE_RUN)
        out["pre"] = [float(pre[0]), float(pre[1])]
        out["pre_room"] = room(pre)
    return out


def stops(data_dir, table_h, pose=(0.0, 0.0, 0.0)):
    """the stops of a patrol round the table, worked out from the stored map (operator 2026-11-24: the stops are the middle
    of every table edge, plus a look at the four corners): the middle of each of the four edges (where the robot stands at
    the table; between chairs: the point before the gap + the straight way in), a look-out outside each corner, the place
    in front of every waste bin the lidar sees. Nothing moves. -> {"stops": [dict(name, kind = edge | pre | corner | bin,
    x, y, yaw, how, text, ...)], "notes": [...], "table", "an"}; a stop without "x" could not be placed (text says why)."""
    old = _load(data_dir)
    if old is None:
        raise RuntimeError("mrmap.stops: no map in %s - survey first" % data_dir)
    an = _analyse(old["P"], old["cnt"], old["floor"], float(table_h), [float(v) for v in pose[:3]], old["meta"].get("table"))
    tab = an["table"]
    if tab is None:
        raise RuntimeError("mrmap.stops: the map has no table - survey from nearer the table")
    room = _room_fn(data_dir)
    out, notes = [], []
    es = tab["edges"]
    for e in es:
        nm = _compass(e["n"])
        r = _edge_stop(e, an["free"].get(e["id"], []), 0.5 * e["len"], room)
        r.update(name=nm + "_mid", kind="edge", len=float(e["len"]))
        if not e.get("seen", True):
            notes.append("edge %s is INFERRED, not seen as a line - survey from the two corners at its ends, then stops make again" % nm.upper())
        if r["how"] == "go":
            r["text"] = "open side (%.2f m free round the middle): go %s_mid" % (r["gap"], nm)
        elif r["how"] in ("squeeze", "narrow"):
            if r["how"] == "squeeze":
                r["text"] = "between chairs, the map reads the gap %.2f m: go %s_pre, then squeeze %.2f (it measures the gap itself; under 0.60 m it refuses - then ask for the chairs to be pulled apart to 0.75 m)" % (r["gap"], nm, PRE_RUN)
            else:
                r["text"] = "the gap at the middle is only %.2f m on the map (the base is 0.484 m wide and needs 0.60 m): go %s_pre and try squeeze %.2f, or ask for the chairs to be pulled apart to 0.75 m" % (r["gap"], nm, PRE_RUN)
            out.append({"name": nm + "_pre", "kind": "pre", "x": r["pre"][0], "y": r["pre"][1], "yaw": r["yaw"], "how": "go", "room": r["pre_room"],
                        "text": "the point before the gap of %s_mid, facing the table: go %s_pre" % (nm, nm)})
        if r["how"] != "blocked" and abs(r["off"]) > 0.05:
            r["text"] += " | stands %.2f m to the %s of the true middle (seen from the robot)" % (abs(r["off"]), "right" if r["off"] > 0 else "left")
        out.append(r)
    cen = np.array(tab["centre"])
    for i in range(4):
        a, b = es[i - 1], es[i]                             # edge i-1 ends, edge i begins at corner i
        c = np.array(b["p0"])
        d = np.array(a["n"]) + np.array(b["n"])
        pair = {_compass(a["n"]), _compass(b["n"])}
        nm = "".join(k for k in "ns" if k in pair) + "".join(k for k in "ew" if k in pair)
        r = {"name": nm, "kind": "corner", "yaw": float(math.atan2(-d[1], -d[0])), "how": "go"}
        for k in np.arange(CORNER_OUT, CORNER_OUT + 0.81, 0.1):
            xy = c + k * d
            if room(xy) >= 0.32:
                r.update(x=float(xy[0]), y=float(xy[1]), room=room(xy), out=float(k),
                         text="look-out %.2f m off the corner%s: go %s, view 0.40 0" % (
                             k * math.sqrt(2.0), "" if k < CORNER_OUT + 0.05 else " (further out: something stands nearer)", nm))
                break
        else:
            r.update(how="blocked", text="no free floor within 2 m outside this corner on its diagonal - drive to a point by eye and `mark %s`" % nm)
        out.append(r)
    f = tab["frame"]
    axes = [np.array([math.cos(f["th"]), math.sin(f["th"])]), np.array([-math.sin(f["th"]), math.cos(f["th"])])]
    axes = axes + [-axes[0], -axes[1]]
    bins = [t for t in an["things"] if t.get("guess") == "bin?"]
    bins.sort(key=lambda t: -t["xy"][0])
    for k, t in enumerate(bins[:4]):
        bxy = np.array(t["xy"])
        v = cen - bxy
        r = {"name": "bin_" + "abcd"[k], "kind": "bin", "how": "go", "bin": [float(bxy[0]), float(bxy[1])], "rim": float(t["h"])}
        for ax in sorted(axes, key=lambda q: -float(q @ v)):
            xy = bxy + BIN_OUT * ax
            if room(xy) >= 0.25:
                r.update(x=float(xy[0]), y=float(xy[1]), yaw=float(math.atan2(-ax[1], -ax[0])), room=room(xy),
                         text="in front of a bin-sized thing at map (%.2f, %+.2f), top %.2f m - LOOK that it is a bin; register: bin map %.2f %.2f" % (
                             bxy[0], bxy[1], t["h"], bxy[0], bxy[1]))
                break
        else:
            r.update(how="blocked", text="a bin-sized thing at map (%.2f, %+.2f) with no free floor in front" % (bxy[0], bxy[1]))
        out.append(r)
    return {"stops": out, "notes": notes, "table": tab, "an": an}


def stand_for(data_dir, table_h, xy, lat=0.0, an=None):
    """where to stand at the table for a thing on it at MAP point xy: for the (up to two) edges it is nearest to, the
    stop that has it `lat` metres to the robot's left (0 = straight ahead; +0.16 = in front of the left shoulder).
    -> list of dict(side, depth (metres in from that edge), + the keys of _edge_stop), nearest edge first."""
    if an is None:
        old = _load(data_dir)
        if old is None:
            raise RuntimeError("mrmap.stand_for: no map in %s - survey first" % data_dir)
        an = _analyse(old["P"], old["cnt"], old["floor"], float(table_h), [0.0, 0.0, 0.0], old["meta"].get("table"))
    tab = an["table"]
    if tab is None:
        raise RuntimeError("mrmap.stand_for: the map has no table")
    room = _room_fn(data_dir)
    xy = np.asarray(xy[:2], float)
    out = []
    for e in tab["edges"]:
        p0, p1, n = np.array(e["p0"]), np.array(e["p1"]), np.array(e["n"])
        L = float(e["len"])
        u = (p1 - p0) / L
        depth, s = float(-(n @ (xy - p0))), float(u @ (xy - p0))
        if not -0.15 <= s <= L + 0.15:
            continue
        r = _edge_stop(e, an["free"].get(e["id"], []), s + float(lat), room)      # the robot's left is -u: it stands `lat` toward p1
        r.update(depth=depth, s_thing=s)
        out.append(r)
    out.sort(key=lambda r: r["depth"])
    return out[:2]


def draw_places(data_dir, peek_dir, table_h, pose, places, name="stops", an=None, title=""):
    """the map picture with the saved places on it (no automatic stations), for the operator -> path"""
    old = _load(data_dir)
    if old is None:
        raise RuntimeError("mrmap.draw_places: no map in %s" % data_dir)
    if an is None:
        an = _analyse(old["P"], old["cnt"], old["floor"], float(table_h), [float(v) for v in pose[:3]], old["meta"].get("table"))
    an = dict(an, stations=[])
    path = peek_dir + "/%s.jpg" % name
    _draw(path, old["P"], old["floor"], an, pose, float(table_h), title or "places, %s" % time.strftime("%H:%M:%S"), places=places)
    return path


def path_free(p0, p1, half_w, data_dir):
    """straight corridor p0 -> p1 (MAP frame, +- half_w) against the stored obstacle points 0.03..1.3 m above the floor.
    Points within 0.30 m of p0 are ignored. A point blocks only with >= 2 more corridor points within 6 cm (no lone strays).
    -> (ok, distance from p0 along the path to the first blocking point | None, [x, y] of it | None)."""
    old = _load(data_dir)
    if old is None:
        raise RuntimeError("mrmap.path_free: no map in %s - run survey(reset=True) first" % data_dir)
    P = old["P"]
    p0, p1 = np.asarray(p0[:2], float), np.asarray(p1[:2], float)
    L = float(np.hypot(*(p1 - p0)))
    if L < 1e-6:
        return True, None, None
    u = (p1 - p0) / L
    d = P[:, :2] - p0
    al, lat = d @ u, d @ np.array([-u[1], u[0]])
    m = (P[:, 2] > 0.03) & (P[:, 2] < 1.3) & (al >= 0) & (al <= L) & (np.abs(lat) <= half_w) & (np.hypot(d[:, 0], d[:, 1]) > 0.30)
    if not m.any():
        return True, None, None
    Q, a = P[m], al[m]
    o = np.argsort(a)
    Q, a = Q[o], a[o]
    from scipy.spatial import cKDTree
    nb = cKDTree(Q).query_ball_point(Q, 0.06, return_length=True)
    k = np.nonzero(nb >= 3)[0]
    if not len(k):
        return True, None, None
    return False, float(a[k[0]]), [float(Q[k[0], 0]), float(Q[k[0], 1])]


if __name__ == "__main__":
    HOME = os.path.expanduser("~")
    MR_HOME = os.environ.get("R1D_MR_HOME") or HOME + "/mr"
    data_dir, peek_dir = MR_HOME + "/data", MR_HOME + "/peek"
    verb = sys.argv[1] if len(sys.argv) > 1 else ""
    if verb in ("survey", "localize"):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import r1c
        od = r1c.R1C().state()["odom"]
        if verb == "survey":
            th = 0.712
            try:
                th = float(json.load(open(MR_HOME + "/state.json"))["site"]["table_h"])
            except Exception:
                pass
            t0 = time.time()
            r = survey(od, th, data_dir, peek_dir, reset="reset" in sys.argv[2:])
            print("\n".join(r["lines"]))
            print("odom %s table_h %.3f, %.1f s, picture %s/map.jpg" % (np.round(od, 4).tolist(), th, time.time() - t0, peek_dir))
        else:
            print(json.dumps(localize(od, data_dir)))
    elif verb == "path":
        v = [float(x) for x in sys.argv[2:]]
        print(path_free(v[0:2], v[2:4], v[4] if len(v) > 4 else ROBOT_W / 2, data_dir))
    else:
        print(__doc__)
