"""mrnav - getting around the mapped room (robot side): a path round the obstacles of the lidar map (mrmap) and a live
lidar look before every leg.

  look(odom, T, data_dir)                 -> {"xy": (N,2) what the lidar sees NOW in the body's height band (MAP frame),
                                              "new": n points that are not in the map, "gone": n map points removed}
                                             Things that were moved away since the map was made are taken out of the map
                                             (a map point is dropped when the lidar now sees clearly past it).
  plan(p0, p1, data_dir, extra=None)      -> [[x, y], ...] way points from p0 to p1 (MAP frame, p0 not included), each leg
                                             a straight line the body fits through; RuntimeError(reason) when there is none
CLI:  python mrnav.py plan X0 Y0 X1 Y1
Numbers: the body is taken as a disc of R_BODY (base 0.5 m square, turning in place; hanging arms stay inside it); the path
keeps R_SOFT away from things where it can. Written 2026-11-19 evening.
"""
import heapq
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cv2  # noqa: E402
import mrmap  # noqa: E402

G = 0.05
R_BODY = 0.34
R_SOFT = 0.55
Z0, Z1 = 0.03, 1.30          # what the body can hit
BIN = math.radians(1.5)


def _band(P):
    return P[(P[:, 2] > Z0) & (P[:, 2] < Z1)]


def look(odom, T, data_dir, sec=1.0):
    old = mrmap._load(data_dir)
    if old is None:
        raise RuntimeError("mrnav.look: no map - survey first")
    pose = mrmap.odom2map(T, [float(v) for v in odom[:3]])
    pb = mrmap._scan(sec)
    pb = pb[~((np.hypot(pb[:, 0], pb[:, 1]) < 0.75) & (pb[:, 2] > 0.45))]      # the robot's own raised arms / hands
    now = _band(mrmap._to(pb, pose))[:, :2]
    P, cnt = old["P"], old["cnt"]
    # what the lidar sees now, by direction from the lidar: number of returns and the nearest one
    org = np.array([mrmap.LIDAR_AHEAD, 0.0, 0.2])

    def sph(q):
        v = q - org
        r = np.linalg.norm(v, axis=1)
        az = ((np.arctan2(v[:, 1], v[:, 0]) + math.pi) / BIN).astype(int) % 240
        el = np.clip(((np.arctan2(v[:, 2], np.hypot(v[:, 0], v[:, 1])) + math.pi / 2) / BIN).astype(int), 0, 119)
        return az * 120 + el, r
    k, r = sph(pb)
    n = np.bincount(k, minlength=240 * 120)
    rmin = np.full(240 * 120, 1e9)
    np.minimum.at(rmin, k, r)
    # map points of the body's height band within 5 m, in the robot's frame
    Pb = P.copy()
    Pb[:, :2] = (P[:, :2] - np.asarray(pose[:2])) @ mrmap.R2(pose[2])
    cand = (P[:, 2] > Z0) & (P[:, 2] < Z1) & (np.hypot(Pb[:, 0], Pb[:, 1]) < 5.0) & (np.hypot(Pb[:, 0], Pb[:, 1]) > mrmap.SELF_R)
    km, rm = sph(Pb[cand])
    past = (n[km] >= 3) & (rmin[km] > rm + 0.30)
    # MEASURED 2026-11-19: dropping single seen-past points ate 20-45 % of chairs that still stood there (the lidar looks
    # through mesh backs and past thin legs). A thing counts as gone only by whole 10 cm cells: at least 80 % of the
    # cell's points seen past, and no return now in the cell or the eight round it.
    ci = np.floor(P[cand][:, :2] / 0.10).astype(np.int64)
    key = (ci[:, 0] + 4096) * 8192 + ci[:, 1] + 4096
    uk, inv = np.unique(key, return_inverse=True)
    inv = inv.ravel()
    frac = np.bincount(inv, weights=past.astype(float)) / np.maximum(1, np.bincount(inv))
    ni = np.floor(now / 0.10).astype(np.int64)
    live = set()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            live.update(((ni[:, 0] + dx + 4096) * 8192 + ni[:, 1] + dy + 4096).tolist())
    cell_gone = (frac >= 0.8) & ~np.isin(uk, np.fromiter(live, np.int64, len(live)))
    gone = cell_gone[inv]
    n_gone = int(gone.sum())
    if n_gone:
        keep = np.ones(len(P), bool)
        keep[np.nonzero(cand)[0][gone]] = False
        mrmap._save(data_dir, P[keep], cnt[keep], old["floor"], old["meta"])
        P = P[keep]
    # points seen now that the map does not have (within 8 cm)
    from scipy.spatial import cKDTree
    mp = _band(P)[:, :2]
    d = cKDTree(mp).query(now, k=1)[0] if len(mp) and len(now) else np.zeros(len(now))
    return {"xy": now, "new": int((d > 0.08).sum()), "gone": n_gone}


def _grid(data_dir, extra):
    old = mrmap._load(data_dir)
    if old is None:
        raise RuntimeError("mrnav.plan: no map - survey first")
    xy = _band(old["P"])[:, :2]
    lo = xy.min(0) - 0.5
    w, h = int((xy[:, 0].max() + 0.5 - lo[0]) / G) + 1, int((xy[:, 1].max() + 0.5 - lo[1]) / G) + 1
    cnt = np.zeros((h, w), np.int32)
    ij = ((xy - lo) / G).astype(int)
    np.add.at(cnt, (ij[:, 1], ij[:, 0]), 1)
    occ = (cnt >= 2).astype(np.uint8)
    if extra is not None and len(extra):
        e = ((np.asarray(extra, float) - lo) / G).astype(int)
        e = e[(e[:, 0] >= 0) & (e[:, 0] < w) & (e[:, 1] >= 0) & (e[:, 1] < h)]
        c2 = np.zeros((h, w), np.int32)
        np.add.at(c2, (e[:, 1], e[:, 0]), 1)
        occ[c2 >= 3] = 1
    tab = old["meta"].get("table")
    if tab:                                                  # the table is a solid block for the body
        cv2.fillPoly(occ, [np.round((np.array(tab["corners"]) - lo) / G).astype(np.int32)], 1)
    for z in nogo(data_dir):                                 # keep-out areas (2026-11-25 late: the stairwell off the corridor)
        a = np.clip(np.floor((np.array([min(z["x0"], z["x1"]), min(z["y0"], z["y1"])]) - lo) / G).astype(int), [0, 0], [w - 1, h - 1])
        b = np.clip(np.ceil((np.array([max(z["x0"], z["x1"]), max(z["y0"], z["y1"])]) - lo) / G).astype(int), [0, 0], [w - 1, h - 1])
        occ[a[1]:b[1] + 1, a[0]:b[0] + 1] = 1
    dist = cv2.distanceTransform((1 - occ).astype(np.uint8), cv2.DIST_L2, 5) * G
    return dist, lo


def nogo(data_dir):
    """keep-out areas of the MAP: rectangles the planner takes as solid (`go` never ends in one, never crosses one and
    keeps the body's margin from it). The lidar map knows only what stands in the way - a staircase going DOWN is empty
    space to it. data_dir/nogo.json = [{"name", "x0", "y0", "x1", "y1"}], written by `mr.sh nogo`. Only `go` plans on the
    map: drive / squeeze / door verbs do not look at these."""
    f = data_dir + "/nogo.json"
    if not os.path.exists(f):
        return []                                           # no file: the site has no keep-out areas
    try:
        with open(f) as fh:
            zs = json.load(fh)
    except (OSError, ValueError) as e:
        # 2026-12-18: an unreadable / corrupt file used to look like "no keep-out areas" and the planner went on
        # without them. It is now an error the caller cannot miss.
        raise RuntimeError("keep-out areas unreadable: %s (%s)" % (f, e))
    if not isinstance(zs, list) or any(not isinstance(z, dict) or not all(k in z for k in ("x0", "y0", "x1", "y1")) for z in zs):
        raise RuntimeError("keep-out areas unreadable: %s (every record needs x0, y0, x1, y1)" % f)
    for z in zs:
        # 2026-12-21: the four keys were only checked for being there. A record with "x0": "a" or null passed here and
        # made float() raise ValueError / TypeError inside the planner, which `go` does not catch (it catches
        # RuntimeError): a traceback after the robot had already engaged and backed off. Such a file is unreadable too.
        try:
            for k in ("x0", "y0", "x1", "y1"):
                float(z[k])
        except (TypeError, ValueError) as e:
            raise RuntimeError("keep-out areas unreadable: %s (area %r: x0, y0, x1, y1 must be numbers - %s)" % (f, z.get("name"), e))
    return zs


def seg_hits_nogo(p0, p1, data_dir, margin=R_BODY):
    """does the straight segment p0 -> p1 (MAP frame) touch a keep-out area, grown by the body's margin? -> the name of
    that area, None when the segment is clear. A target inside an area is the end of a segment that touches it.
    Used by `go ... force` (2026-12-18): force takes a straight line past ordinary obstacles, never through a
    keep-out area."""
    a, b = np.asarray(p0[:2], float), np.asarray(p1[:2], float)
    d = b - a
    for z in nogo(data_dir):
        x0, x1 = min(float(z["x0"]), float(z["x1"])) - margin, max(float(z["x0"]), float(z["x1"])) + margin
        y0, y1 = min(float(z["y0"]), float(z["y1"])) - margin, max(float(z["y0"]), float(z["y1"])) + margin
        t0, t1 = 0.0, 1.0                                    # Liang-Barsky: the part of the segment inside the rectangle
        for p, q in ((-d[0], a[0] - x0), (d[0], x1 - a[0]), (-d[1], a[1] - y0), (d[1], y1 - a[1])):
            if p == 0.0:
                if q < 0.0:
                    t0, t1 = 1.0, 0.0
                    break
                continue
            r = q / p
            if p < 0.0:
                t0 = max(t0, r)
            else:
                t1 = min(t1, r)
        if t0 <= t1:
            return z.get("name", "(unnamed)")
    return None


def plan(p0, p1, data_dir, extra=None, radius=R_BODY):
    dist, lo = _grid(data_dir, extra)
    h, w = dist.shape
    p0, p1 = np.asarray(p0[:2], float), np.asarray(p1[:2], float)

    def cell(p):
        return int((p[1] - lo[1]) / G), int((p[0] - lo[0]) / G)
    s, g = cell(p0), cell(p1)
    for nm, c in (("the start", s), ("the goal", g)):
        if not (0 <= c[0] < h and 0 <= c[1] < w):
            raise RuntimeError("%s is outside the map" % nm)
    yy, xx = np.mgrid[0:h, 0:w]
    block = dist < radius
    # where the robot stands now and where it is asked to stand it may be closer to things than the travelling margin
    for c, rad, need in ((s, 0.45, 0.12), (g, 0.40, 0.25)):
        near = np.hypot(yy - c[0], xx - c[1]) * G < rad
        block[near & (dist >= need)] = False
    if block[g]:
        raise RuntimeError("the goal (%.2f, %+.2f) is only %.2f m from something - the base needs 0.25 m" % (p1[0], p1[1], float(dist[g])))
    block[s] = False
    cost = 1.0 + 4.0 * np.clip(radius + 0.21 - dist, 0.0, None) / 0.21
    best = np.full((h, w), np.inf)
    prev = {}
    best[s] = 0.0
    pq = [(0.0, s)]
    nb = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    while pq:
        f, c = heapq.heappop(pq)
        if c == g:
            break
        bc = best[c]
        if f - math.hypot(c[0] - g[0], c[1] - g[1]) > bc + 1e-6:
            continue
        for dj, di, st in nb:
            q = (c[0] + dj, c[1] + di)
            if not (0 <= q[0] < h and 0 <= q[1] < w) or block[q]:
                continue
            v = bc + st * cost[q]
            if v < best[q]:
                best[q] = v
                prev[q] = c
                heapq.heappush(pq, (v + math.hypot(q[0] - g[0], q[1] - g[1]), q))
    if not np.isfinite(best[g]):
        raise RuntimeError("no way from (%.2f, %+.2f) to (%.2f, %+.2f): everything between is closer than %.2f m to something" % (
            p0[0], p0[1], p1[0], p1[1], radius))
    path = [g]
    while path[-1] != s:
        path.append(prev[path[-1]])
    path = path[::-1]
    pts = [p0] + [np.array([lo[0] + (c[1] + 0.5) * G, lo[1] + (c[0] + 0.5) * G]) for c in path[1:-1]] + [p1]

    dpath = np.array([float(dist[c]) for c in path])

    def clear(i, j):
        a, b = pts[i], pts[j]
        n = max(2, int(np.linalg.norm(b - a) / 0.025))
        q = a + (b - a) * np.linspace(0.0, 1.0, n)[:, None]
        jj = np.clip(((q[:, 1] - lo[1]) / G).astype(int), 0, h - 1)
        ii = np.clip(((q[:, 0] - lo[0]) / G).astype(int), 0, w - 1)
        # a short cut may not pass closer to things than the found path does (up to 0.5 m, where it no longer matters)
        return not block[jj, ii].any() and float(dist[jj, ii].min()) >= min(0.45, float(dpath[i:j + 1].min())) - 0.05
    out, i = [], 0
    while i < len(pts) - 1:                                  # the fewest straight legs: always the furthest point that can be driven to
        j = len(pts) - 1
        while j > i + 1 and not clear(i, j):
            j -= 1
        out.append([float(pts[j][0]), float(pts[j][1])])
        i = j
    # legs shorter than 0.3 m are not worth a turn: drop the way point when the leg past it is free
    k = 0
    full = [[float(p0[0]), float(p0[1])]] + out
    while k < len(full) - 2:
        a_, b_, c_ = np.array(full[k]), np.array(full[k + 1]), np.array(full[k + 2])
        if min(np.linalg.norm(b_ - a_), np.linalg.norm(c_ - b_)) < 0.30:
            n = max(2, int(np.linalg.norm(c_ - a_) / 0.025))
            q = a_ + (c_ - a_) * np.linspace(0.0, 1.0, n)[:, None]
            jj = np.clip(((q[:, 1] - lo[1]) / G).astype(int), 0, h - 1)
            ii = np.clip(((q[:, 0] - lo[0]) / G).astype(int), 0, w - 1)
            if not block[jj, ii].any():
                del full[k + 1]
                continue
        k += 1
    return full[1:]


HW_LOW, HW_UP, Z_SPLIT = 0.242, 0.27, 0.40     # half width of the body: the base (mesh: 0.484 m wide, front 0.227, rear 0.303
#   from the turning centre); above 0.4 m the hanging arms (model: forearm and hand surfaces reach 0.24 m; shoulders not modelled, +3 cm)


def lane(pb, m, span=math.radians(20.0), step=math.radians(0.25)):
    """a narrow place ahead: the straight line from the turning centre, within +-span of the present heading, that leaves
    the body's sides the most room over a drive of m metres. pb = lidar points NOW in the BASE frame (mrmap._scan), so
    no map and no odometry are involved. -> dict(theta (rad, + = left), clear (m, the smaller side), left, right,
    clear0 / left0 / right0 (the same without turning), width (free width at the narrowest place), tight ([x, y] of the
    nearest thing on each side in the base frame))."""
    from scipy.spatial import cKDTree
    q = pb[(pb[:, 2] > Z0) & (pb[:, 2] < Z1)]
    q = q[(np.hypot(q[:, 0], q[:, 1]) < m + 1.2) & (q[:, 0] > -0.6)]
    if len(q) > 3:
        q = q[cKDTree(q).query_ball_point(q, 0.05, return_length=True) >= 3]      # no lone stray points
    hw = np.where(q[:, 2] < Z_SPLIT, HW_LOW, HW_UP)
    out = []
    for th in np.arange(-span, span + 1e-9, step):
        c, s_ = math.cos(th), math.sin(th)
        al, lat = q[:, 0] * c + q[:, 1] * s_, -q[:, 0] * s_ + q[:, 1] * c
        k = (al > -0.31) & (al < m + 0.24)
        le = k & (lat >= 0); ri = k & (lat < 0)
        cl = float((lat[le] - hw[le]).min()) if le.any() else 9.0
        cr = float((-lat[ri] - hw[ri]).min()) if ri.any() else 9.0
        il = int(np.nonzero(le)[0][np.argmin(lat[le] - hw[le])]) if le.any() else -1
        ir = int(np.nonzero(ri)[0][np.argmin(-lat[ri] - hw[ri])]) if ri.any() else -1
        out.append((min(cl, cr), -abs(th), float(th), cl, cr, il, ir))
    z = min(out, key=lambda v: abs(v[2]))
    b = max(out)
    return {"theta": b[2], "clear": b[0], "left": b[3], "right": b[4], "clear0": z[0], "left0": z[3], "right0": z[4],
            "width": min(b[3], 9.0) + min(b[4], 9.0) + 2 * HW_LOW if max(b[3], b[4]) < 9.0 else None,
            "tight": [None if i < 0 else [float(q[i, 0]), float(q[i, 1]), float(q[i, 2])] for i in (b[5], b[6])]}


def leg_room(p0, p1, data_dir, extra=None):
    """the least distance to anything (map + what the lidar sees now + keep-out areas) along the straight leg p0 -> p1,
    leaving out the first 0.45 m (where the robot stands it may be close to things) -> metres from the body's middle line"""
    dist, lo = _grid(data_dir, extra)
    h, w = dist.shape
    a, b = np.asarray(p0[:2], float), np.asarray(p1[:2], float)
    n = max(2, int(np.linalg.norm(b - a) / 0.025))
    q = a + (b - a) * np.linspace(0.0, 1.0, n)[:, None]
    q = q[np.linalg.norm(q - a, axis=1) >= 0.45]
    if not len(q):
        return 0.0
    jj = np.clip(((q[:, 1] - lo[1]) / G).astype(int), 0, h - 1)
    ii = np.clip(((q[:, 0] - lo[0]) / G).astype(int), 0, w - 1)
    return float(dist[jj, ii].min())


def still_free(p0, wps, data_dir, extra=None, radius=R_BODY):
    """the way points planned before, seen from where the robot is now: True when every leg is still free"""
    dist, lo = _grid(data_dir, extra)
    h, w = dist.shape
    pts = [np.asarray(p0[:2], float)] + [np.asarray(q[:2], float) for q in wps]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(2, int(np.linalg.norm(b - a) / 0.025))
        q = a + (b - a) * np.linspace(0.0, 1.0, n)[:, None]
        jj = np.clip(((q[:, 1] - lo[1]) / G).astype(int), 0, h - 1)
        ii = np.clip(((q[:, 0] - lo[0]) / G).astype(int), 0, w - 1)
        d = dist[jj, ii]
        need = np.full(len(q), radius - 0.03)               # a little slack: the same path must not flip on 1-2 cm of noise
        need[np.linalg.norm(q - pts[0], axis=1) < 0.45] = 0.12
        need[np.linalg.norm(q - pts[-1], axis=1) < 0.40] = 0.25
        if (d < need).any():
            return False
    return True


if __name__ == "__main__":
    a = sys.argv[1:]
    dd = (os.environ.get("R1D_MR_HOME") or os.path.expanduser("~/mr")) + "/data" if len(a) < 6 else a[5]
    if a and a[0] == "plan":
        try:
            wp = plan([float(a[1]), float(a[2])], [float(a[3]), float(a[4])], dd)
            print("WAY", json.dumps([[round(v, 2) for v in p] for p in wp]))
        except RuntimeError as e:
            print("NO WAY:", e)
    else:
        print(__doc__)
