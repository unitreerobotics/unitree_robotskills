"""lidar_reg - floor fit and planar scan registration for Livox captures (livox_cap.py .npz). Needs numpy + scipy.

  floor(xyz)                  -> dict(n (3,) floor normal in the lidar frame pointing up, h lidar height over the floor m,
                                      R_lev 3x3 lidar -> levelled frame (z up, x = lidar x projected on the floor), rms, n_in)
  level(xyz, fl)              -> points in the levelled frame, origin ON THE FLOOR under the lidar
  scan2d(xyz, fl)             -> (N,2) wall/furniture points (0.25..2.1 m above the floor, 0.6..9 m away), 2 cm voxel
  register(A, B, init)        -> dict(yaw, t (2,), rms, n): rigid 2D motion with  p_A = R(yaw) p_B + t   for static points
                                 i.e. (yaw, t) = pose of the lidar at B expressed in the levelled lidar frame at A
CLI:  python lidar_reg.py floor CAP.npz
      python lidar_reg.py reg A.npz B.npz [yaw0 tx0 ty0]
"""
import json
import math
import sys

import numpy as np
from scipy.spatial import cKDTree


def load(f):
    d = np.load(f)
    v = d["xyz"].astype(np.float64)
    ok = (np.abs(v).sum(1) > 0) & (d["tag"] & 0x3F == 0 if "tag" in d else True)   # tag bits: 0 = high-confidence point
    if ok.sum() < 0.3 * len(v):
        ok = np.abs(v).sum(1) > 0
    return v[ok]


def floor(xyz, up_hint=(-0.49, 0.0, 0.87), iters=400, tol=0.012, seed=0):
    rng = np.random.default_rng(seed)
    up_hint = np.asarray(up_hint, float) / np.linalg.norm(up_hint)
    r = np.linalg.norm(xyz, axis=1)
    hgt = xyz @ up_hint                                   # height relative to the lidar along the hinted up
    cand = xyz[(r > 0.3) & (r < 4.0) & (hgt < -0.08) & (hgt > -0.6)]
    if len(cand) > 60000:
        cand = cand[rng.choice(len(cand), 60000, replace=False)]
    best = None
    for _ in range(iters):
        p = cand[rng.choice(len(cand), 3, replace=False)]
        n = np.cross(p[1] - p[0], p[2] - p[0])
        ln = np.linalg.norm(n)
        if ln < 1e-6:
            continue
        n /= ln
        if n @ up_hint < 0:
            n = -n
        if n @ up_hint < 0.97:
            continue
        d = -n @ p[0]
        m = np.abs(cand @ n + d) < tol
        if best is None or m.sum() > best[0]:
            best = (int(m.sum()), n, d, m)
    _, n, d, m = best
    for _ in range(3):                                    # least-squares refinement on the inliers
        P = cand[m]
        c = P.mean(0)
        _, _, vt = np.linalg.svd(P - c, full_matrices=False)
        n = vt[2] if vt[2] @ up_hint > 0 else -vt[2]
        d = -n @ c
        m = np.abs(cand @ n + d) < tol
    res = cand[m] @ n + d
    z = n
    x = np.array([1.0, 0, 0]) - (np.array([1.0, 0, 0]) @ z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.stack([x, y, z])                               # rows: levelled axes in lidar coordinates
    return {"n": n, "h": float(d), "R_lev": R, "rms": float(np.sqrt((res ** 2).mean())), "n_in": int(m.sum()),
            "pitch_deg": float(math.degrees(math.atan2(-n[0], n[2]))), "roll_deg": float(math.degrees(math.atan2(n[1], n[2])))}


def level(xyz, fl):
    p = xyz @ fl["R_lev"].T
    p[:, 2] += fl["h"]
    return p


def scan2d(xyz, fl, zmin=0.25, zmax=2.1, rmin=0.6, rmax=9.0, vox=0.02):
    p = level(xyz, fl)
    r = np.hypot(p[:, 0], p[:, 1])
    q = p[(p[:, 2] > zmin) & (p[:, 2] < zmax) & (r > rmin) & (r < rmax)][:, :2]
    key = np.floor(q / vox).astype(np.int64)
    _, idx, cnt = np.unique(key[:, 0] * 100003 + key[:, 1], return_index=True, return_counts=True)
    return q[idx[cnt >= 3]]                                # cells hit at least 3 times (drops stray points)


def _rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def _icp(A, B, yaw, t, tree, rounds=60, d0=0.30, d1=0.04):
    for k in range(rounds):
        dmax = d0 * (d1 / d0) ** (k / max(1, rounds - 1))
        Bt = B @ _rot(yaw).T + t
        dist, idx = tree.query(Bt, distance_upper_bound=dmax)
        m = np.isfinite(dist)
        if m.sum() < 50:
            return yaw, t, 9.9, int(m.sum())
        P, Q = B[m], A[idx[m]]
        pc, qc = P.mean(0), Q.mean(0)
        H = (P - pc).T @ (Q - qc)
        yaw = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        t = qc - _rot(yaw) @ pc
    Bt = B @ _rot(yaw).T + t
    dist, _ = tree.query(Bt, distance_upper_bound=d1)
    m = np.isfinite(dist)
    return yaw, t, float(np.sqrt((dist[m] ** 2).mean())) if m.any() else 9.9, int(m.sum())


def register(A, B, init=(0.0, 0.0, 0.0), search=True):
    tree = cKDTree(A)
    inits = [init]
    if search:
        inits += [(init[0] + dy, init[1], init[2]) for dy in (-0.15, 0.15, -0.4, 0.4)]
    best = None
    for y0, tx, ty in inits:
        yaw, t, rms, n = _icp(A, B, y0, np.array([tx, ty], float), tree)
        key = (-n, rms)
        if best is None or key < best[0]:
            best = (key, yaw, t, rms, n)
    _, yaw, t, rms, n = best
    return {"yaw": float(yaw), "t": [float(t[0]), float(t[1])], "rms": rms, "n": n, "nB": int(len(B)), "frac": n / max(1, len(B))}


if __name__ == "__main__":
    if sys.argv[1] == "floor":
        fl = floor(load(sys.argv[2]))
        print(json.dumps({k: (np.round(v, 5).tolist() if isinstance(v, np.ndarray) else v) for k, v in fl.items()}))
    elif sys.argv[1] == "reg":
        a, b = load(sys.argv[2]), load(sys.argv[3])
        fl = floor(a)
        init = tuple(float(v) for v in sys.argv[4:7]) if len(sys.argv) > 6 else (0.0, 0.0, 0.0)
        print(json.dumps(register(scan2d(a, fl), scan2d(b, fl), init)))
