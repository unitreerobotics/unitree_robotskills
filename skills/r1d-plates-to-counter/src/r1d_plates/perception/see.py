#!/usr/bin/env python3
"""r1see - head-camera perception for the R1 A7D plate-carrying demo (desk plates, desk plane, kitchen counter / sink).

Runs on the NX inside the s5 stack env:   source ~/r1d_s5/env.sh; unset R1D_ARM_LOWCMD
    python -m r1d_plates.perception.see --once            current view only, no motion -> JSON on stdout (+ overlay, + dashboard event)
    python -m r1d_plates.perception.see --scan            head scan via r1ctl: desk (current) -> sink side -> back; always releases
    python -m r1d_plates.perception.see --once --dump D   also save the raw frames (npz) for offline replay
    python -m r1d_plates.perception.see --replay D        offline: run on saved frames (no robot)

Only the HEAD ever moves (r1ctl `move(head=[pitch, yaw])`, <= 0.25 rad per step, slow). Nothing is sent by the backend:
it is opened in SHADOW mode (sent_count is checked and reported).

Frames / conventions (vendor_real_rgbd): depth on the RE-RECTIFIED left grid with that grid's K; obs colour is the
STREAMED left image, so it is remapped here with the adapter's own rectification map to sit on the depth grid.
T = camera->manip (OpenGL axes); manip = base_link shifted down by 2*(lift - 0.20); x forward, y left, z up.
Floor in manip = -0.155 - 2*(lift - 0.20); lift per stage = rt/height_state / 2000.

Plate geometry: the colour blob says WHICH plate and roughly WHERE; the metric outline comes from projecting the blob's
far/lateral silhouette (the rim there) onto the rim plane = fitted desk plane + nominal plate height, then a circle fit.
The near-side silhouette is the plate's lower bulge, not the rim, so it is not used for the fit (it would pull the
centre ~1 cm toward the robot). Stereo depth on 4 cm-wide blobs is too noisy for centres (it is reported as a check).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import signal
import threading
import time
import warnings
from pathlib import Path

import cv2
import numpy as np

from .. import paths

HOME = Path.home()
LIFT0, BASE_H = 0.20, 0.155
# user-measured plates (2026-11-10): rim diameter, height range [m]
PLATES = {"pink": {"r": 0.100, "h": 0.0275}, "blue": {"r": 0.100, "h": 0.0275}, "purple": {"r": 0.0975, "h": 0.025}}
DRAW = {"pink": (140, 120, 255), "blue": (255, 160, 60), "purple": (230, 90, 200)}
# chroma classes: hue angle (deg, atan2(b*, a*) relative to the desk white) and minimum chroma (Lab units, 8-bit scale)
HUE = {"pink": (-25.0, 75.0), "purple": (-63.0, -25.0), "blue": (-125.0, -63.0)}
C_MIN = 6.5
REFINE_EDGE = os.environ.get("R1SEE_REFINE", "0") == "1"   # sub-pixel outline refinement: off (offline: radii 2-4 mm smaller, no gain in stability)
DESK_H_RANGE = (0.60, 1.00)   # m above the floor where a desk top is searched
HEAD_P_LIM, HEAD_Y_LIM, HEAD_STEP = (-0.10, 0.55), (-0.60, 0.60), 0.25
# Stereo disparity bias of the head pair (re-rectified, SGBM 64), px. MEASURED 2026-11-11 on the desk scene, two
# independent ways: (a) the white desk top only comes out flat (no slope along x) with 2.2..3.2 px removed (raw depth
# makes it rise 8-10 cm per metre away from the robot), (b) the three plates' known rim diameters come out right
# with ~3.3 px removed (raw: radii 30 % small = everything 20 % too close). Raw depth also puts the desk at 0.87 m
# above the floor instead of ~0.75 m. Override: env R1SEE_DISP_BIAS or --disp-bias (0 = raw adapter depth).
DISP_BIAS_PX = 3.0
BASELINE_M = 0.0598
ARM_MARGIN_M = 0.015
ARM_CORE_ERODE_PX = 15     # colour is only excluded deep inside the arm mask
# The projected FK-sphere arm mask is OFF by default: measured 2026-11-11 with the arms in the raised 'ready' pose it
# overshoots the real arm silhouettes by 20-60 px (conservative cuRobo spheres + near-field extrinsic error) and hid
# two of the three plates. The backend's own depth self-mask stays active; plates are gated by chroma/shape/desk ROI.
# R1SEE_ARM_MASK=1 enables it (depth dropped under the mask, colour under its eroded core, outline-occlusion flags).
USE_ARM_MASK = os.environ.get("R1SEE_ARM_MASK", "0") == "1"
PLATE_ROI_DX = tuple(float(v) for v in os.environ.get("R1SEE_PLATE_ZONE", "-0.05,0.55").split(","))
EDGE_MAX_SLOPE = float(os.environ.get("R1SEE_EDGE_MAX_SLOPE", "0.35"))   # desk edge within ~19 deg of square-on
# ^ plate centre x relative to the desk front edge (when the edge is known): the demo plates sit near the front edge
#   (centres 0.10-0.27 m behind it); a purple box 0.73 m back on the same desk was taken for the purple plate
LOCAL_TOP = os.environ.get("R1SEE_LOCAL_TOP", "0") == "1"   # offline 2026-11-11: no stability gain -> off
ADAPTIVE_MASK = os.environ.get("R1SEE_ADAPTIVE", "0") == "1"   # offline: worse (false purple, radii +10 mm) -> off
PRIOR_PATH = Path(paths.R1SEE_DIR) / "desk_prior.json"
# Desk top height above the floor used for the plates' rim planes. 0.765 m = MEASURED by the main session
# (2026-11-11 touch probe: no contact down to tip z 0.480 at lift h 552 -> the raw-stereo 0.88 is refuted; agrees
# with this module's bias-corrected 0.72-0.76). env R1SEE_DESK_H: a number, or "auto" (per-look measurement + prior).
DESK_H_DEFAULT = "0.765"
PRIOR_KEEP, PRIOR_MAX_AGE_S, PRIOR_GATE_M = 9, 12 * 3600, 0.04   # rim plane from the desk height around each plate
CENTER_MODE = os.environ.get("R1SEE_CENTER", "known_r")   # known_r | free
MIN_ARC_DEG = 120.0            # far/lateral rim arc needed for a plate
MIN_ARC_PARTIAL_DEG = 80.0     # ... when part of the outline is visibly occluded (centre from the known radius)
DARK_FRAC = 0.45               # outline neighbour darker than this x desk luminance = occluder (gripper, cable)       # arm self-mask sphere inflation (FK + extrinsic error)


def disp_bias_default():
    try:
        return float(os.environ.get("R1SEE_DISP_BIAS", DISP_BIAS_PX))
    except ValueError:
        return DISP_BIAS_PX


# ------------------------------------------------------------------------------------------------ geometry helpers
def _tcv(T):
    return np.asarray(T, float) @ np.diag([1.0, -1.0, -1.0, 1.0])


def cloud(depth, K, T):
    """HxWx3 manip-frame points (NaN where the depth is invalid)."""
    d = np.asarray(depth, np.float64)
    d = np.where(np.isfinite(d) & (d > 0.15) & (d < 4.0), d, np.nan)
    H, W = d.shape
    vv, uu = np.mgrid[0:H, 0:W]
    x, y = (uu - K[0, 2]) / K[0, 0] * d, (vv - K[1, 2]) / K[1, 1] * d
    Tc = _tcv(T)
    return x[..., None] * Tc[:3, 0] + y[..., None] * Tc[:3, 1] + d[..., None] * Tc[:3, 2] + Tc[:3, 3]


def rays(u, v, K, T):
    Tc = _tcv(T)
    dc = np.stack([(np.asarray(u, float) - K[0, 2]) / K[0, 0], (np.asarray(v, float) - K[1, 2]) / K[1, 1],
                   np.ones(np.shape(u))], -1)
    return Tc[:3, 3], dc @ Tc[:3, :3].T


def ray_plane(u, v, K, T, cf, h=0.0):
    """Pixel rays -> points on z = cf0 + cf1 x + cf2 y + h (manip). Returns Nx3 (NaN when parallel / behind)."""
    o, d = rays(u, v, K, T)
    c0, c1, c2 = cf
    den = d[..., 2] - c1 * d[..., 0] - c2 * d[..., 1]
    t = (c0 + h + c1 * o[0] + c2 * o[1] - o[2]) / np.where(np.abs(den) > 1e-9, den, np.nan)
    p = o + t[..., None] * d
    p[t <= 0] = np.nan
    return p


def project(P, K, T):
    """manip points Nx3 -> pixels Nx2 (u, v), NaN behind the camera."""
    Tc = np.linalg.inv(_tcv(T))
    X = np.asarray(P, float) @ Tc[:3, :3].T + Tc[:3, 3]
    z = np.where(X[:, 2] > 0.02, X[:, 2], np.nan)
    return np.stack([K[0, 0] * X[:, 0] / z + K[0, 2], K[1, 1] * X[:, 1] / z + K[1, 2]], 1)


def fit_plane_ransac(P, thr=0.006, iters=300, max_tilt_deg=12.0, seed=0):
    """z = c0 + c1 x + c2 y. RANSAC + least-squares refit. Returns (cf, inlier mask) or (None, None)."""
    if len(P) < 50:
        return None, None
    rng = np.random.default_rng(seed)
    best, bestn = None, 0
    tmax = math.tan(math.radians(max_tilt_deg))
    for _ in range(iters):
        s = P[rng.choice(len(P), 3, replace=False)]
        A = np.c_[np.ones(3), s[:, 0], s[:, 1]]
        try:
            cf = np.linalg.solve(A, s[:, 2])
        except np.linalg.LinAlgError:
            continue
        if math.hypot(cf[1], cf[2]) > tmax:
            continue
        n = int((np.abs(P[:, 2] - (cf[0] + cf[1] * P[:, 0] + cf[2] * P[:, 1])) < thr).sum())
        if n > bestn:
            best, bestn = cf, n
    if best is None:
        return None, None
    for _ in range(2):
        inl = np.abs(P[:, 2] - (best[0] + best[1] * P[:, 0] + best[2] * P[:, 1])) < thr
        A = np.c_[np.ones(inl.sum()), P[inl, 0], P[inl, 1]]
        best = np.linalg.lstsq(A, P[inl, 2], rcond=None)[0]
    inl = np.abs(P[:, 2] - (best[0] + best[1] * P[:, 0] + best[2] * P[:, 1])) < thr
    return best, inl


def fit_circle(xy, w=None):
    """Algebraic (Kasa) circle fit, optionally weighted. Returns (cx, cy, r)."""
    x, y = xy[:, 0], xy[:, 1]
    w = np.ones(len(x)) if w is None else np.asarray(w, float)
    A = np.c_[x, y, np.ones(len(x))] * w[:, None]
    b = (x * x + y * y) * w
    s = np.linalg.lstsq(A, b, rcond=None)[0]
    cx, cy = s[0] / 2, s[1] / 2
    return cx, cy, math.sqrt(max(s[2] + cx * cx + cy * cy, 0.0))


def fit_circle_robust(xy, iters=200, thr=0.006, seed=0):
    """RANSAC (3-point) + Kasa refit with Geometric (Gauss-Newton) polish. Returns (cx, cy, r, inliers) or None."""
    n = len(xy)
    if n < 8:
        return None
    rng = np.random.default_rng(seed)
    best, bestn = None, 0
    for _ in range(iters):
        try:
            c = fit_circle(xy[rng.choice(n, 3, replace=False)])
        except np.linalg.LinAlgError:
            continue
        if not (0.05 < c[2] < 0.20):
            continue
        k = int((np.abs(np.hypot(xy[:, 0] - c[0], xy[:, 1] - c[1]) - c[2]) < thr).sum())
        if k > bestn:
            best, bestn = c, k
    if best is None:
        return None
    inl = np.abs(np.hypot(xy[:, 0] - best[0], xy[:, 1] - best[1]) - best[2]) < thr
    cx, cy, r = fit_circle(xy[inl])
    for _ in range(10):                                  # geometric least squares on the inliers
        dx, dy = xy[inl, 0] - cx, xy[inl, 1] - cy
        rho = np.hypot(dx, dy) + 1e-12
        J = np.c_[-dx / rho, -dy / rho, -np.ones(len(rho))]
        res = rho - r
        step = np.linalg.lstsq(J, -res, rcond=None)[0]
        cx, cy, r = cx + step[0], cy + step[1], r + step[2]
        if np.abs(step).max() < 1e-6:
            break
    inl = np.abs(np.hypot(xy[:, 0] - cx, xy[:, 1] - cy) - r) < thr
    return cx, cy, r, inl


def _fib_sphere(n=160):
    i = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * i / n)
    th = np.pi * (1 + 5 ** 0.5) * i
    return np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]


_UNIT = _fib_sphere()


def sphere_mask(S, shape, K, T, zmin=0.03):
    """(N,4) manip spheres [x, y, z, r] -> HxW bool mask: convex hull of each sphere's projected surface samples
    (only the part in front of the camera, so spheres straddling the image plane give their true image region)."""
    H, W = shape[:2]
    m = np.zeros((H, W), np.uint8)
    Ti = np.linalg.inv(_tcv(T))
    for x, y, z, r in np.asarray(S, float).reshape(-1, 4):
        X = (np.array([x, y, z]) + r * _UNIT) @ Ti[:3, :3].T + Ti[:3, 3]
        X = X[X[:, 2] > zmin]
        if len(X) < 3:
            continue
        uv = np.c_[K[0, 0] * X[:, 0] / X[:, 2] + K[0, 2], K[1, 1] * X[:, 1] / X[:, 2] + K[1, 2]]
        uv = np.clip(uv, -4 * W, 5 * W)
        if (uv[:, 0].max() < 0) or (uv[:, 0].min() >= W) or (uv[:, 1].max() < 0) or (uv[:, 1].min() >= H):
            continue
        cv2.fillConvexPoly(m, cv2.convexHull(np.round(uv).astype(np.int32)), 1)
    return m.astype(bool)


def fit_circle_known_r(xy, R, c0, iters=30, w_in=0.08):
    """Centre of a circle of KNOWN radius R through the outline points xy, one-sided: residual e = |p - c| - R,
    points outside (e > 0) weigh 1, points inside (e < 0, occluder edges) weigh w_in (Huber-like IRLS)."""
    if len(xy) < 6:
        return None
    c = np.array(c0, float)
    for _ in range(iters):
        d = xy - c
        rho = np.hypot(d[:, 0], d[:, 1]) + 1e-9
        e = rho - R
        w = np.where(e > 0, 1.0, w_in)
        w = w / np.maximum(1.0, np.abs(e) / 0.01)          # Huber beyond 1 cm
        J = -d / rho[:, None]
        A = (J * w[:, None]).T @ J
        g = (J * w[:, None]).T @ e
        try:
            step = -np.linalg.solve(A + 1e-9 * np.eye(2), g)
        except np.linalg.LinAlgError:
            return None
        c = c + np.clip(step, -0.02, 0.02)
        if np.abs(step).max() < 1e-5:
            break
    return float(c[0]), float(c[1])


def _fixed_desk_h():
    v = os.environ.get("R1SEE_DESK_H", DESK_H_DEFAULT).strip().lower()
    if v in ("", "auto", "none"):
        return None
    try:
        return float(v)
    except ValueError:
        return None


def _r(x, n=4):
    return None if x is None else (round(float(x), n) if np.isscalar(x) else [round(float(v), n) for v in x])


# ------------------------------------------------------------------------------------------------ frames
class Frame:
    """One (or a temporal-median of a few) head RGB-D observation(s) on the re-rectified left grid."""

    def __init__(self, color_bgr, depth, K, T, head=(None, None), lift_m=0.300, stamp=None, n=1, lift_src="?",
                 disp_bias=None, baseline_m=BASELINE_M, arm_mask=None):
        """depth = the adapter's depth (raw, as observe() returns it); the disparity-bias correction is applied here.
        arm_mask: HxW bool, pixels covered by the robot's own arms (FK spheres projected; depth there is dropped)."""
        self.color = color_bgr
        self.arm_mask = np.zeros(np.shape(depth)[:2], bool) if arm_mask is None else np.asarray(arm_mask, bool)
        self.depth_raw = np.asarray(depth, np.float32)
        self.K, self.T = np.asarray(K, float), np.asarray(T, float)
        self.head, self.lift_m, self.stamp, self.n, self.lift_src = head, float(lift_m), stamp, n, lift_src
        self.floor_z = -BASE_H - 2.0 * (self.lift_m - LIFT0)
        self.baseline_m = float(baseline_m)
        self.set_disp_bias(disp_bias_default() if disp_bias is None else disp_bias)

    def set_disp_bias(self, px):
        """depth' = fx b / (fx b / depth - px): removes a constant disparity offset (px > 0: SGBM disparity too large)."""
        self.disp_bias = float(px)
        fb = self.K[0, 0] * self.baseline_m
        with np.errstate(all="ignore"):
            disp = fb / self.depth_raw.astype(np.float64) - self.disp_bias
            d = np.where(np.isfinite(disp) & (disp > 0.5), fb / disp, np.nan)
        d[self.arm_mask] = np.nan
        self.depth = d.astype(np.float32)
        self._P = None

    @property
    def P(self):
        if self._P is None:
            self._P = cloud(self.depth, self.K, self.T)
        return self._P

    def save(self, path):
        np.savez_compressed(path, color_bgr=self.color, depth=self.depth_raw, K=self.K, T=self.T,
                            head=np.array([np.nan if v is None else v for v in self.head], float),
                            lift_m=self.lift_m, stamp=np.nan if self.stamp is None else self.stamp, n=self.n,
                            arm_mask=self.arm_mask,
                            arm_spheres=np.zeros((0, 4)) if getattr(self, "arm_spheres", None) is None else self.arm_spheres)

    @classmethod
    def load(cls, path, rectifier=None):
        d = np.load(path)
        if "color_bgr" in d.files:
            col = d["color_bgr"]
            head = tuple(float(v) for v in d["head"])
            lift = float(d["lift_m"])
            am = d["arm_mask"] if "arm_mask" in d.files else None
            if "arm_spheres" in d.files and len(d["arm_spheres"]) and USE_ARM_MASK:
                am = sphere_mask(d["arm_spheres"], d["depth"].shape, d["K"], d["T"])     # recompute (current mask code)
            elif not USE_ARM_MASK:
                am = None
        else:                                             # dev captures: obs colour (RGB, streamed grid)
            col = d["color"][..., ::-1].copy()
            if rectifier is not None:
                col = cv2.remap(col, rectifier.m1[0], rectifier.m1[1], cv2.INTER_LINEAR)
            head = (float(d["hp"]), float(d["hy"]))
            lift = float(d["height"]) / 2000.0 if np.isfinite(d["height"]) else 0.300
            am = None
        return cls(col, d["depth"], d["K"], d["T"], head, lift, n=int(d["n"]) if "n" in d.files else 1, lift_src="file",
                   arm_mask=am)


def _ctl_state(ctl):
    try:
        return ctl.state() if ctl is not None else None
    except Exception:  # noqa: BLE001
        return None


class BackendSource:
    """Head RGB-D from an EXISTING RealR1DBackend (the mission's own `be`: be.observe(), be.q(), be.P, be.tx).
    Owns nothing; close() is a no-op. Perceiver(be) wraps the backend in this automatically."""

    def __init__(self, be):
        self.be, self.P, self.tx, self.cams = be, be.P, be.tx, []
        self.rect = getattr(getattr(be, "rgbd_adapter", None), "rectifier", None)

    def lift_m(self, ctl=None):
        st = _ctl_state(ctl)
        if st and st.get("height"):
            return float(st["height"]) / 2000.0, "r1ctl height_state"
        try:
            m = self.tx.latest(self.P.value("topic.height_state"))
            if m is not None:
                h = m.payload.get("height") if isinstance(m.payload, dict) else None
                if h:
                    return float(h) / 2000.0, "rt/height_state"
        except Exception:  # noqa: BLE001
            pass
        if os.environ.get("R1SEE_LIFT_M"):
            return float(os.environ["R1SEE_LIFT_M"]), "env R1SEE_LIFT_M"
        try:
            return float(self.P.value("lift.operating_m")), "profile lift.operating_m"
        except Exception:  # noqa: BLE001
            return 0.300, "DEFAULT 0.300 (no height source)"

    def grab(self, n=5, ctl=None, gap=0.10):
        """n observations at a still head -> temporal median depth (NaN-aware), last colour, rectified to the depth grid."""
        deps, last, heads, cols = [], None, [], []
        for _ in range(n):
            obs = self.be.observe(keep=False)
            c = obs["vision"]["cam_head"]
            deps.append(np.asarray(c["depth"], np.float32))
            cols.append(np.asarray(c["color"]))
            heads.append((self.be.q("head_pitch_joint"), self.be.q("head_yaw_joint")))
            last = c
            time.sleep(gap)
        hp = np.array(heads)
        if np.ptp(hp, 0).max() > 0.01:
            raise RuntimeError(f"head moved during the grab: {hp.round(3).tolist()}")
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            D = np.nanmedian(np.stack(deps), 0) if n > 1 else deps[0]
        # per-pixel temporal median of the colour too (H.264 chroma noise moves the plate outlines by 1-2 px per frame)
        col = np.ascontiguousarray((np.median(np.stack(cols), 0) if n > 1 else cols[0]).astype(np.uint8)[..., ::-1])
        K = np.asarray(last["intrinsic_matrix"], float)
        if self.rect is not None and tuple(col.shape[1::-1]) == self.rect.size and np.allclose(K, self.rect.K_rect, atol=0.5):
            col = cv2.remap(col, self.rect.m1[0], self.rect.m1[1], cv2.INTER_LINEAR)
        lift, src = self.lift_m(ctl)
        S = self.arm_spheres()
        am = None if (S is None or not USE_ARM_MASK) else sphere_mask(S, D.shape, K, last["extrinsic_matrix"])
        fr = Frame(col, D, K, last["extrinsic_matrix"], tuple(float(v) for v in hp.mean(0)), lift, last.get("stamp"),
                   n=n, lift_src=src, arm_mask=am)
        fr.arm_spheres = S
        return fr

    def arm_spheres(self, margin=ARM_MARGIN_M):
        """Pixels covered by the robot's own arms: the s5 self-mask's FK collision spheres at the MEASURED arm joints,
        inflated by `margin`, projected as discs. Depth-free (the head depth is biased, so a 3D sphere test misses
        the near arm surfaces). None if the self-mask module / FK is unavailable."""
        try:
            from ea.r1d import site_selfmask as SM  # noqa: PLC0415
            names = [f"{s}_{a}_joint" for s in ("left", "right") for a in ("shoulder_pitch", "shoulder_roll",
                     "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]
            q = {"waist_yaw_joint": self.be.q("waist_yaw_joint")}
            for nm in names:
                q[nm] = self.be.q(nm)
            S = SM.arm_spheres(q, margin)
        except Exception as e:  # noqa: BLE001
            print(f"WARNING arm mask unavailable: {type(e).__name__}: {e}", file=sys.stderr)
            return None
        return S

    @property
    def sent(self):
        return int(getattr(self.tx, "sent_count", 0))

    def close(self):
        pass


class Source(BackendSource):
    """Stand-alone: own SDK2Transport + RTP 5002/5003 receivers + a SHADOW RealR1DBackend (never sends)."""

    def __init__(self, iface="eth10"):
        from ea.hal.r1_hw.profile import load_profile
        from ea.hal.r1_hw.sensors import RTPCamera
        from ea.hal.r1_hw.transport import SDK2Transport
        from ea.r1d.backend import RealR1DBackend
        P = load_profile()
        tx = SDK2Transport(iface, domain_id=0, profile=P)
        self._RTPCamera, self._ports = RTPCamera, P.value("camera.head_rtp")
        be = RealR1DBackend(tx, mode="SHADOW", profile=P, threaded=False, recorder=None, collision_detector=False)
        super().__init__(be)
        self._start_cams()

    def _start_cams(self, wait=8.0):
        t_start, t_clk = time.time(), self.be.clock()
        self.cams = [self._RTPCamera(self.tx, "cam/head_left", self._ports["left_port"]).start(),
                     self._RTPCamera(self.tx, "cam/head_right", self._ports["right_port"]).start()]
        while time.time() - t_start < wait:
            L = self.tx.latest("cam/head_left")
            if L is not None and L.t_recv > t_clk:
                break
            time.sleep(0.1)
        time.sleep(0.5)

    def reconnect(self):
        """Restart both RTP receivers (gst children); returns when a fresh left frame arrived (or after 8 s)."""
        for c in self.cams:
            try:
                c.stop()
            except Exception:  # noqa: BLE001
                pass
        time.sleep(0.3)
        self._start_cams()

    def freshness(self):
        """Age (s, wall clock) of the newest left / right frames and the receivers' gst errors."""
        now = self.be.clock()                     # t_recv is on the transport clock (not wall time)
        L, R = self.tx.latest("cam/head_left"), self.tx.latest("cam/head_right")
        return {"left_age_s": None if L is None else round(now - L.t_recv, 3),
                "right_age_s": None if R is None else round(now - R.t_recv, 3),
                "left_seq": getattr(self.cams[0], "seq", None) if self.cams else None,
                "gst_errors": [c.error for c in self.cams if getattr(c, "error", None)]}

    def close(self):
        for c in self.cams:
            try:
                c.stop()
            except Exception:  # noqa: BLE001
                pass
        try:
            self.tx.close()
        except Exception:  # noqa: BLE001
            pass


class DeskPrior:
    """Running median of the measured desk height ABOVE THE FLOOR per head pose (pitch, yaw rounded to 0.1 rad).
    Why: per look, head stereo puts the desk height 1-2 cm off at random (fx*b = 9.5 px m: 0.1-0.2 px of disparity
    noise at ~1 m), and the rim plane height moves a plate centre ~1.5x that along the view. The floor is flat, so the
    height above the floor of the same desk is a constant; the pose key keeps the pose-dependent extrinsic error
    (measured: 0.756 m at head pitch 0.44 vs 0.73 m at pitch 0.02) out of the median. A measurement more than
    PRIOR_GATE_M from the median is used alone (other surface / robot moved) but still recorded, so the median follows
    a real change after ~PRIOR_KEEP/2 looks. Persisted in ~/r1see/desk_prior.json (delete it to reset)."""

    def __init__(self, path=PRIOR_PATH):
        self.path, self.d = (Path(path) if path else None), {}
        try:
            if self.path and self.path.exists():
                self.d = json.loads(self.path.read_text())
        except Exception:  # noqa: BLE001
            self.d = {}

    @staticmethod
    def key(head):
        return f"{float(head[0]):+.1f},{float(head[1]):+.1f}"

    def samples(self, head):
        now = time.time()
        return [h for t, h in self.d.get(self.key(head), []) if now - t < PRIOR_MAX_AGE_S]

    def add(self, head, h):
        k = self.key(head)
        self.d[k] = (self.d.get(k, []) + [[time.time(), float(h)]])[-PRIOR_KEEP:]
        if self.path:
            try:
                tmp = self.path.with_suffix(".tmp")
                tmp.write_text(json.dumps(self.d))
                os.replace(tmp, self.path)
            except Exception:  # noqa: BLE001
                pass


# ------------------------------------------------------------------------------------------------ perception
class Perceiver:
    """Perceiver(be): `be` = a RealR1DBackend (mission's own; wrapped in BackendSource), a Source, or None (offline:
    feed frames with use()). plates() / desk() / counter() work on the latest frame (grabbed on demand; grab() again
    after the head / robot moved)."""

    def __init__(self, src=None, frames=5, log=None, prior=PRIOR_PATH):
        """prior: path of the desk-height prior file, None = in-memory only, False = no prior."""
        if src is not None and hasattr(src, "observe") and not hasattr(src, "grab"):
            src = BackendSource(src)
        self.src, self.frames, self.f = src, frames, None
        self.prior = None if prior is False else DeskPrior(prior)
        self._prior_seen = set()
        self.log = log or (lambda *a: print(*a, file=sys.stderr, flush=True))
        self._desk = None

    # -- frames
    def grab(self, ctl=None):
        self.f = self.src.grab(self.frames, ctl=ctl)
        self._desk = None
        return self.f

    def use(self, frame):
        self.f, self._desk = frame, None
        return frame

    def _frame(self):
        if self.f is None:
            self.grab()
        return self.f

    # -- horizontal levels
    @staticmethod
    def _levels(z, lo, hi, min_pts):
        h, e = np.histogram(z, bins=np.arange(lo, hi, 0.005))
        pk = [i for i in range(1, len(h) - 1) if h[i] >= h[i - 1] and h[i] >= h[i + 1] and h[i] >= min_pts]
        return [((e[i] + e[i + 1]) / 2, int(h[i - 1:i + 2].sum())) for i in pk]

    def desk(self, frame=None, y_ahead=0.30, z_hint=None):
        """Desk top straight ahead. Level = the most populated horizontal level (5 mm bins, smoothed) of the white
        (low-chroma) points with |y| < y_ahead, x < 1.3 m, 0.60..1.00 m above the floor (the kitchen counter at y < -0.2
        is higher; people / monitors behind are sparse), or the level nearest `z_hint`; refined by the median of the
        points within 12 mm. The top is modelled HORIZONTAL (z = const in manip): head stereo on the textureless white top is
        flattened (near rows read up to 5 cm low), so a free-tilt fit follows the depth error, not the desk; the fitted
        tilt is still reported. Front edge: per image column the last top pixel before the depth drops > 8 cm below the
        top (desk face / floor), intersected with the top plane -> robust line x = edge_x + tan(edge_yaw) y."""
        f = frame or self._frame()
        if frame is None and self._desk is not None:
            return self._desk
        P = f.P
        ok = np.isfinite(P).all(-1)
        lab = cv2.cvtColor(f.color, cv2.COLOR_BGR2LAB).astype(np.float32)
        Lc, ac, bc = lab[..., 0], lab[..., 1] - 128.0, lab[..., 2] - 128.0
        lo, hi = f.floor_z + DESK_H_RANGE[0], f.floor_z + DESK_H_RANGE[1]
        sel = ok & (P[..., 0] > 0.2) & (P[..., 0] < 1.3) & (np.abs(P[..., 1]) < y_ahead) & (P[..., 2] > lo) & (P[..., 2] < hi)
        if sel.sum() < 300:
            return {"found": False, "why": f"only {int(sel.sum())} points ahead at desk heights"}
        whiteish = (Lc > 70) & (np.hypot(ac - np.median(ac[sel]), bc - np.median(bc[sel])) < 10)
        if (sel & whiteish).sum() >= 400:
            sel = sel & whiteish
        z = P[sel][:, 2]
        h, e = np.histogram(z, bins=np.arange(lo, hi, 0.005))
        # counts in a 6 cm window: the desk top is a BROAD level in head stereo (residual pose-dependent tilt, 4-10 cm
        # spread), a box / counter edge in view is a sharp one - a narrow window let the sharp one win
        hs = np.convolve(h, np.ones(12), "same")
        pk = [i for i in range(1, len(hs) - 1) if hs[i] >= hs[i - 1] and hs[i] >= hs[i + 1] and hs[i] >= 150]
        if not pk:
            return {"found": False, "why": "no horizontal level ahead"}
        if z_hint is not None and any(abs((e[i] + e[i + 1]) / 2 - z_hint) < 0.05 for i in pk):
            i0 = min(pk, key=lambda i: abs((e[i] + e[i + 1]) / 2 - z_hint))      # the level seen in an earlier look
        else:                                       # most populated level (background clutter is higher, but sparser)
            i0 = max(pk, key=lambda i: hs[i])
        z0 = (e[i0] + e[i0 + 1]) / 2
        for w in (0.03, 0.02, 0.02):
            zz = z[np.abs(z - z0) < w]
            z0 = float(np.median(zz))
        Q = P[sel][np.abs(z - z0) < 0.02]
        tilt_cf, _ = fit_plane_ransac(Q, thr=0.006, max_tilt_deg=10) if len(Q) > 100 else (None, None)
        cf = np.array([z0, 0.0, 0.0])
        resid = np.where(ok, P[..., 2] - z0, np.nan)
        top_mask = ok & (np.abs(np.nan_to_num(resid, nan=9)) < 0.015) & (P[..., 0] > 0.2) & (np.abs(P[..., 1]) < 0.8)
        spread = float(np.percentile(zz, 90) - np.percentile(zz, 10))
        edge = self._edge_from_columns(f, cf, resid)
        out = {"found": True, "plane": [float(v) for v in cf], "z": z0, "height_above_floor_m": z0 - f.floor_z,
               "fit_tilt_deg": None if tilt_cf is None else math.degrees(math.atan(math.hypot(tilt_cf[1], tilt_cf[2]))),
               "n_level_pts": int(len(zz)), "spread_10_90_mm": 1000 * spread, "floor_z": f.floor_z, "lift_m": f.lift_m,
               "lift_src": f.lift_src, **(edge or {"edge_x": None, "edge_yaw": None}), "_top_mask": top_mask}
        try:                                    # the stack's own edge finder, as a cross-check (optional)
            sys.path.insert(0, os.environ.get("R1D_HEX_TREE", str(HOME / "r1d_s5/hexashell")))
            from isaac import tc_nav as N  # noqa: PLC0415
            obs = {"vision": {"cam_head": {"depth": f.depth, "intrinsic_matrix": f.K, "extrinsic_matrix": f.T}}}
            tf = N.table_front(obs, floor_z=f.floor_z)
            if tf:
                out["tc_nav"] = {"z": tf.get("z"), "edge_x": tf.get("edge_x"), "edge_yaw": tf.get("edge_yaw"),
                                 "n_valid_bins": tf.get("n_valid_bins")}
        except Exception as e:  # noqa: BLE001
            out["tc_nav"] = f"unavailable: {type(e).__name__}"
        if frame is None:
            self._desk = out
        return out

    @staticmethod
    def _edge_from_columns(f, cf, resid, y_max=0.6, drop=0.08, band=0.05, gap=24):
        """Per image column (every 3rd): the NEAREST (lowest in the image) top pixel within `band` of the top below
        which, within `gap` rows, the depth falls > `drop` below the top (>= 3 valid samples) with no top pixel
        in between. The white desk front face / textureless rim has NO stereo depth for a few rows, so the old
        "next 8 rows" window missed the real near edge (2026-11-11: it returned a far seam at 0.86 m instead)."""
        H, W = resid.shape
        us = np.arange(4, W - 4, 3)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            cols3 = np.nanmedian(np.stack([resid[:, u - 1:u + 2] for u in us], 0), 2)     # (ncols, H)
        fin = np.isfinite(cols3)
        c0 = np.nan_to_num(cols3, nan=9.0)
        is_top = fin & (np.abs(c0) < band)
        is_low = fin & (c0 < -drop)
        # counts in the next `gap` rows (rows r+1 .. r+gap) via cumulative sums
        def nxt(m):
            cs = np.concatenate([np.zeros((m.shape[0], 1)), np.cumsum(m, 1)], 1)       # cs[:, k] = sum m[:, :k]
            r = np.arange(H)
            hi = np.minimum(r + 1 + gap, H)
            return cs[:, hi] - cs[:, r + 1]
        hit = is_top & (nxt(is_low) >= 3) & (nxt(is_top) <= 1)
        hit[:, :H // 5] = False
        hit[:, H - 10:] = False
        am = getattr(f, "arm_mask", None)
        if am is not None and am.shape == (H, W):          # own arms / grippers in front of the desk fake edges too
            amc = np.stack([am[:, u] for u in us], 0)
            hit &= ~amc & (nxt(amc) == 0)
        # the rows just above a real edge are DESK: same lightness / low chroma as the desk top. The black grippers
        # (not fully in the FK arm mask) and coloured plates at desk height fake edges otherwise (2026-11-11: the line
        # ran gripper to gripper, 0.394 m / +12 deg instead of 0.456 m / 0 deg).
        lab = cv2.cvtColor(f.color, cv2.COLOR_BGR2LAB).astype(np.float32)
        Lf, Cf = lab[..., 0], np.hypot(lab[..., 1] - 128.0, lab[..., 2] - 128.0)
        topm = np.isfinite(resid) & (np.abs(np.nan_to_num(resid, nan=9.0)) < 0.015)
        if topm.sum() > 300:
            Ld, Cd = float(np.median(Lf[topm])), float(np.median(Cf[topm]))
            Lc = np.stack([Lf[:, u - 1:u + 2].mean(1) for u in us], 0)                # (ncols, H)
            Cc = np.stack([Cf[:, u - 1:u + 2].mean(1) for u in us], 0)
            def above(m, k=5):                                                          # mean of rows r-k+1..r
                cs = np.concatenate([np.zeros((m.shape[0], 1)), np.cumsum(m, 1)], 1)
                r = np.arange(H)
                return (cs[:, r + 1] - cs[:, np.maximum(r + 1 - k, 0)]) / np.minimum(r + 1, k)
            hit &= (np.abs(above(Lc) - Ld) < 0.3 * Ld) & (above(Cc) < Cd + 10.0)
        has = hit.any(1)
        vs = (H - 1) - np.argmax(hit[:, ::-1], 1)          # LAST such row per column = nearest the robot
        pts = []
        if has.any():
            P = ray_plane(us[has].astype(float), vs[has] + 0.5, f.K, f.T, cf, 0.0)
            ok = np.isfinite(P).all(1) & (np.abs(P[:, 1]) < y_max) & (P[:, 0] > 0.2) & (P[:, 0] < 1.6)
            pts = list(P[ok, :2])
        if len(pts) < 8:
            return None
        pts = np.array(pts)
        ex, ey = pts[:, 0], pts[:, 1]
        best, bestn = None, 0
        rng = np.random.default_rng(0)
        for _ in range(300):
            i, j = rng.choice(len(ex), 2, replace=False)
            if abs(ey[i] - ey[j]) < 0.05:
                continue
            k = (ex[i] - ex[j]) / (ey[i] - ey[j])
            if abs(k) > EDGE_MAX_SLOPE:
                continue
            x0 = ex[i] - k * ey[i]
            n = int((np.abs(ex - (x0 + k * ey)) < 0.012).sum())
            if n > bestn:
                best, bestn = (k, x0), n
        if best is None:
            return None
        keep = np.abs(ex - (best[1] + best[0] * ey)) < 0.012
        k, x0 = np.polyfit(ey[keep], ex[keep], 1)
        return {"edge_x": float(x0), "edge_yaw": float(math.atan(k)), "edge_pts": int(keep.sum()), "edge_cols": int(len(ex)),
                "y_span": [float(ey[keep].min()), float(ey[keep].max())],
                "edge_rms_mm": round(1000 * float(np.std(ex[keep] - (x0 + k * ey[keep]))), 1)}

    # -- colour
    @staticmethod
    def chroma(color_bgr, white_mask=None):
        lab = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        L, a, b = lab[..., 0], lab[..., 1] - 128.0, lab[..., 2] - 128.0
        if white_mask is not None and white_mask.sum() > 500:
            m = white_mask & (L > 60)
        else:
            m = (L > 90) & (np.hypot(a, b) < 12)
        a0, b0 = (float(np.median(a[m])), float(np.median(b[m]))) if m.sum() > 100 else (0.0, 0.0)
        a = cv2.GaussianBlur(a - a0, (0, 0), 1.5)
        b = cv2.GaussianBlur(b - b0, (0, 0), 1.5)
        return L, a, b, (a0, b0)

    def plates(self, frame=None, desk=None):
        """Coloured plates on the desk -> list of dicts (manip frame, metres), best first per colour."""
        f = frame or self._frame()
        dk = desk or self.desk(f)
        if not dk.get("found"):
            hf = _fixed_desk_h()
            if hf is None:
                return []
            P = f.P
            zt = f.floor_z + hf
            okp = np.isfinite(P).all(-1)
            dk.update(found=True, synthetic_top=True, plane=[zt, 0.0, 0.0], z=zt, height_above_floor_m=hf,
                      edge_x=None, edge_yaw=None, why=f"desk level not measured; fixed height {hf} m used",
                      _top_mask=okp & (np.abs(np.nan_to_num(P[..., 2] - zt, nan=9)) < 0.015))
        cf = np.array(self._plate_top(f, dk))
        L, a, b, white = self.chroma(f.color, dk["_top_mask"])
        C = np.hypot(a, b)
        hue = np.degrees(np.arctan2(b, a))
        H, W = C.shape
        P = f.P
        okP = np.isfinite(P).all(-1)
        hgt = np.full((H, W), np.nan)
        hgt[okP] = P[okP][:, 2] - (cf[0] + cf[1] * P[okP][:, 0] + cf[2] * P[okP][:, 1])
        # where would each pixel's ray hit the desk plane? (plates are on the desk: |y| < 1, 0.2 < x < 1.6)
        vv, uu = np.mgrid[0:H, 0:W]
        Pd = ray_plane(uu.ravel(), vv.ravel(), f.K, f.T, cf, 0.02).reshape(H, W, 3)
        on_desk = np.isfinite(Pd).all(-1) & (Pd[..., 0] > 0.2) & (Pd[..., 0] < 1.6) & (np.abs(Pd[..., 1]) < 1.0)
        # depth, where valid, must agree with "on the desk, up to 6 cm high"; missing depth is allowed
        hok = ~np.isfinite(hgt) | ((hgt > -0.07) & (hgt < 0.09))
        # own arms: the FK-sphere mask is generous (cuRobo spheres + margin), so only its eroded core removes colour
        # (the blue LED rings of the upper arms); an outline point inside the full mask is an occlusion boundary
        am8 = f.arm_mask.astype(np.uint8)
        core = cv2.erode(am8, np.ones((ARM_CORE_ERODE_PX, ARM_CORE_ERODE_PX), np.uint8)) > 0
        self._near_arm = f.arm_mask
        self._edge_line = (dk["edge_x"], dk["edge_yaw"]) if dk.get("edge_x") is not None else None
        tm = dk["_top_mask"]
        self._L_desk = float(np.median(L[tm])) if tm.sum() > 200 else float(np.percentile(L, 75))
        base_geo = (L > 35) & on_desk & hok & ~core
        base = (C > C_MIN) & base_geo
        self._coloured = cv2.morphologyEx(base.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
        out, rejected = [], []
        for name, (h0, h1) in HUE.items():
            m = (base & (hue >= h0) & (hue < h1)).astype(np.uint8)
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
            n, lab_, stats, _ = cv2.connectedComponentsWithStats(m, 8)
            cands = []
            for i in range(1, n):
                if stats[i, cv2.CC_STAT_AREA] < 60:
                    continue
                comp = (lab_ == i)
                if ADAPTIVE_MASK:
                    comp = self._adaptive_mask(comp, C, hue, (h0, h1), base_geo)
                r = self._plate_from_blob(f, name, comp, cf, hgt, C, a, b, L)
                (cands if r.get("ok") else rejected).append(r)
            cands = [self._local_refit(f, name, r, cf, hgt, C, a, b, L, base) for r in cands]
            cands.sort(key=lambda r: -r["confidence"])
            if cands:
                out.append(cands[0])
                for r in cands[1:]:
                    r["why"] = "weaker duplicate of the same colour"
                    rejected.append(r)
        self.last_rejected = [{k: v for k, v in r.items() if not k.startswith("_")} for r in rejected]
        self.last_white = white
        conf = [r for r in out if r.get("edge_conflict_dx") is not None]
        if conf and dk.get("edge_x") is not None:
            dk["edge_x_rejected"] = dk["edge_x"]
            dk["why"] = (f"edge {dk['edge_x']:.3f} rejected: {conf[0]['color']} plate centre "
                         f"{conf[0]['edge_conflict_dx']:+.2f} m in front of it (stereo artefact)")
            dk["edge_x"], dk["edge_yaw"] = None, None
        out.sort(key=lambda r: r["center_manip"][1], reverse=True)       # left to right
        return out

    def _plate_top(self, f, dk):
        """Desk top used for the plates' rim planes: measured, or the running median with the prior (see DeskPrior).
        Writes the decision into dk['plates_top']."""
        h = float(dk["height_above_floor_m"])
        info = {"measured_h": round(h, 4), "used_h": round(h, 4), "source": "this look"}
        env_h = _fixed_desk_h()
        if env_h is not None:
            info.update(used_h=env_h, source="fixed desk height (R1SEE_DESK_H, default = measured 0.765 m)")
        elif self.prior is not None:
            s_ = self.prior.samples(f.head)
            if s_ and abs(h - float(np.median(s_))) < PRIOR_GATE_M:
                hu = float(np.median(s_ + [h]))
                info.update(used_h=round(hu, 4), source=f"median of this + {len(s_)} earlier looks at this head pose",
                            prior_median=round(float(np.median(s_)), 4))
            elif s_:
                info.update(source=f"this look (prior {np.median(s_):.3f} is > {PRIOR_GATE_M} m away)")
            if id(f) not in self._prior_seen:
                self._prior_seen.add(id(f))
                self.prior.add(f.head, h)
        dk["plates_top"] = info
        return [f.floor_z + info["used_h"], 0.0, 0.0]

    @staticmethod
    def _adaptive_mask(comp, C, hue, hr, base_geo, grow=7, wide=15.0):
        """Re-threshold one blob at HALF ITS OWN median chroma (the 50 % point of the plate/desk transition = the true
        outline for any plate saturation), hue range widened by `wide` deg, inside the blob dilated by `grow` px;
        largest component, holes filled."""
        Cm = float(np.median(C[comp]))
        reg = cv2.dilate(comp.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * grow + 1, 2 * grow + 1))) > 0
        m = reg & base_geo & (C > 0.5 * Cm) & (hue >= hr[0] - wide) & (hue < hr[1] + wide)
        m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab_, st, _ = cv2.connectedComponentsWithStats(m, 8)
        if n <= 1:
            return comp
        best = max(range(1, n), key=lambda i: int((comp & (lab_ == i)).sum()))
        out = (lab_ == best).astype(np.uint8)
        cnts, _ = cv2.findContours(out, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(out, cnts, -1, 1, -1)                      # fill holes (glare, depth-less spots)
        return out > 0

    def _local_refit(self, f, name, r, cf, hgt, C, a, b, L, base):
        """Re-fit a plate on its LOCAL desk height: median z of the bare desk-top points (low chroma, not plate colour,
        within 4 cm of the global top) in an annulus R+3 cm .. R+18 cm around the first-pass centre. Head stereo leaves
        a pose-dependent tilt of a few cm across the desk, and the rim plane height moves the centre ~1.5x along x."""
        if not LOCAL_TOP:
            return r
        R = PLATES[name]["r"]
        P = f.P
        cx, cy = r["center_manip"][:2]
        d = np.hypot(P[..., 0] - cx, P[..., 1] - cy)
        z0 = cf[0] + cf[1] * cx + cf[2] * cy
        m = np.isfinite(d) & (d > R + 0.03) & (d < R + 0.18) & (C < 0.7 * C_MIN) & ~base & (np.abs(P[..., 2] - z0) < 0.04)
        n = int(m.sum())
        if n < 60:
            r["desk_z_local"] = None
            return r
        zl = float(np.median(P[..., 2][m]))
        r2 = self._plate_from_blob(f, name, r["_mask"], np.array([zl, 0.0, 0.0]), hgt + (z0 - zl), C, a, b, L)
        if not r2.get("ok"):
            r["desk_z_local"] = round(zl, 4)
            r["local_refit"] = f"rejected: {r2.get('why')}"
            return r
        r2["desk_z_local"], r2["desk_z_local_n"], r2["center_global_top"] = round(zl, 4), n, r["center_manip"]
        return r2

    def _plate_from_blob(self, f, name, comp, cf, hgt, C, a, b, L):
        spec = PLATES[name]
        ys, xs = np.nonzero(comp)
        area = len(xs)
        x0, y0, x1, y1 = int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1
        res = {"color": name, "pixel_bbox": [x0, y0, x1, y1], "n_px": int(area), "ok": False}
        cnts, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        c = max(cnts, key=cv2.contourArea)
        hull = cv2.convexHull(c)
        solidity = float(cv2.contourArea(c) / max(cv2.contourArea(hull), 1.0))
        res["solidity"] = round(solidity, 3)
        if len(c) < 12:
            res["why"] = "contour too short"
            return res
        # metric outline: contour pixels (optionally moved to the strongest edge along the normal) -> rim plane
        cp = c[:, 0, :].astype(float)
        if REFINE_EDGE:
            cp = self._refine_outline(cp, comp, L, a, b)
        Pr = ray_plane(cp[:, 0], cp[:, 1], f.K, f.T, cf, spec["h"])
        okr = np.isfinite(Pr).all(1)
        ci = np.clip(np.round(cp).astype(int), 0, [comp.shape[1] - 1, comp.shape[0] - 1])
        occl = self._near_arm[ci[:, 1], ci[:, 0]][okr]          # outline points on an arm = occlusion boundary
        # dark occluders (grippers, cables, sleeves): the image 3 px outside the outline is much darker than the desk
        ys_, xs_ = np.nonzero(comp)
        nrm = cp - np.array([xs_.mean(), ys_.mean()])
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-9
        Lo = np.full(len(cp), np.nan)
        other = np.zeros(len(cp), bool)
        for t in (2.5, 4.0):
            q = np.round(cp + t * nrm).astype(int)
            q[:, 0] = np.clip(q[:, 0], 0, L.shape[1] - 1)
            q[:, 1] = np.clip(q[:, 1], 0, L.shape[0] - 1)
            Lo = np.fmin(Lo, L[q[:, 1], q[:, 0]])
            # touching ANOTHER coloured object (the neighbouring plate): the shared border follows the hue split
            other |= self._coloured[q[:, 1], q[:, 0]] & ~comp[q[:, 1], q[:, 0]]
        dark = (Lo < DARK_FRAC * self._L_desk)[okr]
        occl = occl | dark                         # hidden by an occluder (arm / gripper / cable)
        touch = other[okr]                         # shared border with a neighbouring plate: not rim, not "partial"
        if okr.sum() < 12:
            res["why"] = "outline off the desk plane"
            return res
        xy = Pr[okr, :2]
        poly_area = 0.5 * abs(np.dot(xy[:, 0], np.roll(xy[:, 1], 1)) - np.dot(xy[:, 1], np.roll(xy[:, 0], 1)))
        exp_area = math.pi * spec["r"] ** 2
        res["metric_area_ratio"] = round(poly_area / exp_area, 3)
        if not 0.35 < poly_area / exp_area < 2.2:
            res["why"] = f"metric area {poly_area:.4f} m^2 vs plate {exp_area:.4f}"
            return res
        if solidity < (0.80 if (occl | touch).mean() < 0.1 else 0.62):
            res["why"] = f"not convex (solidity {solidity:.2f})"
            return res
        # keep the far + lateral silhouette (|bearing| <= 105 deg from 'away from the camera'): that is the rim
        cam = f.T[:3, 3]
        c0 = xy.mean(0)
        away = c0 - cam[:2]
        away /= np.linalg.norm(away) + 1e-9
        ang = np.degrees(np.arctan2(away[0] * (xy[:, 1] - c0[1]) - away[1] * (xy[:, 0] - c0[0]),
                                    away[0] * (xy[:, 0] - c0[0]) + away[1] * (xy[:, 1] - c0[1])))
        use = (np.abs(ang) <= 105) & ~occl & ~touch
        fit = fit_circle_robust(xy[use], thr=0.008) if use.sum() >= 10 else None
        if fit is None:
            res["why"] = "circle fit failed"
            return res
        cx, cy, r, inl = fit
        rms = float(np.sqrt(np.mean((np.hypot(xy[use][inl, 0] - cx, xy[use][inl, 1] - cy) - r) ** 2)))
        method = "free circle (far + lateral rim)"
        partial = bool(occl.mean() > 0.12)
        free_c = (cx, cy)
        if CENTER_MODE == "known_r" and not partial:
            # radius known per colour: the centre from a known-radius fit to the same rim points (symmetric loss) does
            # not trade radius noise for centre noise along the viewing direction
            fx_ = fit_circle_known_r(xy[use][inl], spec["r"], (cx, cy), w_in=1.0)
            if fx_ is not None:
                cx, cy = fx_
                method = "known-radius fit to the far + lateral rim"
        if partial or abs(r - spec["r"]) > 0.012:
            # occluded / partial view: the visible outline mixes rim and occluder edges -> known-radius fit in which
            # outline points may lie INSIDE the circle (occluder edges) but not outside it
            fx_ = fit_circle_known_r(xy[np.abs(ang) <= 120], spec["r"], (cx, cy))
            if fx_ is not None:
                cx, cy = fx_
                method = "known-radius one-sided fit (partial view)"
        # depth checks inside the blob: rim height and depth-only centre
        hm = hgt[comp]
        hv = hm[np.isfinite(hm)]
        Pm = f.P[comp]
        Pm = Pm[np.isfinite(Pm).all(1)]
        rim_top = float(np.percentile(hv, 90)) if len(hv) >= 10 else None
        dcen = np.median(Pm[:, :2], 0) if len(Pm) >= 10 else None
        zplane = float(cf[0] + cf[1] * cx + cf[2] * cy)
        # confidence: radius agreement, fit residual, arc coverage, depth support, chroma strength
        err = r - spec["r"]
        frac_inl = float(inl.mean())
        cov = np.ptp(ang[use]) / 210.0
        s_rad = math.exp(-(err / 0.012) ** 2)
        s_fit = math.exp(-(rms / 0.006) ** 2)
        s_dep = min(1.0, len(hv) / max(20.0, 0.15 * area)) if rim_top is None or -0.01 < rim_top < 0.06 else 0.2
        s_col = min(1.0, float(np.median(C[comp])) / 15.0)
        conf = (0.6 if partial else 1.0) * s_rad * (0.4 + 0.6 * s_fit) * (0.5 + 0.5 * frac_inl) * (0.6 + 0.4 * min(cov, 1.0)) * (0.7 + 0.3 * s_dep) * (0.6 + 0.4 * s_col)
        if abs(err) > (0.045 if partial else 0.025):
            res.update(why=f"radius {r:.3f} m vs {spec['r']:.4f}", radius_m=round(r, 4))
            return res
        fill = len(hv) / area
        if fill < 0.15:
            res.update(why=f"no depth on the blob (fill {fill:.2f}): not a plate on the desk", radius_m=round(r, 4))
            return res
        if rim_top is not None and fill >= 0.3 and not -0.03 < rim_top < 0.09:
            res.update(why=f"depth height {1000 * rim_top:.0f} mm above the top (plate rims are <= 30 mm)", radius_m=round(r, 4))
            return res
        arc = float(np.ptp(ang[use]))
        if arc < (MIN_ARC_PARTIAL_DEG if partial else MIN_ARC_DEG):
            res.update(why=f"only {arc:.0f} deg of rim visible", radius_m=round(r, 4))
            return res
        ex = getattr(self, "_edge_line", None)
        if ex is not None:
            dx = cx - (ex[0] + math.tan(ex[1]) * cy)
            if dx <= PLATE_ROI_DX[0]:
                # depth already put this plate ON the desk top (hok); a plate centre in FRONT of the edge means the
                # edge is the artefact, not the plate -> keep the plate, flag the edge (plates() drops it)
                res["edge_conflict_dx"] = round(float(dx), 3)
            elif dx >= PLATE_ROI_DX[1]:
                res.update(why=f"centre {dx:+.2f} m from the desk edge (outside the plate zone)", radius_m=round(r, 4),
                           center_manip=_r([cx, cy]))
                return res
        res.update(ok=True, center_manip=_r([cx, cy, zplane + spec["h"]]), radius_m=round(r, 4),
                   radius_expected_m=spec["r"], radius_err_mm=round(1000 * err, 1),
                   rim_top_z=_r(None if rim_top is None else zplane + rim_top),
                   rim_height_mm=None if rim_top is None else round(1000 * rim_top, 1),
                   desk_z_at_plate=round(zplane, 4), fit_rms_mm=round(1000 * rms, 1), fit_inlier_frac=round(frac_inl, 3),
                   arc_deg=round(float(np.ptp(ang[use])), 1), occluded_outline_frac=round(float(occl.mean()), 3),
                   center_method=method, partial_view=partial, center_free_fit=_r(free_c),
                   center_from_depth_median=_r(None if dcen is None else [dcen[0], dcen[1]]),
                   depth_fill=round(len(hv) / area, 3), chroma_median=round(float(np.median(C[comp])), 1),
                   hue_median_deg=round(float(np.median(np.degrees(np.arctan2(b[comp], a[comp])))), 1),
                   confidence=round(conf, 3), _mask=comp, _contour=c)
        return res

    @staticmethod
    def _refine_outline(cp, comp, L, a, b, win=(-2.5, 3.0), step=0.25):
        """Move each outline pixel along its outward normal (from the blob centroid) to the maximum of the edge strength
        |d/dn| of (L + k * colour score), sub-pixel. The colour score is the blob's mean (a, b) direction: it carries the
        plate/desk contrast; L adds the sharp rim shading (chroma is 2x subsampled + H.264-blurred)."""
        ys, xs = np.nonzero(comp)
        c0 = np.array([xs.mean(), ys.mean()])
        mab = np.array([np.mean(a[comp]), np.mean(b[comp])])
        mab /= np.linalg.norm(mab) + 1e-9
        S = (a * mab[0] + b * mab[1]).astype(np.float32)
        I = cv2.GaussianBlur(L.astype(np.float32), (0, 0), 0.7) + 3.0 * S
        nrm = cp - c0
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-9
        ts = np.arange(win[0], win[1] + 1e-9, step)
        X = (cp[:, None, 0] + ts[None, :] * nrm[:, None, 0]).astype(np.float32)
        Y = (cp[:, None, 1] + ts[None, :] * nrm[:, None, 1]).astype(np.float32)
        prof = cv2.remap(I, X, Y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        sc = cv2.remap(S, X, Y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        g = np.abs(np.gradient(sc, step, axis=1))       # colour edge strength along the normal
        gl = np.abs(np.gradient(prof, step, axis=1))
        G = gl + 3.0 * g
        k = np.argmax(G, 1)
        strong = G[np.arange(len(k)), k] > 2.0
        t = np.where(strong, ts[k], 0.0)
        return cp + t[:, None] * nrm

    # -- kitchen counter / sink
    def counter(self, frame=None, cell=0.01):
        """Counter top (largest horizontal level that is not the desk), its front edge, the sink opening (top-plane
        footprint where the view sees > 6 cm below the plane or nothing), a free flat spot (>= 0.25 m clear circle)
        next to the sink, and the drain basket (a flat object inside / at the right end of the opening)."""
        f = frame or self._frame()
        P = f.P
        ok = np.isfinite(P).all(-1)
        lo, hi = f.floor_z + 0.60, f.floor_z + 1.25
        sel = ok & (P[..., 0] > 0.15) & (P[..., 0] < 2.2) & (P[..., 2] > lo) & (P[..., 2] < hi)
        Q = P[sel]
        if len(Q) < 500:
            return {"found": False, "why": f"only {len(Q)} points at counter heights"}
        dk = self.desk(f) if frame is None or frame is self.f else self.desk(f)
        lv = self._levels(Q[:, 2], lo, hi, 150)
        if dk.get("found"):
            # a level within 3 cm of the desk is the desk; the counter is the most populated other level
            lv2 = [l for l in lv if abs(l[0] - dk["z"]) > 0.03]
        else:
            lv2 = lv
        if not lv2:
            return {"found": False, "why": "no horizontal level other than the desk", "levels": [_r(l[0]) for l in lv]}
        z0 = max(lv2, key=lambda l: l[1])[0]
        band = sel & (np.abs(P[..., 2] - z0) < 0.03)
        cf, inl = fit_plane_ransac(P[band], thr=0.008, max_tilt_deg=8)
        if cf is None:
            return {"found": False, "why": "counter plane fit failed"}
        res = np.full(P.shape[:2], np.nan)
        res[ok] = P[ok][:, 2] - (cf[0] + cf[1] * P[ok][:, 0] + cf[2] * P[ok][:, 1])
        top = ok & (np.abs(np.nan_to_num(res, nan=9)) < 0.012)
        # the top as one connected region in the plane (largest component in a 1 cm grid)
        T = P[top]
        xmin, ymin = np.floor(T[:, 0].min() / cell) * cell - 0.3, np.floor(T[:, 1].min() / cell) * cell - 0.3
        xmax, ymax = T[:, 0].max() + 0.3, T[:, 1].max() + 0.3
        nx, ny = int((xmax - xmin) / cell) + 1, int((ymax - ymin) / cell) + 1

        def grid(pts):
            g = np.zeros((nx, ny), np.int32)
            ix, iy = ((pts[:, 0] - xmin) / cell).astype(int), ((pts[:, 1] - ymin) / cell).astype(int)
            k = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            np.add.at(g, (ix[k], iy[k]), 1)
            return g
        g_top = grid(T)
        below = ok & (np.nan_to_num(res, nan=9) < -0.06) & (np.nan_to_num(res, nan=9) > -0.6)
        above = ok & (np.nan_to_num(res, nan=-9) > 0.015) & (np.nan_to_num(res, nan=-9) < 0.6)
        # "below" points are seen through the opening: their ray crosses the top plane INSIDE the opening -> grid them
        # by that crossing, not by their own xy (a basin floor point lies further from the camera than the hole)
        H, W = res.shape
        vv, uu = np.mgrid[0:H, 0:W]
        Pc = ray_plane(uu.ravel(), vv.ravel(), f.K, f.T, cf, 0.0).reshape(H, W, 3)
        okc = np.isfinite(Pc).all(-1)
        nodepth = ~ok & okc & ~f.arm_mask           # no depth (not because an arm covers it)
        g_below = grid(Pc[below & okc])
        g_hole = grid(Pc[nodepth])
        g_above = grid(Pc[above & okc])
        topm = (cv2.morphologyEx((g_top > 0).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) > 0)
        nlab, lab_ = cv2.connectedComponents(topm.astype(np.uint8), connectivity=8)
        if nlab <= 1:
            return {"found": False, "why": "no top region"}
        big = 1 + int(np.argmax([(lab_ == i).sum() for i in range(1, nlab)]))
        topm = lab_ == big
        top_area = float(topm.sum() * cell * cell)
        xi, yi = np.nonzero(topm)
        out = {"found": True, "plane": [float(v) for v in cf], "z": float(cf[0] + cf[1] * xi.mean() * cell + cf[1] * xmin),
               "height_above_floor_m": None, "tilt_deg": math.degrees(math.atan(math.hypot(cf[1], cf[2]))),
               "top_area_m2": round(top_area, 3), "x_range": _r([xmin + xi.min() * cell, xmin + xi.max() * cell], 3),
               "y_range": _r([ymin + yi.min() * cell, ymin + yi.max() * cell], 3)}
        out["z"] = float(cf[0] + cf[1] * (xmin + xi.mean() * cell) + cf[2] * (ymin + yi.mean() * cell))
        out["height_above_floor_m"] = out["z"] - f.floor_z
        if dk.get("found"):
            out["above_desk_m"] = out["z"] - dk["z"]
        # front edge (nearest x of the top per 4 cm lateral bin)
        ex, ey = [], []
        for j0 in range(0, ny, 4):
            col = topm[:, j0:j0 + 4]
            ii = np.nonzero(col.any(1))[0]
            if len(ii) and col.sum() >= 6:
                ex.append(xmin + ii.min() * cell)
                ey.append(ymin + (j0 + 2) * cell)
        if len(ex) >= 4:
            ex, ey = np.array(ex), np.array(ey)
            keep = np.ones(len(ex), bool)
            for _ in range(3):
                k, x0 = np.polyfit(ey[keep], ex[keep], 1)
                r = ex - (x0 + k * ey)
                keep = np.abs(r) < max(0.02, 2.5 * np.median(np.abs(r[keep])))
            out.update(edge_x_at_y0=float(x0), edge_yaw=float(math.atan(k)),
                       edge_y_span=_r([ey[keep].min(), ey[keep].max()], 3))
            out["_edge"] = (float(x0), float(k), float(ey[keep].min()), float(ey[keep].max()))
        # sink opening: cells inside the counter's outline (filled top region) that are not top and see below / nothing
        fill = topm.astype(np.uint8)
        cnts, _ = cv2.findContours(fill, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        outline = np.zeros_like(fill)
        cv2.drawContours(outline, cnts, -1, 1, -1)
        hullm = np.zeros_like(fill)
        cv2.drawContours(hullm, [cv2.convexHull(max(cnts, key=cv2.contourArea))], -1, 1, -1)
        holecand = (hullm > 0) & ~topm & ((g_below > 0) | (g_hole > 2))
        holecand = cv2.morphologyEx(holecand.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
        holecand &= ~topm
        nl, hl, st, _ = cv2.connectedComponentsWithStats(holecand.astype(np.uint8), connectivity=8)
        sink = None
        if nl > 1:
            i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
            area = st[i, cv2.CC_STAT_AREA] * cell * cell
            if area > 0.03:
                sx, sy = np.nonzero(hl == i)
                X, Y = xmin + sx * cell, ymin + sy * cell
                Pb = P[below]
                sink = {"area_m2": round(area, 3), "x_range": _r([X.min(), X.max()], 3), "y_range": _r([Y.min(), Y.max()], 3),
                        "center": _r([X.mean(), Y.mean(), out["z"]]),
                        "depth_below_top_m": None}
                inside = (Pc[..., 0] >= X.min()) & (Pc[..., 0] <= X.max()) & (Pc[..., 1] >= Y.min()) & (Pc[..., 1] <= Y.max())
                bb = res[below & inside & okc]
                if len(bb) > 20:
                    sink["depth_below_top_m"] = round(float(-np.percentile(bb, 50)), 3)
                sink["_cells"] = hl == i
        out["sink"] = {k: v for k, v in (sink or {}).items() if not k.startswith("_")} or None
        # free placement spot: distance transform on the top (obstacles: non-top, objects above the plane)
        free = topm & ~(g_above > 2)
        free = np.pad(free, 1)
        dt = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5)[1:-1, 1:-1] * cell
        need = 0.125
        cand = dt >= need
        spot = None
        if cand.any():
            ci, cj = np.nonzero(cand)
            X, Y = xmin + ci * cell, ymin + cj * cell
            if sink:
                sc = np.array(sink["center"][:2])
                dist = np.hypot(X - sc[0], Y - sc[1])
            else:
                dist = np.zeros(len(X))
            # prefer close to the sink, then close to the robot (reach)
            score = dist + 0.3 * np.hypot(X, Y)
            k = int(np.argmin(score))
            spot = {"center": _r([X[k], Y[k], float(cf[0] + cf[1] * X[k] + cf[2] * Y[k])]), "clear_radius_m": round(float(dt[ci[k], cj[k]]), 3),
                    "dist_to_sink_center_m": None if not sink else round(float(dist[k]), 3)}
        out["max_clear_radius_m"] = round(float(dt.max()), 3)
        out["free_spot"] = spot
        # drain basket: an object above the plane or a raised flat region near the sink's right (y-min) end
        basket = None
        if sink:
            yr, xr = sink["y_range"], sink["x_range"]
            box = (Pc[..., 0] > xr[0] - 0.05) & (Pc[..., 0] < xr[1] + 0.05) & (Pc[..., 1] < yr[0] + 0.20) & (Pc[..., 1] > yr[0] - 0.25)
            m = ok & box & np.isfinite(res) & (res > -0.25) & (res < 0.10) & ~top
            Pm = P[m]
            if len(Pm) > 60:
                hz = res[m]
                lvb = self._levels(hz, -0.25, 0.10, 25)
                if lvb:
                    hb, nb = max(lvb, key=lambda l: l[1])
                    sel_b = np.abs(hz - hb) < 0.01
                    B = Pm[sel_b]
                    if len(B) > 40:
                        ext = np.ptp(B[:, :2], 0)
                        basket = {"top_rel_counter_m": round(float(hb), 3), "top_z": round(float(out["z"] + hb), 4),
                                  "center": _r(np.median(B, 0)), "extent_xy_m": _r(ext, 3), "n_pts": int(len(B)),
                                  "plate_can_rest": bool(min(ext) >= 0.15 and abs(hb) < 0.08),
                                  "note": "flat level found at the sink's right end; plate_can_rest = flat area >= 0.15 m both ways"}
        out["drain_basket"] = basket
        out["_top_cells"] = (topm, xmin, ymin, cell)
        out["_sink_cells"] = None if not sink else sink.get("_cells")
        return out

    # -- head scan
    def look_around(self, c, settle=1.0, right_steps=(0.30, 0.55)):
        """Desk (current view) -> sink side (head yaw toward the RIGHT in `right_steps` rad) -> back to the start pose.
        Head moves only, <= HEAD_STEP rad per step, slow (r1ctl `move(head=...)`). The yaw sign is verified on the first
        sink-side step from the image shift (and the FK heading); if + yaw turns RIGHT the remaining looks are flipped.
        r1ctl: if it is already engaged (another process holds the arms) only head moves are sent - no engage/release;
        otherwise it is engaged here (holds every joint at its measured pose) and released at the end."""
        st = c.state()
        owned = not st.get("active")
        q0 = (st.get("set") or {}).get("head") if not owned else None
        p0, y0 = [float(v) for v in (q0 or st["q"]["head"])]
        sign_right = -1.0                       # ASSUMED: + yaw = LEFT (verified below)
        results, prev, yaw_check = [], None, None
        if owned:
            c.engage()
        try:
            plan = [("desk", 0.0)] + [(f"sink_{i}", s) for i, s in enumerate(right_steps)] + [("desk_back", 0.0)]
            for name, rs in plan:
                pt = float(np.clip(p0, *HEAD_P_LIM))
                yt = float(np.clip(y0 + sign_right * rs, *HEAD_Y_LIM))
                self._head_to(c, pt, yt)
                time.sleep(settle)
                f = self.grab(ctl=c)
                q = c.state()["q"]["head"]
                look = {"look": name, "head_cmd": _r([pt, yt]), "head_meas": _r(q), "frame_head": _r(f.head)}
                if prev is not None and yaw_check is None and abs(yt - prev[1]) > 0.1:
                    yaw_check = self._yaw_sign(prev[2], f, yt - prev[1])
                    look["yaw_check"] = yaw_check
                    if not yaw_check["plus_yaw_is_left"] and yaw_check["phase_resp"] > 0.05:
                        sign_right = +1.0       # turned left instead: redo this look on the other side
                        yt = float(np.clip(y0 + sign_right * rs, *HEAD_Y_LIM))
                        self._head_to(c, pt, yt)
                        time.sleep(settle)
                        f = self.grab(ctl=c)
                        look.update(head_cmd=_r([pt, yt]), head_meas=_r(c.state()["q"]["head"]), frame_head=_r(f.head),
                                    note="yaw sign flipped after the check")
                dk = self.desk()
                pl = self.plates() if dk.get("found") else []
                ct = self.counter()
                look.update(desk=_public(dk), plates=[_public(p) for p in pl], rejected=self.last_rejected if pl else [],
                            counter=_public(ct), _frame=f, _plates_full=pl, _counter_full=ct)
                results.append(look)
                prev = (pt, yt, f)
                self.log(f"look {name}: head {look['head_meas']} desk {dk.get('found')} plates {len(pl)} counter "
                         f"{ct.get('found')} sink {bool(ct.get('sink'))}")
        finally:
            try:
                self._head_to(c, p0, y0)
            finally:
                if owned:
                    c.release()
        return results, yaw_check

    @staticmethod
    def _head_to(c, p, y, tol=0.03):
        """Straight-line head move in <= HEAD_STEP rad steps from the current setpoint (or measured pose), slow."""
        st = c.state()
        cur = (st.get("set") or {}).get("head") if st.get("active") else None
        cp, cy = [float(v) for v in (cur or st["q"]["head"])]
        n = max(1, int(math.ceil(max(abs(p - cp), abs(y - cy)) / HEAD_STEP)))
        for i in range(1, n + 1):
            tp, ty = cp + (p - cp) * i / n, cy + (y - cy) * i / n
            seg = max(abs(p - cp), abs(y - cy)) / n
            c.move(head=[float(np.clip(tp, *HEAD_P_LIM)), float(np.clip(ty, *HEAD_Y_LIM))], T=max(2.0, 8.0 * seg))
        q = c.state()["q"]["head"]
        if abs(q[0] - p) > tol or abs(q[1] - y) > tol:
            print(f"WARNING head at {q} for target {[p, y]}", file=sys.stderr)

    @staticmethod
    def _yaw_sign(f0, f1, dyaw):
        """Image shift of the scene between two looks (phase correlation on the upper 60 % = far scene).
        Turning the head LEFT moves the scene RIGHT in the image (u increases)."""
        g0 = cv2.cvtColor(f0.color, cv2.COLOR_BGR2GRAY).astype(np.float32)
        g1 = cv2.cvtColor(f1.color, cv2.COLOR_BGR2GRAY).astype(np.float32)
        h = int(0.6 * g0.shape[0])
        win = cv2.createHanningWindow(g0[:h].shape[::-1], cv2.CV_32F)
        (du, dv), resp = cv2.phaseCorrelate(g0[:h], g1[:h], win)
        exp_px = f0.K[0, 0] * math.tan(abs(dyaw))
        left = (du > 0) == (dyaw > 0)
        # also from the extrinsics: the camera optical axis heading in manip
        def heading(f):
            ax = _tcv(f.T)[:3, 2]
            return math.atan2(ax[1], ax[0])
        dh = heading(f1) - heading(f0)
        return {"cmd_dyaw": round(dyaw, 3), "image_du_px": round(float(du), 1), "expected_abs_du_px": round(exp_px, 1),
                "phase_resp": round(float(resp), 3), "camera_heading_change_rad": round(dh, 3),
                "plus_yaw_is_left": bool(left), "fk_agrees": bool((dh > 0) == (dyaw > 0))}


def _public(d):
    if isinstance(d, dict):
        return {k: _public(v) for k, v in d.items() if not k.startswith("_")}
    if isinstance(d, list):
        return [_public(v) for v in d]
    if isinstance(d, (np.floating, np.integer)):
        return d.item()
    if isinstance(d, np.ndarray):
        return d.tolist()
    if isinstance(d, float):
        return round(d, 4)
    return d


# ------------------------------------------------------------------------------------------------ overlay
def overlay(img, results, frame=None, title=None):
    """BGR image with plate masks / fitted rims / labels, desk edge, counter + sink + free spot. Returns JPEG bytes."""
    vis = img.copy()
    f = frame
    if f is not None and f.arm_mask.any():
        vis[f.arm_mask] = (0.6 * vis[f.arm_mask]).astype(np.uint8)         # own arms (FK mask): darkened
    plates = results.get("_plates_full") or results.get("plates") or []
    for p in plates:
        col = DRAW.get(p["color"], (0, 255, 0))
        m = p.get("_mask")
        if m is not None:
            vis[m] = (0.55 * vis[m] + 0.45 * np.array(col)).astype(np.uint8)
        if f is not None and p.get("center_manip"):
            cx, cy, cz = p["center_manip"]
            th = np.linspace(0, 2 * np.pi, 72)
            ring = np.c_[cx + p["radius_m"] * np.cos(th), cy + p["radius_m"] * np.sin(th), np.full(72, cz)]
            uv = project(ring, f.K, f.T)
            if np.isfinite(uv).all():
                cv2.polylines(vis, [uv.round().astype(np.int32)], True, (0, 255, 0), 1, cv2.LINE_AA)
            uc = project(np.array([[cx, cy, cz]]), f.K, f.T)[0]
            if np.isfinite(uc).all():
                cv2.drawMarker(vis, tuple(int(v) for v in uc), (0, 255, 0), cv2.MARKER_CROSS, 8, 1)
        x0, y0, x1, y1 = p["pixel_bbox"]
        txt = f"{p['color']} r{1000 * p['radius_m']:.0f}mm ({p['radius_err_mm']:+.0f})"
        txt2 = f"({p['center_manip'][0]:.3f},{p['center_manip'][1]:+.3f},{p['center_manip'][2]:.3f}) c{p['confidence']:.2f}"
        cv2.putText(vis, txt, (x0 - 10, y0 - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, txt, (x0 - 10, y0 - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.36, col, 1, cv2.LINE_AA)
        cv2.putText(vis, txt2, (x0 - 10, y0 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, txt2, (x0 - 10, y0 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (255, 255, 255), 1, cv2.LINE_AA)
    dk = results.get("desk") or {}
    if f is not None and dk.get("found") and dk.get("edge_x") is not None:
        cf = dk["plane"]
        ys = np.linspace(*(dk.get("y_span") or [-0.4, 0.4]), 20)
        xs = dk["edge_x"] + math.tan(dk["edge_yaw"]) * ys
        uv = project(np.c_[xs, ys, cf[0] + cf[1] * xs + cf[2] * ys], f.K, f.T)
        uv = uv[np.isfinite(uv).all(1)]
        if len(uv) > 1:
            cv2.polylines(vis, [uv.round().astype(np.int32)], False, (0, 255, 255), 1, cv2.LINE_AA)
    ct = results.get("_counter_full") or {}
    if f is not None and ct.get("found"):
        cf = ct["plane"]
        sc = ct.get("_sink_cells")
        topm, xmin, ymin, cell = ct["_top_cells"]
        for cells, colr in ((topm, (80, 220, 80)), (sc, (255, 80, 80))):
            if cells is None:
                continue
            ci, cj = np.nonzero(cells)
            X, Y = xmin + ci * cell, ymin + cj * cell
            uv = project(np.c_[X, Y, cf[0] + cf[1] * X + cf[2] * Y], f.K, f.T)
            uv = uv[np.isfinite(uv).all(1)].round().astype(int)
            H, W = vis.shape[:2]
            uv = uv[(uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)]
            vis[uv[:, 1], uv[:, 0]] = (0.5 * vis[uv[:, 1], uv[:, 0]] + 0.5 * np.array(colr)).astype(np.uint8)
        sp = ct.get("free_spot")
        if sp:
            th = np.linspace(0, 2 * np.pi, 60)
            ring = np.c_[sp["center"][0] + 0.125 * np.cos(th), sp["center"][1] + 0.125 * np.sin(th), np.full(60, sp["center"][2])]
            uv = project(ring, f.K, f.T)
            if np.isfinite(uv).all():
                cv2.polylines(vis, [uv.round().astype(np.int32)], True, (0, 255, 255), 2, cv2.LINE_AA)
                cv2.putText(vis, "free 0.25m", tuple(int(v) for v in uv[15]), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
        if ct.get("sink"):
            uc = project(np.array([ct["sink"]["center"]]), f.K, f.T)[0]
            if np.isfinite(uc).all():
                cv2.putText(vis, "SINK", tuple(int(v) for v in uc), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 80, 80), 2)
    lines = [title or "r1see"]
    if dk.get("found"):
        lines.append(f"desk z {dk['z']:.3f} manip, {dk['height_above_floor_m']:.3f} m above floor, edge x "
                     f"{dk['edge_x'] if dk['edge_x'] is None else round(dk['edge_x'], 3)}")
    if ct.get("found"):
        lines.append(f"counter {ct['height_above_floor_m']:.3f} m, sink {'yes' if ct.get('sink') else 'no'}, "
                     f"free spot {'yes' if ct.get('free_spot') else 'no'}")
    for i, t in enumerate(lines):
        cv2.putText(vis, t, (6, 16 + 15 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, t, (6, 16 + 15 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    ok, enc = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 88])
    return enc.tobytes()


def publish(phase, title, detail, level="info", jpeg=None, code=None):
    try:
        from ..events import ev, ev_flush  # noqa: PLC0415
        ev(phase, title, detail, level=level, image=jpeg, code=code)
        return ev_flush
    except Exception:  # noqa: BLE001
        return None


# ------------------------------------------------------------------------------------------------ CLI
# ------------------------------------------------------------------------------------------------ continuous loop
LATEST_PATH = Path(paths.SEE_LATEST)
STALE_S = 2.0
POV_URL = os.environ.get("R1D_POV_URL", "http://127.0.0.1:8099")


def write_json_atomic(path, obj):
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(obj, indent=1, default=_public, ensure_ascii=False))
    os.replace(tmp, path)


def read_latest(path=LATEST_PATH, max_age_s=STALE_S):
    """For the mission: the loop's latest result; 'stale' is re-evaluated against NOW (result older than max_age_s,
    or the loop flagged its frames stale). Returns None if the file is missing / unreadable."""
    try:
        d = json.loads(Path(path).read_text())
    except Exception:  # noqa: BLE001
        return None
    d["age_s"] = round(time.time() - float(d.get("t_result") or 0), 3)
    d["stale"] = bool(d.get("stale") or d["age_s"] > max_age_s)
    return d


class OverlayPoster:
    """POST /overlay to the dashboard from a daemon thread, newest image only (never blocks the loop)."""

    def __init__(self, url=None):
        import queue  # noqa: PLC0415
        import urllib.request  # noqa: PLC0415
        self.url, self.q = url or (POV_URL + "/overlay"), queue.Queue(maxsize=1)
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.ok, self.fail, self.last_err = 0, 0, None
        threading.Thread(target=self._run, daemon=True, name="r1see-overlay").start()

    def post(self, jpg, title):
        import queue  # noqa: PLC0415
        try:
            self.q.get_nowait()
        except queue.Empty:
            pass
        try:
            self.q.put_nowait((jpg, title))
        except queue.Full:
            pass

    def _run(self):
        import urllib.parse  # noqa: PLC0415
        import urllib.request  # noqa: PLC0415
        while True:
            jpg, title = self.q.get()
            try:
                req = urllib.request.Request(f"{self.url}?title={urllib.parse.quote(title)}&t={time.time():.3f}",
                                             data=jpg, headers={"Content-Type": "image/jpeg"}, method="POST")
                self.opener.open(req, timeout=1.5).read()
                self.ok += 1
            except Exception as e:  # noqa: BLE001
                self.fail += 1
                self.last_err = f"{type(e).__name__}: {e}"


def _plate_summary(p):
    keep = ("color", "center_manip", "radius_m", "radius_expected_m", "radius_err_mm", "rim_top_z", "confidence",
            "partial_view", "center_method", "pixel_bbox", "n_px", "arc_deg", "fit_rms_mm")
    return {k: _public(p.get(k)) for k in keep}


class ChangeTracker:
    """Decides when a TIMELINE event is worth posting: a plate appears, disappears (missing 3 cycles in a row), or
    moves > 2 cm from where the last event put it."""

    def __init__(self, move_m=0.02, lose_after=3):
        self.pub, self.miss, self.move_m, self.lose_after = {}, {}, move_m, lose_after

    def update(self, plates):
        msgs, now = [], {p["color"]: p for p in plates}
        for c, p in now.items():
            self.miss[c] = 0
            xy = np.array(p["center_manip"][:2])
            if c not in self.pub:
                msgs.append(f"new {c} plate at ({xy[0]:.3f}, {xy[1]:+.3f})")
                self.pub[c] = xy
            elif np.linalg.norm(xy - self.pub[c]) > self.move_m:
                msgs.append(f"{c} moved {100 * np.linalg.norm(xy - self.pub[c]):.1f} cm -> ({xy[0]:.3f}, {xy[1]:+.3f})")
                self.pub[c] = xy
        for c in list(self.pub):
            if c not in now:
                self.miss[c] = self.miss.get(c, 0) + 1
                if self.miss[c] >= self.lose_after:
                    msgs.append(f"lost {c} plate")
                    del self.pub[c]
        return msgs


def fuse_frames(frames):
    """Temporal median of frames taken at the SAME head pose / lift (depth: NaN-aware median of the raw depth, colour:
    per-pixel median); geometry / pose from the newest."""
    if len(frames) == 1:
        return frames[-1]
    last = frames[-1]
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        D = np.nanmedian(np.stack([f.depth_raw for f in frames]), 0)
    col = np.median(np.stack([f.color for f in frames]), 0).astype(np.uint8)
    fr = Frame(col, D, last.K, last.T, last.head, last.lift_m, last.stamp, n=sum(f.n for f in frames),
               lift_src=last.lift_src, disp_bias=last.disp_bias, arm_mask=last.arm_mask)
    fr.arm_spheres = getattr(last, "arm_spheres", None)
    return fr


def _same_pose(a, b, tol=0.005):
    return (abs(a.head[0] - b.head[0]) < tol and abs(a.head[1] - b.head[1]) < tol and abs(a.lift_m - b.lift_m) < 0.002
            and np.abs(a.T - b.T).max() < 0.005)


class StaleFrames(RuntimeError):
    pass


def _write_stale(last_ok, err):
    d = dict(last_ok or {"t_result": 0, "plates": []})
    d.update(stale=True, error=err, t_written=time.time())
    try:
        write_json_atomic(LATEST_PATH, d)
    except Exception:  # noqa: BLE001
        pass


def run_loop(a):
    """~1 Hz perception service. The ONLY head-camera consumer while it runs (gst udpsrc on 5002/5003: a second
    receiver would steal datagrams); others read ~/r1see/latest.json. Never commands anything (SHADOW backend, no
    r1ctl). Every cycle: grab (a.frames fused) -> desk + plates -> overlay -> latest.json + POST /overlay; timeline
    events only on notable changes. Frames whose receive time stops advancing (or whose image stops changing) for
    > STALE_S -> the RTP receivers are restarted (logged + one warn event)."""
    def log(*m):
        print(time.strftime("%H:%M:%S"), *m, file=sys.stderr, flush=True)

    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    poster = OverlayPoster()
    tracker = ChangeTracker()
    import collections  # noqa: PLC0415
    src, per = None, None
    hist = collections.deque(maxlen=max(1, a.frames))
    last_ok, seq, fails, reconnects = None, 0, 0, 0
    last_hash, same_hash = None, 0
    t_stats, n_cycles, t_cycle_sum = time.time(), 0, 0.0
    while not stop.is_set():
        if src is None:
            try:
                src = Source(a.iface)
                per = Perceiver(src, frames=a.frames, prior=None)
                log(f"camera receivers up (UDP 5002/5003), lift source: {src.lift_m()[1]}")
            except Exception as e:  # noqa: BLE001
                log(f"source start failed: {type(e).__name__}: {e}")
                src = None
                _write_stale(last_ok, f"source start failed: {e}")
                stop.wait(3.0)
                continue
        t0 = time.time()
        err = None
        try:
            fr = src.freshness()
            if fr["left_age_s"] is None or fr["left_age_s"] > STALE_S or fr["right_age_s"] is None \
                    or fr["right_age_s"] > STALE_S:
                raise StaleFrames(f"head frames not advancing (left age {fr['left_age_s']} s, right {fr['right_age_s']} s)")
            tm = {}
            tg = time.time()
            f1 = src.grab(1, gap=0.0)                 # one SGBM frame per cycle (~0.35 s on the NX) ...
            tm['grab'] = round(time.time() - tg, 3)
            if hist and not _same_pose(hist[-1], f1):
                hist.clear()                          # head / lift moved: start a new fusion window
            hist.append(f1)
            f = per.use(fuse_frames(list(hist)))      # ... fused over the last a.frames cycles at the same pose
            h = hash(f1.color[::8, ::8].tobytes())
            same_hash = same_hash + 1 if h == last_hash else 0
            last_hash = h
            if same_hash >= 3:
                raise StaleFrames("head image identical for 3 cycles (stuck decoder)")
            tg = time.time()
            r = analyse(per, f, want_counter=False)
            tm['analyse'] = round(time.time() - tg, 3)
            seq += 1
            pl = r["_plates_full"]
            dk = r["desk"]
            top = dk.get("plates_top") or {}
            title = (f"{len(pl)} plates · desk {top.get('used_h', '?')} m · head {f.head[0]:+.2f}/{f.head[1]:+.2f}"
                     f" · lift {f.lift_m * 2000:.0f}")
            tg = time.time()
            jpg = overlay(f.color, r, f, f"r1see loop #{seq} {time.strftime('%H:%M:%S')}")
            poster.post(jpg, title)
            tm['overlay'] = round(time.time() - tg, 3)
            out = {"t_result": time.time(), "t_frames": f.stamp, "iso": time.strftime("%Y-%m-%dT%H:%M:%S"), "seq": seq,
                   "stale": False, "error": None, "stale_after_s": STALE_S,
                   "head": {"pitch": _r(f.head[0]), "yaw": _r(f.head[1])},
                   "lift": {"height_state": round(f.lift_m * 2000, 2), "per_stage_m": round(f.lift_m, 4), "src": f.lift_src},
                   "floor_z_manip": round(f.floor_z, 4),
                   "desk": {"found": dk.get("found"),
                            "z_manip_used": None if top.get("used_h") is None else round(f.floor_z + top["used_h"], 4),
                            "height_above_floor_used": top.get("used_h"),
                            "height_above_floor_measured": _r(dk.get("height_above_floor_m")),
                            "top_source": top.get("source"), "synthetic_top": bool(dk.get("synthetic_top")),
                            "edge_x": _r(dk.get("edge_x")), "edge_yaw": _r(dk.get("edge_yaw")), "why": dk.get("why")},
                   "plates": [_plate_summary(p) for p in pl],
                   "camera": {"K": _public(f.K), "T_cam_to_manip_gl": _public(f.T), "disp_bias_px": f.disp_bias},
                   "frames": {**fr, "n_fused": f.n, "reconnects": reconnects},
                   "cycle_s": round(time.time() - t0, 3), "timing_s": tm, "overlay_post": {"ok": poster.ok, "fail": poster.fail}}
            write_json_atomic(LATEST_PATH, out)
            last_ok, fails = out, 0
            for m in tracker.update(out["plates"]):
                publish("perceive", m, title, level="info", jpeg=jpg)
            n_cycles += 1
            t_cycle_sum += out["cycle_s"]
            if time.time() - t_stats > 60:
                log(f"{n_cycles} cycles, mean {t_cycle_sum / n_cycles:.2f} s; {title}; overlay ok {poster.ok} "
                    f"fail {poster.fail} {poster.last_err or ''}")
                t_stats, n_cycles, t_cycle_sum = time.time(), 0, 0.0
        except StaleFrames as e:
            err, fails = str(e), 99
        except Exception as e:  # noqa: BLE001   (skewed pairs, old frames, ...)
            err = f"{type(e).__name__}: {e}"
            fails += 1
        if err:
            log(f"cycle failed: {err}")
            _write_stale(last_ok, err)
            if fails >= 5:
                reconnects += 1
                log(f"reconnecting the RTP receivers (#{reconnects})")
                publish("perceive", f"head camera receivers restarted (#{reconnects})", err, level="warn")
                try:
                    src.reconnect()
                except Exception as e2:  # noqa: BLE001
                    log(f"reconnect failed: {e2}; restarting the source")
                    try:
                        src.close()
                    except Exception:  # noqa: BLE001
                        pass
                    src = None
                fails, same_hash = 0, 0
                hist.clear()
        stop.wait(max(0.05, a.period - (time.time() - t0)))
    if src is not None:
        src.close()
    _write_stale(last_ok, "r1d-see loop stopped")
    log("loop stopped")
    return 0


def analyse(per, f, want_counter=True):
    dk = per.desk(f)
    pl = per.plates(f, dk)
    ct = per.counter(f) if want_counter else None
    return {"head": _r(f.head), "lift_m": round(f.lift_m, 4), "lift_src": f.lift_src, "n_frames": f.n,
            "desk": _public(dk), "plates": [_public(p) for p in pl], "rejected": per.last_rejected,
            "counter": _public(ct) if ct else None, "_plates_full": pl, "_counter_full": ct or {}}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--once", action="store_true", help="current view, no motion")
    g.add_argument("--scan", action="store_true", help="head scan via r1ctl (desk -> sink side -> back)")
    g.add_argument("--replay", metavar="DIR_OR_NPZ", help="offline on saved frames")
    g.add_argument("--loop", action="store_true", help="continuous ~1 Hz service (r1d-see): latest.json + /overlay")
    ap.add_argument("--period", type=float, default=1.0, help="--loop cycle period (s); a slow cycle delays the next")
    ap.add_argument("--frames", type=int, default=5, help="observations fused per look (temporal median depth)")
    ap.add_argument("--dump", metavar="DIR", help="save frames (npz) here")
    ap.add_argument("--out", metavar="DIR", default=str(Path(paths.R1SEE_DIR) / "out"), help="overlay JPEGs + JSON")
    ap.add_argument("--no-ev", action="store_true", help="do not publish to the dashboard")
    ap.add_argument("--iface", default=os.environ.get("R1D_IFACE", "eth10"))
    a = ap.parse_args()
    if a.loop:
        if "--frames" not in " ".join(sys.argv):
            a.frames = 3
        return run_loop(a)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    tag = time.strftime("%Y%m%d_%H%M%S")
    report, flush = {"tag": tag}, None

    if a.replay:
        rect = None
        try:
            from ea.r1d.vendor_real_rgbd import StereoRectifier  # noqa: PLC0415
            rect = StereoRectifier.load()
        except Exception:  # noqa: BLE001
            try:                     # laptop dev copy of the s5 adapter + site_head_stereo.json
                sys.path.append(str(Path(__file__).resolve().parent / "_s5src"))
                from vendor_real_rgbd import StereoRectifier  # noqa: PLC0415
                rect = StereoRectifier.load(Path(__file__).resolve().parent / "_s5src/site_head_stereo.json")
            except Exception:  # noqa: BLE001
                print("WARNING: no rectifier: old-format captures keep the streamed colour grid", file=sys.stderr)
        npz_files = sorted(Path(a.replay).glob("*.npz")) if Path(a.replay).is_dir() else [Path(a.replay)]
        per = Perceiver(None, prior=None)          # in-memory prior across the replayed frames
        report["looks"] = []
        for p in npz_files:
            f = per.use(Frame.load(p, rect))
            r = analyse(per, f)
            jpg = overlay(f.color, r, f, f"replay {p.name}")
            (out / f"{tag}_{p.stem}.jpg").write_bytes(jpg)
            report["looks"].append({"file": str(p), **{k: v for k, v in r.items() if not k.startswith("_")}})
        print(json.dumps(report, indent=1, default=_public))
        return 0

    # the DDS / SDK libraries print to fd 1 ("[Reader] take sample error"): keep stdout clean for the JSON
    sys.stdout.flush()
    fd_out = os.dup(1)
    os.dup2(2, 1)
    try:
        src = Source(a.iface)
    except Exception:
        os.dup2(fd_out, 1)
        raise
    try:
        per = Perceiver(src, frames=a.frames)
        if a.once:
            ctl = None
            try:
                from ..client import R1C  # noqa: PLC0415
                ctl = R1C()
            except Exception:  # noqa: BLE001
                pass
            f = per.grab(ctl=ctl)
            r = analyse(per, f)
            report.update({k: v for k, v in r.items() if not k.startswith("_")})
            jpg = overlay(f.color, r, f, f"r1see --once {tag}")
            (out / f"{tag}_once.jpg").write_bytes(jpg)
            if a.dump:
                Path(a.dump).mkdir(parents=True, exist_ok=True)
                f.save(Path(a.dump) / f"{tag}_once.npz")
            if not a.no_ev:
                pl = r["plates"]
                det = "; ".join(f"{p['color']} r{1000 * p['radius_m']:.0f}mm @({p['center_manip'][0]:.3f},{p['center_manip'][1]:+.3f})"
                                for p in pl)
                flush = publish("perceive", f"{len(pl)} plates" + (f", desk {r['desk']['height_above_floor_m']:.3f} m" if r["desk"].get("found") else ""),
                                det, level="ok" if len(pl) == 3 else "warn", jpeg=jpg)
        else:
            from ..client import R1C  # noqa: PLC0415
            c = R1C()
            looks, yaw = per.look_around(c)
            report["yaw_check"] = yaw
            report["looks"] = []
            for lk in looks:
                f = lk["_frame"]
                jpg = overlay(f.color, {"plates": lk["plates"], "_plates_full": lk["_plates_full"], "desk": lk["desk"],
                                        "_counter_full": lk["_counter_full"]}, f, f"r1see scan {lk['look']} head {lk['head_meas']}")
                (out / f"{tag}_{lk['look']}.jpg").write_bytes(jpg)
                if a.dump:
                    Path(a.dump).mkdir(parents=True, exist_ok=True)
                    f.save(Path(a.dump) / f"{tag}_{lk['look']}.npz")
                report["looks"].append({k: v for k, v in lk.items() if not k.startswith("_")})
                if not a.no_ev:
                    ct = lk["counter"] or {}
                    flush = publish("perceive", f"look {lk['look']}: {len(lk['plates'])} plates, counter "
                                    f"{'yes' if ct.get('found') else 'no'}, sink {'yes' if ct.get('sink') else 'no'}",
                                    json.dumps({"head": lk["head_meas"], "sink": ct.get("sink"), "free_spot": ct.get("free_spot")}),
                                    jpeg=jpg)
        report["sent_total"] = src.sent
    finally:
        src.close()
        sys.stdout.flush()
        os.dup2(fd_out, 1)
    if flush:
        flush(3.0)
    (out / f"{tag}.json").write_text(json.dumps(report, indent=1, default=_public))
    print(json.dumps(report, indent=1, default=_public))
    return 0


if __name__ == "__main__":
    sys.exit(main())
