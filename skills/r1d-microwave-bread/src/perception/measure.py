"""Measure the microwave, its door and the plate by fitting their known shapes (config/scene.yaml) to the head image.

Depth is not used. A fit that cannot stand behind its answer raises Fail ("not_found" or "bad_fit") rather than guess.
  microwave(ctx, pixels=None) -> (x, y, yaw): the microwave's pose in the world; writes the record "microwave".
  door_deg(ctx, at) -> float | None: how far open the door is (degrees); None when the image does not show it.
  plate(ctx, pixels=None, support_z=None) -> (x, y, z): the plate rim's centre in the world; writes the record "plate".
  held_plate(ctx, arm, centre, ahead_m): how the plate in a hand hangs, for levelling it.
fit_microwave, fit_door, fit_plate and fit_held_plate do the same on one image, given the tuned values.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

import cv2
import numpy as np

from steps import scene as known
from steps.runtime import Fail, SkillContext

SCENE = "microwave_worktop"
MICROWAVE, PLATE = "locate-microwave", "locate-plate"   # config/steps.yaml sections the fits read

# How the image is read: part of the method, not tuned per robot.
BLUR_PX = 1.0            # smoothing before edge search, against JPEG blocks (px)
STEP_PX = 0.5            # sample spacing along a profile across an edge (px)
SAMPLE_M = 0.01          # spacing of the outline's points (m)
END_GAP_M = 0.02         # no points this near an edge's end, where a profile runs into the corner (m)
SHUT_DEG = 3.0           # a door less open than this is fitted as shut (deg)
BAR_STEP_DEG = 2.5       # step of the door angle search by the bar (deg)
BAR_MIN = 0.25           # bar score below which the bar says nothing of the angle (wide-open door: bar edge-on)
PANEL_SHOWS_DEG = 20.0   # above this an open door's upper and lower ends must be found (deg)
DOOR_ACROSS_PX = 30.0    # least door panel width for its free end to stand in for its upper and lower ends (px)
LOW_EYE_M = 0.25         # camera height above the worktop below which the front's lower edge cannot show (m)
# A wide-open door's bar can score as shut, so its own edges scoring WIDE_MIN at WIDE_FROM_DEG or more decide.
WIDE_FROM_DEG = 60.0
WIDE_MIN = 0.5
REACHES_PX = (10.0, 7.0, 5.0, 3.0, 3.0, 3.0)   # search range across an edge, per fit round (px)
DOOR_ENDS_M = 0.015      # search range for the door's upper and lower ends around their measured place (m)
ROUGH_PX = (2.0, 4.0, 7.0)                     # rough search: offsets to each side of an edge (px)
FACE_PX = 8.0            # a front edge with its side or top face in view counts only if that face shows this wide (px)
MIN_DEPTH_M = 0.30       # assumed least body depth, which is not measured (m)
LUMA = np.array([0.299, 0.587, 0.114], np.float32)
GROUPS = ("bottom", "left", "right", "top", "bar", "opening", "door", "rim", "panel")
# A robot part or held object that may block the head camera (own_parts): segment ends in the world, and a radius.
Capsule = Tuple[Sequence[float], Sequence[float], float]
ARM_R, HAND_R = 0.05, 0.055   # radius about the arm links, and about the hand from wrist to fingertips (m)
OWN_MARGIN_PX = 4.0           # edges this near a part are skipped too: their profile runs into it (px)
_G = {name: i for i, name in enumerate(GROUPS)}


def _scene() -> known.Scene:
    return known.load(SCENE)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---- the camera -------------------------------------------------------------------------------------
class View:
    """A camera image ready for fitting: projects world points to pixels, hiding those behind occluders (own_parts)."""

    def __init__(self, frame: Any, occluders: Optional[Sequence[Capsule]] = None):
        if frame.K is None or frame.T_world_cam is None:
            raise Fail("no_calibration", f"camera {frame.camera} is not calibrated, so nothing can be measured in its image")
        self.frame = frame
        T = np.asarray(frame.T_world_cam, float)
        self.R, self.eye = T[:3, :3], T[:3, 3]
        self.K = np.asarray(frame.K, float)
        dist = frame.dist or {}
        self.fisheye = dist.get("model", "pinhole") == "fisheye"
        self.coeffs = ([float(c) for c in dist.get("coeffs") or []] + [0.0] * 8)[:8]
        self.h, self.w = frame.rgb.shape[:2]
        self.rgb = cv2.GaussianBlur(frame.rgb.astype(np.float32), (0, 0), BLUR_PX)
        self.grey = self.rgb @ LUMA
        self._soft: Dict[float, np.ndarray] = {}
        self._tint: Optional[np.ndarray] = None
        # Beyond where the distorted radius stops growing, far-off points would fold back into the image.
        r = np.linspace(0.0, 12.0, 2401)
        grows = np.diff(self._distorted_radius(r)) > 0
        self.r_max = float(r[1:][~grows][0]) if not grows.all() else float("inf")
        self.occ: Optional[np.ndarray] = None
        if occluders:
            self.occ = self._occlusion(occluders)

    def _occlusion(self, parts: Sequence[Capsule]) -> np.ndarray:
        """Per pixel, the camera-z depth (m) of the nearest part, inf where none; parts drawn OWN_MARGIN_PX wider."""
        centres, radii = [], []
        for a, b, r in parts:
            a, b = np.asarray(a, float), np.asarray(b, float)
            n = max(2, int(math.ceil(float(np.linalg.norm(b - a)) / (0.5 * r))) + 1)
            centres += [a + (b - a) * t for t in np.linspace(0.0, 1.0, n)]
            radii += [float(r)] * n
        C, rad = np.array(centres), np.array(radii)
        pc = (C - self.eye) @ self.R
        uv, _ = self.pixels(C)
        rim, _ = self.pixels(C + rad[:, None] * self.R[:, 0])        # each ball's edge, square to the camera axis
        px = np.linalg.norm(rim - uv, axis=1) + OWN_MARGIN_PX
        occ = np.full((self.h, self.w), np.inf, np.float32)
        lens = (pc[:, 0] ** 2 + pc[:, 1] ** 2) / np.maximum(pc[:, 2], 1e-6) ** 2 < self.r_max ** 2
        for i in np.argsort(-pc[:, 2]):
            if pc[i, 2] < 0.05 or not lens[i] or not np.isfinite(px[i]):
                continue
            u, v = (int(round(float(np.clip(x, -10000, 10000)))) for x in uv[i])
            cv2.circle(occ, (u, v), int(math.ceil(min(px[i], 10000.0))), float(pc[i, 2] - rad[i]), -1)
        return occ

    def _distorted_radius(self, r: np.ndarray) -> np.ndarray:
        k = self.coeffs
        if self.fisheye:
            th = np.arctan(r)
            return th * (1 + k[0] * th ** 2 + k[1] * th ** 4 + k[2] * th ** 6 + k[3] * th ** 8)
        r2 = r * r
        den = 1 + k[5] * r2 + k[6] * r2 ** 2 + k[7] * r2 ** 3
        return np.where(den > 1e-9, r * (1 + k[0] * r2 + k[1] * r2 ** 2 + k[4] * r2 ** 3) / np.maximum(den, 1e-9), -1.0)

    def pixels(self, points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """World points (..., 3) to pixels (..., 2), and which of them the image shows."""
        points = np.asarray(points, float)
        pc = (points.reshape(-1, 3) - self.eye) @ self.R
        z = np.maximum(pc[:, 2], 1e-6)
        x, y = pc[:, 0] / z, pc[:, 1] / z
        r2 = x * x + y * y
        k = self.coeffs
        if self.fisheye:
            r = np.sqrt(np.maximum(r2, 1e-18))
            scale = self._distorted_radius(r) / r
            xd, yd = x * scale, y * scale
        else:
            radial = (1 + k[0] * r2 + k[1] * r2 ** 2 + k[4] * r2 ** 3) / (1 + k[5] * r2 + k[6] * r2 ** 2 + k[7] * r2 ** 3)
            xd = x * radial + 2 * k[2] * x * y + k[3] * (r2 + 2 * x * x)
            yd = y * radial + k[2] * (r2 + 2 * y * y) + 2 * k[3] * x * y
        uv = np.stack([self.K[0, 0] * xd + self.K[0, 2], self.K[1, 1] * yd + self.K[1, 2]], axis=1)
        seen = ((pc[:, 2] > 0.05) & (r2 < self.r_max ** 2) & (uv[:, 0] >= 0) & (uv[:, 0] <= self.w - 1) & (uv[:, 1] >= 0)
                & (uv[:, 1] <= self.h - 1))
        if self.occ is not None:   # behind the robot's own arm, or the plate in its hand
            at = np.nan_to_num(np.rint(uv), nan=0.0, posinf=0.0, neginf=0.0)
            iu, iv = np.clip(at[:, 0], 0, self.w - 1).astype(int), np.clip(at[:, 1], 0, self.h - 1).astype(int)
            seen &= ~(pc[:, 2] > self.occ[iv, iu])
        return uv.reshape(*points.shape[:-1], 2), seen.reshape(points.shape[:-1])

    def ray(self, u: float, v: float) -> Optional[np.ndarray]:
        """The direction a pixel looks in, in the world (unit); None where the lens model does not reach."""
        from perception.frames import undistort_point
        xy = undistort_point(self.K, self.frame.dist, float(u), float(v))
        if xy is None:
            return None
        d = self.R @ np.array([xy[0], xy[1], 1.0])
        return d / np.linalg.norm(d)

    def on_plane(self, u: float, v: float, z: float) -> Optional[np.ndarray]:
        """Where a pixel's ray meets the level plane at height z; None when it runs nearly level or away from it."""
        d = self.ray(u, v)
        if d is None or abs(d[2]) < 1e-6:
            return None
        s = (z - self.eye[2]) / d[2]
        return self.eye + s * d if 0.0 < s < 4.0 else None

    def read(self, image: np.ndarray, uv: np.ndarray) -> np.ndarray:
        """The image's values at sub-pixel positions (..., 2), bilinearly interpolated."""
        at = np.asarray(uv, np.float32)
        flat = at.reshape(-1, 2)
        n, wide = len(flat), 4096                     # remap takes maps of fewer than 32768 rows and columns
        pad = (-n) % wide
        maps = np.concatenate([flat, np.zeros((pad, 2), np.float32)]).reshape(-1, wide, 2)
        out = cv2.remap(image, np.ascontiguousarray(maps[..., 0]), np.ascontiguousarray(maps[..., 1]), cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_REPLICATE)
        return out.reshape(-1, *image.shape[2:])[:n].reshape(*at.shape[:-1], *image.shape[2:])

    def tint(self) -> np.ndarray:
        """Colour features (H x W x 3): two shadow-invariant colour ratios, and the brightness at a quarter weight."""
        if self._tint is None:
            r, g, b = self.rgb[..., 0], self.rgb[..., 1], self.rgb[..., 2]
            total = r + g + b + 90.0
            self._tint = np.stack([255.0 * (r - g) / total, 255.0 * (b - (r + g) / 2) / total, (r + g + b) / 12.0], axis=-1).astype(np.float32)
        return self._tint

    def soft(self, sigma_px: float) -> np.ndarray:
        """The grey image smoothed further, for the rough search."""
        if sigma_px not in self._soft:
            self._soft[sigma_px] = cv2.GaussianBlur(self.grey, (0, 0), sigma_px)
        return self._soft[sigma_px]


def head_toward(frame: Any, point: Sequence[float], joints: Mapping[str, float], limits: Mapping[str, Tuple[float, float]],
                least_deg: float = 0.0) -> Dict[str, float]:
    """look_at arguments {"pitch_deg", "yaw_deg"} that centre a world point in the head image (+pitch down, +yaw
    left), kept 1 degree inside the limits; {} when uncalibrated or neither angle changes by least_deg."""
    if frame.K is None or frame.T_world_cam is None:
        return {}
    T = np.asarray(frame.T_world_cam, float)
    pc = (np.asarray(point, float) - T[:3, 3]) @ T[:3, :3]
    if pc[2] <= 0.05:
        return {}
    turn = {"head_pitch": math.atan2(pc[1], math.hypot(pc[0], pc[2])), "head_yaw": -math.atan2(pc[0], pc[2])}
    out: Dict[str, float] = {}
    changed = False
    for joint, key in (("head_pitch", "pitch_deg"), ("head_yaw", "yaw_deg")):
        if joint not in limits:
            continue
        lo, hi = limits[joint]
        to = min(max(joints.get(joint, 0.0) + turn[joint], lo + math.radians(1.0)), hi - math.radians(1.0))
        changed = changed or abs(math.degrees(to - joints.get(joint, 0.0))) >= least_deg
        out[key] = round(math.degrees(to), 1)
    return out if changed else {}


# ---- what a known shape shows -----------------------------------------------------------------------
@dataclass(frozen=True)
class _Outline:
    """Points along a shape's edges, in its own frame. D: unit direction to the edge's dark side; ridge: a light line
    (the bar), not a step; either: dark side unknown; door: turns with the door; when: which door face must show."""
    P: np.ndarray
    D: np.ndarray
    group: np.ndarray
    ridge: np.ndarray
    door: np.ndarray
    when: np.ndarray
    either: np.ndarray


def _run(a: Sequence[float], b: Sequence[float], gap: float = END_GAP_M) -> np.ndarray:
    a, b = np.asarray(a, float), np.asarray(b, float)
    length = float(np.linalg.norm(b - a))
    n = max(int((length - 2 * gap) / SAMPLE_M) + 1, 0)
    if n == 0:
        return np.zeros((0, 3))
    t = (gap + (length - 2 * gap - (n - 1) * SAMPLE_M) / 2 + SAMPLE_M * np.arange(n)) / length
    return a + t[:, None] * (b - a)


@lru_cache(maxsize=4)
def _microwave_outline(open_: bool) -> _Outline:
    """The microwave's edges with the door shut, or open (the door given as if shut: _placed turns it)."""
    mw = _scene().microwave
    parts: List[Tuple[np.ndarray, Sequence[float], str, bool, bool, int, bool]] = []

    def add(a: Sequence[float], b: Sequence[float], dark: Sequence[float], group: str, ridge: bool = False, door: bool = False,
            when: int = 0, gap: float = END_GAP_M, either: bool = False) -> None:
        parts.append((_run(a, b, gap), dark, group, ridge, door, when, either))
    z0, z1, t = mw.bottom_z, mw.top_z, mw.door_thickness
    add([0, mw.right, z0], [0, mw.left, z0], [0, 0, 1], "bottom", gap=SAMPLE_M)
    add([0, mw.right, z1], [0, mw.left, z1], [0, 0, -1], "top", gap=SAMPLE_M)
    if open_:
        ol, orr, f, c, x = mw.opening_left, mw.opening_right, mw.floor_z, mw.opening_top_z, mw.opening_x
        add([x, orr, f], [x, ol, f], [0, 0, -1], "opening", either=True)
        add([x, orr, c], [x, ol, c], [0, 0, 1], "opening", either=True)
        add([x, ol, f], [x, ol, c], [0, 1, 0], "opening", either=True)
        add([x, orr, f], [x, orr, c], [0, -1, 0], "opening", either=True)
        # The door's free end (as if shut): its outer-face corner (when 1, 2) and inner-face corner (3, 4).
        d0, d1 = mw.door_bottom_z, mw.door_top_z
        lo, hi = d0 + 2 * END_GAP_M, d1 - 2 * END_GAP_M
        add([0, mw.door_right, lo], [0, mw.door_right, hi], [0, 1, 0], "door", door=True, when=1)
        add([0, mw.door_right, lo], [0, mw.door_right, hi], [1, 0, 0], "door", door=True, when=2)
        add([t, mw.door_right, lo], [t, mw.door_right, hi], [0, 1, 0], "door", door=True, when=3)
        add([t, mw.door_right, lo], [t, mw.door_right, hi], [-1, 0, 0], "door", door=True, when=4)
        # The door's upper and lower ends (when 5: outer face, 6: inner): confirm it is open; the fit hardly uses them.
        for x, when in ((0, 5), (t, 6)):
            add([x, mw.door_right, d0], [x, mw.door_left, d0], [0, 0, 1], "panel", door=True, when=when, gap=2 * END_GAP_M)
            add([x, mw.door_right, d1], [x, mw.door_left, d1], [0, 0, -1], "panel", door=True, when=when, gap=2 * END_GAP_M)
    add([0, mw.left, z0], [0, mw.left, z1], [0, -1, 0], "left")
    add([0, mw.right, z0], [0, mw.right, z1], [0, 1, 0], "right")
    add([mw.bar[0], mw.bar[1], mw.bar_z[0]], [mw.bar[0], mw.bar[1], mw.bar_z[1]], [0, 1, 0], "bar", ridge=True, door=True, gap=0.03)
    n = [len(p[0]) for p in parts]

    def col(i: int, kind: Any = None) -> np.ndarray:
        return np.concatenate([np.full(k, p[i]) for p, k in zip(parts, n, strict=True)])
    return _Outline(P=np.concatenate([p[0] for p in parts]), D=np.concatenate([np.tile(np.asarray(p[1], float), (k, 1)) for p, k in zip(parts, n, strict=True)]),
                    group=np.concatenate([np.full(k, _G[p[2]]) for p, k in zip(parts, n, strict=True)]), ridge=col(3), door=col(4), when=col(5), either=col(6))


def _turned(xy: np.ndarray, about: np.ndarray, angle: np.ndarray) -> np.ndarray:
    """Points (C, N, 2) turned about a point by an angle each (C,), counterclockwise seen from above."""
    c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]
    v = xy - about
    return about + np.stack([c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]], axis=-1)


def _placed(o: _Outline, poses: np.ndarray, eye: np.ndarray, f_px: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The outline at each pose (C, 4: x, y, yaw, door deg): world points (C, N, 3), dark sides, and a usable mask."""
    mw = _scene().microwave
    poses = np.atleast_2d(np.asarray(poses, float))
    C, N = len(poses), len(o.P)
    P = np.broadcast_to(o.P, (C, N, 3)).copy()
    D = np.broadcast_to(o.D, (C, N, 3)).copy()
    swing = -np.radians(poses[:, 3])                              # the door opens clockwise seen from above
    if o.door.any():
        P[:, o.door, :2] = _turned(P[:, o.door, :2], mw.hinge, swing)
        D[:, o.door, :2] = _turned(D[:, o.door, :2], np.zeros(2), swing)
    # the camera in the microwave's frame
    c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
    dx, dy = eye[0] - poses[:, 0], eye[1] - poses[:, 1]
    cam = np.stack([c * dx + s * dy, -s * dx + c * dy, np.full(C, eye[2])], axis=1)
    g = o.group[None, :]
    expect = np.ones((C, N), bool)
    # Skip a front edge where the face beyond it shows narrow: that face's far border would pass for the edge.
    def narrow(over: np.ndarray) -> np.ndarray:    # over: how far the camera is beyond the face's plane
        wide = np.abs(np.arctan2(over, -cam[:, 0]) - np.arctan2(over, MIN_DEPTH_M - cam[:, 0])) * f_px
        return ((over > -0.01) & (wide < FACE_PX))[:, None]
    expect &= ~((g == _G["left"]) & narrow(cam[:, 1] - mw.left))
    expect &= ~((g == _G["right"]) & narrow(mw.right - cam[:, 1]))
    expect &= ~((g == _G["top"]) & narrow(cam[:, 2] - mw.top_z))
    expect &= cam[:, 0:1] < -0.05                                 # from in front of it only
    open_ = poses[:, 3] >= SHUT_DEG
    if open_.any():
        # the camera, with the door turned back shut
        back = np.concatenate([_turned(cam[:, None, :2], mw.hinge, -swing)[:, 0], cam[:, 2:3]], axis=1)
        outer, inner, end = back[:, 0:1] < 0.0, back[:, 0:1] > mw.door_thickness, back[:, 1:2] < mw.door_right
        w = o.when[None, :]
        expect &= ~((w == 1) & ~(outer & ~end)) & ~((w == 2) & ~(end & ~outer))
        expect &= ~((w == 3) & ~(inner & ~end)) & ~((w == 4) & ~(end & ~inner))
        expect &= ~((w == 5) & ~outer) & ~((w == 6) & ~inner)
        expect &= ~((w >= 5) & (o.D[None, :, 2] < 0) & (cam[:, 2:3] > mw.door_top_z - 0.02))  # upper end: from below
        Q = P.copy()
        Q[..., :2] = _turned(P[..., :2], mw.hinge, -swing)
        lo = np.array([0.0, mw.door_right, mw.door_bottom_z]) + 0.002
        hi = np.array([mw.door_thickness, mw.door_left, mw.door_top_z]) - 0.002
        d = Q - back[:, None, :]
        d = np.where(np.abs(d) < 1e-9, 1e-9, d)
        t1, t2 = (lo - back[:, None, :]) / d, (hi - back[:, None, :]) / d
        enter, leave = np.minimum(t1, t2).max(axis=2), np.maximum(t1, t2).min(axis=2)
        expect &= ~((leave >= np.maximum(enter, 0.0)) & (enter <= 0.98) & open_[:, None])  # behind the door's panel
    # The bar shows as a light line only against the door's dark face, not seen past an open door's end.
    if o.ridge.any():
        back = np.concatenate([_turned(cam[:, None, :2], mw.hinge, -swing)[:, 0], cam[:, 2:3]], axis=1)
        reach_ = np.where(np.abs(mw.bar[0] - back[:, 0]) < 1e-6, 1e-6, mw.bar[0] - back[:, 0])
        lands = mw.bar[1] + (mw.bar[1] - back[:, 1]) * (0.0 - mw.bar[0]) / reach_  # sight line meets outer face
        behind_bar = (back[:, 0] < mw.bar[0] - 0.02) & (lands > mw.door_right + 0.01) & (lands < mw.door_left - 0.01)
        expect &= ~(o.ridge[None, :] & ~behind_bar[:, None])
    cw, sw = c[:, None], s[:, None]
    Pw = np.stack([poses[:, 0:1] + cw * P[..., 0] - sw * P[..., 1], poses[:, 1:2] + sw * P[..., 0] + cw * P[..., 1], P[..., 2]], axis=-1)
    Dw = np.stack([cw * D[..., 0] - sw * D[..., 1], sw * D[..., 0] + cw * D[..., 1], D[..., 2]], axis=-1)
    if o.ridge.any():   # the bar is round: search across the line of sight, whichever way the door turned it
        sight = Pw[:, o.ridge, :2] - eye[:2]
        across = np.stack([-sight[..., 1], sight[..., 0]], axis=-1) / np.maximum(np.linalg.norm(sight, axis=-1, keepdims=True), 1e-9)
        Dw[:, o.ridge, :2], Dw[:, o.ridge, 2] = across, 0.0
    return Pw, Dw, expect


@lru_cache(maxsize=2)
def _rim_outline(radius: float) -> _Outline:
    """Points on the plate rim's circle about its centre, the dark side inward."""
    n = int(2 * math.pi * radius / SAMPLE_M)
    a = 2 * math.pi * np.arange(n) / n
    ring = np.stack([np.cos(a), np.sin(a), np.zeros(n)], axis=1)
    return _Outline(P=radius * ring, D=-ring, group=np.full(n, _G["rim"]), ridge=np.zeros(n, bool), door=np.zeros(n, bool),
                    when=np.zeros(n, int), either=np.zeros(n, bool))


def _rim_placed(o: _Outline, centres: np.ndarray, eye: np.ndarray, window: Optional[Tuple[Sequence[float], np.ndarray, np.ndarray]] = None
                ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The rim at each world centre (C, 3), using only its far half (the near half shows the plate's wall); with
    window (a Window), only points seen through the microwave's opening."""
    centres = np.atleast_2d(np.asarray(centres, float))
    Pw = centres[:, None, :] + o.P[None, :, :]
    Dw = np.broadcast_to(o.D, Pw.shape)
    away = centres[:, :2] - eye[:2]
    away = away / np.maximum(np.linalg.norm(away, axis=1, keepdims=True), 1e-9)
    expect = (o.P[None, :, :2] * away[:, None, :]).sum(axis=2) > 0.15 * float(np.linalg.norm(o.P[0, :2]))
    if window is not None:
        expect = expect & _through(window, eye, Pw)
    return Pw, Dw, expect


# ---- matching and solving ---------------------------------------------------------------------------
def _normals(view: View, P: np.ndarray, D: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Each point's pixel, whether it is seen, the unit image direction to its dark side, and pixels per meter there."""
    uv, seen = view.pixels(P)
    uv2, _ = view.pixels(P + 0.01 * D)
    n = uv2 - uv
    length = np.linalg.norm(n, axis=-1, keepdims=True)
    return uv, seen & (length[..., 0] > 1e-3), n / np.maximum(length, 1e-9), length[..., 0] / 0.01


def _match(view: View, image: np.ndarray, uv: np.ndarray, normal: np.ndarray, ridge: np.ndarray, width_px: np.ndarray, reach: float,
           either: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
    """Per point, the offset along its normal (px) to the edge the image shows, and that edge's strength (grey levels);
    a ridge is a light bar width_px across."""
    off, strength = np.zeros(len(uv)), np.zeros(len(uv))
    window_of = lambda s: np.exp(-0.5 * (s / (0.6 * reach)) ** 2)

    def peak(resp: np.ndarray, s: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        i = np.arange(len(resp))
        j = np.clip(np.argmax(resp * window_of(s), axis=1), 1, len(s) - 2)
        a, b, c = resp[i, j - 1], resp[i, j], resp[i, j + 1]
        den = a - 2 * b + c
        shift = np.where(den < -1e-9, 0.5 * (a - c) / np.where(den < -1e-9, den, -1.0), 0.0).clip(-1, 1)
        return j, s[j] + shift * STEP_PX, b
    steps = np.flatnonzero(~ridge)
    if len(steps):
        s = np.arange(-reach, reach + STEP_PX / 2, STEP_PX)
        profile = view.read(image, uv[steps][:, None, :] + s[None, :, None] * normal[steps][:, None, :])
        resp = np.zeros_like(profile)
        resp[:, 1:-1] = -(profile[:, 2:] - profile[:, :-2]) / (2 * STEP_PX)
        any_way = np.zeros(len(steps), bool) if either is None else either[steps]
        resp = np.where(any_way[:, None], np.abs(resp), resp)
        j, off[steps], _ = peak(resp, s)
        i, k = np.arange(len(steps)), int(round(2 / STEP_PX))
        drop = profile[i, np.maximum(j - k, 0)] - profile[i, np.minimum(j + k, len(s) - 1)]
        strength[steps] = np.where(any_way, np.abs(drop), drop)
    bars = np.flatnonzero(ridge)
    if len(bars):
        beyond = np.clip(0.5 * width_px[bars] + 1.5, 2.0, 12.0)            # from the bar's middle to just past its side
        k = np.round(beyond / STEP_PX).astype(int)
        far = reach + float(beyond.max())
        s = np.arange(-far, far + STEP_PX / 2, STEP_PX)
        profile = view.read(image, uv[bars][:, None, :] + s[None, :, None] * normal[bars][:, None, :])
        i, j = np.arange(len(bars))[:, None], np.arange(len(s))[None, :]
        sides = np.maximum(profile[i, np.clip(j - k[:, None], 0, len(s) - 1)], profile[i, np.clip(j + k[:, None], 0, len(s) - 1)])
        resp = np.where(np.abs(s)[None, :] <= reach, profile - sides, -1e9)
        _, off[bars], strength[bars] = peak(resp, s)
    return off, strength


@dataclass
class Fit:
    """A fit's result, with its own quality estimates."""
    p: np.ndarray                      # the fitted values
    found: int = 0                     # outline points whose edge was found
    share: float = 0.0                 # found, as a share of those that should show
    rms_px: float = 99.0
    out: float = 0.0                   # share of outline points not dark just inside
    err_m: float = 9.0                 # estimated position error (m)
    err_deg: float = 99.0              # estimated heading error (deg)
    err: Optional[np.ndarray] = None   # estimated error of each fitted value
    groups: Dict[str, Dict[str, float]] = field(default_factory=dict)
    door_deg: Optional[float] = None   # microwave: door angle found (deg); None when the image does not say
    rough: Optional[str] = None        # plate: why only the likeliest place was given (likeliest_plate)

    def brief(self) -> Dict[str, Any]:
        return {"points": self.found, "share": round(self.share, 2), "rms_px": round(self.rms_px, 2), "out": round(self.out, 2),
                "edges": {k: [int(v["found"]), int(v["expected"]), round(v["off_px"], 2)] for k, v in self.groups.items()},
                **({"rough": self.rough} if self.rough else {})}


# model(values (C, n)) -> points (C, N, 3), dark sides, usable (C, N), extra slack per point (N, px; inf: checks only).
Model = Callable[[np.ndarray], Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]


def _solve(view: View, image: np.ndarray, o: _Outline, model: Model, p0: Sequence[float], free: Sequence[int], contrast: float, bias_px: float,
           reaches: Sequence[float] = REACHES_PX, bounds: Optional[Dict[int, Tuple[float, float]]] = None) -> Fit:
    """Move p[free] until the outline lies on the image's edges; the Fit has found == 0 when it lost the image."""
    p = np.array(p0, float)
    steps = [1e-3 if k < 2 else (1e-3 if k == 2 else 0.1) for k in free]     # m, m, rad, door deg
    bar_m = 2 * _scene().microwave.bar_radius
    for it, reach in enumerate(list(reaches) + [reaches[-1]]):
        last = it == len(reaches)
        both = np.tile(p, (len(free) + 1, 1))
        for c, (k, h) in enumerate(zip(free, steps, strict=True)):
            both[c + 1, k] += h
        Ps, Ds, expects, slack = model(both)
        P, D, expect = Ps[0], Ds[0], expects[0]
        uv, seen, n, scale = _normals(view, P, D)
        shown = expect & seen
        idx = np.flatnonzero(shown & np.isfinite(slack))
        if len(idx) < 6:
            return Fit(p)
        off, strength = _match(view, image, uv[idx], n[idx], o.ridge[idx], scale[idx] * bar_m, reach, o.either[idx])
        loose_ = np.flatnonzero(slack[idx] > 0)
        if len(loose_):     # an edge that may lie farther off is looked for farther off
            k = idx[loose_]
            off[loose_], strength[loose_] = _match(view, image, uv[k], n[k], o.ridge[k], scale[k] * bar_m, reach + float(slack[k].max()), o.either[k])
        ok = (strength >= contrast) & (np.abs(off) < reach + slack[idx] - 1.0)
        got = idx[ok]
        if len(got) < max(6, len(free) + 3):
            return Fit(p)
        moved = view.pixels(Ps[1:, got])[0]                                # (free, got, 2)
        J = (((moved - uv[got][None]) * n[got][None]).sum(axis=2) / np.asarray(steps)[:, None]).T
        r = off[ok]
        loose = bias_px + slack[got]                # how far off each point's edge may be read
        trust = (bias_px / loose) ** 2
        spread = max(1.4826 * float(np.median(np.abs(r - np.median(r)))), 0.3)
        if reach > reaches[-1]:    # far from the answer every point pulls, the far ones less
            w = np.minimum(1.0, 1.5 * spread / np.maximum(np.abs(r), 1e-9))
        else:                      # near it, a point far off the rest is on something else and does not pull
            w = np.clip(1.0 - (r / (max(3.0 * spread, 1.0) + slack[got])) ** 2, 0.0, None) ** 2
        used = w > 0.05
        w = w * trust
        H = J.T @ (J * w[:, None])
        H += 1e-6 * np.diag(np.diag(H)) + 1e-12 * np.eye(len(free))
        Hinv = np.linalg.inv(H)
        if not last:
            step = Hinv @ (J.T @ (w * r))
            for c, k in enumerate(free):
                p[k] += step[c]
                if bounds and k in bounds:
                    p[k] = min(max(p[k], bounds[k][0]), bounds[k][1])
            continue
        rms = float(np.sqrt(np.sum(w * r * r) / max(np.sum(w), 1e-9)))
        groups: Dict[str, Dict[str, float]] = {}
        var = 4.0 * np.diag(Hinv) * max(rms, 0.2) ** 2
        gg = o.group[got]
        for gi in np.unique(o.group[idx]):
            m = gg == gi
            groups[GROUPS[gi]] = {"expected": int((o.group[idx] == gi).sum()), "found": int((m & used).sum()), "near": int(m.sum()),
                                  "slack_px": float(slack[got][m].mean()) if m.any() else 0.0,
                                  "off_px": float(np.sum(w[m] * r[m]) / max(np.sum(w[m]), 1e-9)) if (m & used).any() else 0.0}
            if (m & used).any():   # add the error if this whole edge were off by as much as it may be
                var += (Hinv @ (J[m].T @ (w[m] * loose[m]))) ** 2
        err = np.sqrt(var)
        at = [c for c, k in enumerate(free) if k in (0, 1)]
        turn = [c for c, k in enumerate(free) if k == 2]
        # The image must be dark just inside every edge; where it is not, the outline lies over something else.
        def beside(i: np.ndarray, sign: float, uv: np.ndarray = uv, scale: np.ndarray = scale, n: np.ndarray = n) -> np.ndarray:
            return view.read(image, uv[i] + sign * np.clip(scale[i] * 0.015, 3.0, 8.0)[:, None] * n[i])
        plain = ~o.ridge & ~o.either
        every, sure = np.flatnonzero(shown & plain), got[used & plain[got]]
        out, excused = 0.0, 0
        if len(every) and len(sure):
            dark, light = float(np.median(beside(sure, 1.0))), float(np.median(beside(sure, -1.0)))
            lit = dark + max(contrast, 0.5 * (light - dark))
            out = float((beside(every, 1.0) > lit).mean())
            # A missed point that is dark on both sides (a shadow) could not show an edge: not counted against the fit.
            missed = np.setdiff1d(idx[plain[idx]], got[used])
            excused = int((beside(missed, -1.0) <= lit).sum()) if len(missed) else 0
        return Fit(p, found=int(used.sum()), share=float(used.sum() / max(len(idx) - excused, 1)), rms_px=rms, out=out,
                   err_m=float(np.sqrt(var[at].sum())) if at else 0.0, err_deg=float(np.degrees(err[turn[0]])) if turn else 0.0,
                   err=err, groups=groups)
    return Fit(p)


def _rough(view: View, image: np.ndarray, o: _Outline, Pw: np.ndarray, Dw: np.ndarray, expect: np.ndarray, contrast: float,
           only: Optional[np.ndarray] = None) -> np.ndarray:
    """Rough score of each outline placing (C, N, 3): the mean light-minus-dark step across its expected edges."""
    C, N = expect.shape
    uv, seen, n, scale = _normals(view, Pw.reshape(-1, 3), Dw.reshape(-1, 3))
    want = (expect.reshape(-1) & seen) if only is None else (expect & only[None, :]).reshape(-1) & seen
    idx = np.flatnonzero(want)
    total = np.zeros(C * N)
    if len(idx):
        ridge = np.tile(o.ridge, C)[idx]
        width = np.maximum(scale[idx] * 2 * _scene().microwave.bar_radius, 2.0)
        offs = np.where(ridge[:, None], width[:, None] * np.array([1.0, 1.5, 2.0])[None, :], np.asarray(ROUGH_PX)[None, :])
        there = uv[idx][:, None, :] + offs[:, :, None] * n[idx][:, None, :]
        back = uv[idx][:, None, :] - offs[:, :, None] * n[idx][:, None, :]
        dark, light = view.read(image, there), view.read(image, back)
        mid = view.read(image, uv[idx])
        step = np.clip((light - dark) / (2 * contrast), -0.5, 1.0).mean(axis=1)
        step = np.where(np.tile(o.either, C)[idx], np.abs(np.clip((light - dark) / (2 * contrast), -1.0, 1.0).mean(axis=1)), step)
        line = np.clip((mid[:, None] - np.maximum(dark, light)) / (2 * contrast), -0.5, 1.0).mean(axis=1)
        total[idx] = np.where(ridge, line, step)
    count = expect if only is None else (expect & only[None, :])
    return total.reshape(C, N).sum(axis=1) / np.maximum(count.sum(axis=1), 1)


def _best(scores: np.ndarray, grid: np.ndarray, keep: int, apart: np.ndarray) -> List[int]:
    """The best few of a grid of candidates, no two of them neighbours (within `apart` of each other in every value)."""
    order = np.argsort(-scores)
    out: List[int] = []
    for i in order:
        if len(out) >= keep or scores[i] <= 0.0:
            break
        if all((np.abs(grid[i] - grid[j]) > apart).any() for j in out):
            out.append(int(i))
    return out


# ---- the microwave ----------------------------------------------------------------------------------
def front_middle(at: Sequence[float]) -> np.ndarray:
    """The middle of the microwave's front, in the world."""
    mw = _scene().microwave
    return known.to_world(at, [0.0, 0.0, (mw.bottom_z + mw.top_z) / 2])


def _from_pixels(view: View, pixels: Mapping[str, Sequence[float]]) -> Tuple[np.ndarray, bool]:
    """A first pose whose named features project nearest the given pixels, and whether they fix its distance."""
    mw = _scene().microwave
    names = [k for k in pixels if k in mw.features]
    if not names:
        raise Fail("bad_pixels", f"none of the names {sorted(pixels)} is a feature of the microwave; there are: {sorted(mw.features)}")
    obj = np.array([mw.features[k] for k in names])
    uv = np.array([pixels[k] for k in names], float)
    mid = obj.mean(axis=0)
    ray = view.ray(*uv.mean(axis=0))
    if ray is None or math.hypot(ray[0], ray[1]) < 0.2:
        raise Fail("bad_pixels", "the pixels given lie where the camera's calibration does not reach, or straight below it")
    flat = ray[:2] / math.hypot(ray[0], ray[1])
    facing = math.atan2(flat[1], flat[0])
    spread = len(names) >= 2 and float(np.linalg.norm(obj - mid, axis=1).max()) > 0.10
    best, best_cost = None, float("inf")
    for dist in np.geomspace(0.35, 2.2, 32):
        for turn in np.radians(np.arange(-30.0, 31.0, 10.0)) if spread else (0.0,):
            yaw = facing + turn
            # the features' middle on the pixels' middle ray, this far away
            where = view.eye[:2] + flat * dist
            c, s = math.cos(yaw), math.sin(yaw)
            pose = np.array([where[0] - (c * mid[0] - s * mid[1]), where[1] - (s * mid[0] + c * mid[1]), yaw])
            world = np.array([known.to_world(pose, q) for q in obj])
            got, _ = view.pixels(world)
            cost = float(((got - uv) ** 2).sum())
            if not spread:   # one point: its known height says how far along the ray it is
                cost = abs(float((view.eye + ray * dist / math.hypot(ray[0], ray[1]))[2] - mid[2]))
            if cost < best_cost:
                best, best_cost = pose, cost
    return np.asarray(best), spread


def _candidates(view: View, centre: Sequence[float], depth: Tuple[float, float], side_m: float, yaw_deg: float) -> np.ndarray:
    """Candidate poses around a centre: along and across the line of sight, and turned, a few pixels apart."""
    mid = front_middle(centre)[:2]
    away = mid - view.eye[:2]
    dist = float(np.linalg.norm(away))
    away /= max(dist, 1e-6)
    across = np.array([-away[1], away[0]])
    px = dist / float(view.K[0, 0])                                   # about one pixel's width there (m)
    ds = dist * np.arange(depth[0], depth[1] + 1e-9, 0.04)
    ss = np.arange(-side_m, side_m + 1e-9, max(6 * px, 0.02))
    ys = np.radians(np.arange(-yaw_deg, yaw_deg + 1e-9, 5.0))
    out = []
    for d in ds:
        for s_ in ss:
            for y in ys:
                yaw = centre[2] + y
                m = mid + away * d + across * s_
                out.append([m[0], m[1], yaw])                         # front middle = frame origin, from above
    return np.array(out)


def _everywhere(view: View) -> np.ndarray:
    """Candidate poses all over the image, for when nothing says where to look."""
    ahead = view.R[:2, 2]
    ahead = ahead / max(float(np.linalg.norm(ahead)), 1e-6)
    facing = math.atan2(ahead[1], ahead[0])
    half = math.atan2(view.w / 2, float(view.K[0, 0])) * 0.9
    out = []
    for dist in np.geomspace(0.40, 1.9, 28):
        for bearing in np.arange(-half, half + 1e-9, max(0.05 / dist, 0.03)):
            for turn in np.radians(np.arange(-30.0, 31.0, 10.0)):
                a = facing + bearing
                out.append([view.eye[0] + dist * math.cos(a), view.eye[1] + dist * math.sin(a), facing + turn])
    return np.array(out)


def _fine(o: _Outline) -> np.ndarray:
    """Outline points the fit uses: not the door's upper and lower ends (they hang a few mm off their measured place),
    nor the opening's sides (what shows there depends on the light)."""
    return ~np.isin(o.group, [_G["opening"], _G["panel"]])


def _bar_angles(view: View, pose: Sequence[float], contrast: float) -> Tuple[np.ndarray, np.ndarray]:
    """The bar's score at each door angle, 0 to the stop, BAR_STEP_DEG apart: the one door part seen at any angle."""
    mw = _scene().microwave
    o = _microwave_outline(True)      # the bar turns with the door in either outline
    angles = np.arange(0.0, mw.stop_deg + BAR_STEP_DEG / 2, BAR_STEP_DEG)
    P, D, expect = _placed(o, np.array([[*pose[:3], a] for a in angles]), view.eye, float(view.K[0, 0]))
    return angles, _rough(view, view.grey, o, P, D, expect, contrast, only=o.group == _G["bar"])


def _door_scan(view: View, pose: Sequence[float], contrast: float) -> Tuple[float, float, float]:
    """Rough door angle at pose: (angle, its score, the shut door's score); below BAR_MIN the door's own ends decide."""
    angles, scores = _bar_angles(view, pose, contrast)
    shut = float(scores[0])
    best = int(np.argmax(scores))
    if scores[best] >= BAR_MIN:
        return float(angles[best]), float(scores[best]), shut
    angle, score = _window_scan(view, pose, contrast)
    return angle, score, shut


def _window_scan(view: View, pose: Sequence[float], contrast: float, from_deg: float = 15.0) -> Tuple[float, float]:
    """Rough door angle by its own free, upper and lower ends (from_deg up to the stop), and its score."""
    o = _microwave_outline(True)
    angles = np.arange(from_deg, _scene().microwave.stop_deg + 5.1, 5.0)
    P, D, expect = _placed(o, np.array([[*pose[:3], a] for a in angles]), view.eye, float(view.K[0, 0]))
    scores = _rough(view, view.grey, o, P, D, expect, contrast, only=np.isin(o.group, [_G["bar"], _G["door"], _G["panel"]]))
    best = int(np.argmax(scores))
    return float(angles[best]), float(scores[best])


def _microwave_model(o: _Outline, view: View, only: Optional[np.ndarray] = None) -> Model:
    """The microwave's Model for _solve: points in `only` (default _fine) steer the fit, the rest serve the checks."""
    mw = _scene().microwave
    f = float(view.K[0, 0])
    fine = _fine(o) if only is None else only
    bottom, panel = o.group == _G["bottom"], o.group == _G["panel"]
    mid = np.array([[0.0, 0.0, mw.bottom_z], [mw.worktop_front_x, 0.0, mw.bottom_z]])

    def model(ps: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        P, D, expect = _placed(o, ps, view.eye, f)
        uv, _ = view.pixels(np.array([known.to_world(ps[0], q) for q in mid]))
        strip = float(np.linalg.norm(uv[1] - uv[0]))
        slack = np.where(fine, 0.0, np.inf)
        # A worktop strip under 3 px in front lets a shadow move the bottom edge to the worktop's edge: allow that much.
        if strip < 3.0:
            slack = np.where(bottom & fine, strip, slack)
        if panel.any():     # searched within DOOR_ENDS_M, so the checks can tell whether they show
            away = np.linalg.norm(P[0][panel] - view.eye, axis=1)
            slack = np.where(panel, 0.0, slack)
            slack[panel] = np.clip(DOOR_ENDS_M * f / np.maximum(away, 0.05), 1.0, 12.0) if only is None else np.inf
        return P, D, expect, slack
    return model


def _door_seen(fit: Fit, open_: bool, tuned: Mapping[str, Any]) -> Optional[float]:
    """The door angle a fit shows: 0 if shut and its bar found, the fitted angle if open and well fixed, else None."""
    g = fit.groups
    if not open_:
        bar = g.get("bar")
        return 0.0 if bar and bar["expected"] >= 6 and bar["found"] >= 0.5 * bar["expected"] else None
    if fit.err is None or len(fit.err) < 4 or fit.err[3] > tuned["max_door_err_deg"]:
        return None
    return float(fit.p[3])


def fit_microwave(frame: Any, tuned: Mapping[str, Any], near: Optional[Sequence[float]] = None,
                  pixels: Optional[Mapping[str, Sequence[float]]] = None, door: Optional[float] = None,
                  occluders: Optional[Sequence[Capsule]] = None) -> Fit:
    """The microwave's world pose (Fit.p: x, y, yaw, door deg) from one image; raises Fail not_found or bad_fit.

    near: a rough pose; pixels: rough points of named features; with neither, the whole image is searched.
    door: the believed door angle, used when the image does not show it."""
    view = View(frame, occluders)
    mw = _scene().microwave
    f = float(view.K[0, 0])
    contrast, bias = float(tuned["edge_contrast"]), float(tuned["edge_bias_px"])
    shut_o, open_o = _microwave_outline(False), _microwave_outline(True)
    body = np.isin(shut_o.group, [_G["bottom"], _G["left"], _G["right"], _G["top"]])
    if pixels:
        centre, spread = _from_pixels(view, pixels)
        grid = _candidates(view, centre, (-0.30, 0.30) if spread else (-0.55, 0.80), float(tuned["search_side_m"]), float(tuned["search_yaw_deg"]))
    elif near is not None:
        dist = max(float(np.linalg.norm(front_middle(near)[:2] - view.eye[:2])), 0.3)
        span = float(tuned["search_near_m"]) / dist
        grid = _candidates(view, near, (-span, span), float(tuned["search_near_m"]), float(tuned["search_yaw_deg"]))
    else:
        grid = _everywhere(view)
    soft = view.soft(1.5)
    poses = np.concatenate([grid, np.zeros((len(grid), 1))], axis=1)
    scores = np.zeros(len(poses))
    for a in range(0, len(poses), 2000):
        P, D, expect = _placed(shut_o, poses[a:a + 2000], view.eye, f)
        scores[a:a + 2000] = _rough(view, soft, shut_o, P, D, expect, contrast, only=body)
    tops = _best(scores, grid, 2 * int(tuned["tries"]), np.array([0.05, 0.05, math.radians(6.0)]))
    if not tops:
        raise Fail("not_found", "nothing in the image looks like the microwave's dark front where it was looked for",
                   best_score=float(scores.max()) if len(scores) else 0.0)
    # Settle each start on the body's edges with the door both shut and open (an open door hides a side), then fit all.
    sides_shut, sides_open = body & _fine(shut_o), np.isin(open_o.group, [_G["bottom"], _G["left"], _G["right"], _G["top"]])
    settled: List[np.ndarray] = []
    fits: List[Tuple[Fit, bool]] = []

    def new_place(q: np.ndarray) -> bool:
        return not any(np.linalg.norm(q[:2] - r[:2]) < 0.01 and abs(q[2] - r[2]) < math.radians(1.0) for r in settled)
    for i in tops:
        if len(settled) >= 2 * int(tuned["tries"]):
            break
        firsts = [_solve(view, view.grey, shut_o, _microwave_model(shut_o, view, sides_shut), [*grid[i], 0.0], (0, 1, 2), contrast, bias,
                         reaches=REACHES_PX[:3])]
        angle, open_score, shut_score = _door_scan(view, grid[i], contrast)
        if open_score > 0.1 or (door is not None and door >= SHUT_DEG):
            firsts.append(_solve(view, view.grey, open_o, _microwave_model(open_o, view, sides_open),
                                 [*grid[i], angle if open_score > 0.1 else door], (0, 1, 2), contrast, bias, reaches=REACHES_PX[:3]))
        for first in firsts:
            if not first.found or not new_place(first.p):
                continue
            settled.append(first.p)
            angle, open_score, shut_score = _door_scan(view, first.p, contrast)
            unclear = abs(open_score - shut_score) < 0.15
            if unclear and door is not None and door >= SHUT_DEG:
                angle = door
            if shut_score >= open_score or unclear:
                shut = _solve(view, view.grey, shut_o, _microwave_model(shut_o, view), [*first.p[:3], 0.0], (0, 1, 2), contrast, bias, reaches=REACHES_PX[2:])
                if shut.found:
                    fits.append((shut, False))
            starts = [angle] if open_score > shut_score or unclear else []
            # The bar can read a wide-open door as shut: also try the angle its own end shows, if DOOR_ACROSS_PX wide.
            wide_angle, wide_score = _window_scan(view, first.p, contrast, WIDE_FROM_DEG)
            if (wide_score >= WIDE_MIN and all(abs(wide_angle - a) > 10.0 for a in starts)
                    and _door_across_px(view, [*first.p[:3], wide_angle]) >= DOOR_ACROSS_PX):
                starts.append(wide_angle)
            for start in starts:
                wide = _solve(view, view.grey, open_o, _microwave_model(open_o, view), [*first.p[:3], start], (0, 1, 2, 3), contrast, bias,
                              reaches=REACHES_PX[1:], bounds={3: (0.0, mw.stop_deg + 8.0)})
                if wide.found:
                    fits.append((wide, True))
    if not fits:
        raise Fail("not_found", "the microwave's outline was put where it was looked for and the image has no such edges there",
                   best_score=float(scores.max()))
    # Keep fits that find their door's edges: an outline beside the microwave, or with the door wrong, misses them.
    stands = [(fit, open_) for fit, open_ in fits if _door_missing(fit, open_, view) is None]
    if not stands:
        fit, open_ = max(fits, key=lambda fo: _quality(fo[0]))
        raise Fail("bad_fit", f"the microwave's outline was fitted, but {_door_missing(fit, open_, view)}: the door stands otherwise than fitted, "
                              "something hides it, or this is not the microwave", err_m=fit.err_m, **fit.brief())
    for fit, open_ in stands:
        fit.door_deg = _door_seen(fit, open_, tuned)
    stands.sort(key=lambda fo: -_quality(fo[0]))
    best, open_ = stands[0]
    if best.door_deg is None and door is not None and (door >= SHUT_DEG) != open_:
        # the image does not show the door: prefer a near-as-good fit with the door as the task believes it
        for other, other_open in stands[1:]:
            if other_open == (door >= SHUT_DEG) and _quality(other) > 0.8 * _quality(best):
                best, open_ = other, other_open
                break
    _judge_microwave(best, tuned, eye_above_m=float(view.eye[2]) - _scene().microwave.bottom_z)
    if best.door_deg is None and pixels is None and near is None:
        # Searched everywhere, an outline whose door does not show may sit on edges of something beside the microwave.
        raise Fail("bad_fit", "an outline of the microwave was found, but how its door stands does not show, and nothing said where to look: "
                              "point at its corners", err_m=best.err_m, **best.brief())
    # A second place that fits the image nearly as well, somewhere else: the image does not decide between them.
    for other, _ in stands:
        apart = float(np.linalg.norm(other.p[:2] - best.p[:2]))
        turned = abs(math.degrees(_wrap(float(other.p[2] - best.p[2]))))
        if (apart > tuned["max_err_m"] or turned > tuned["max_err_deg"]) and _quality(other) > tuned["rival_share"] * _quality(best):
            raise Fail("bad_fit", f"the microwave's outline fits the image in two places {apart * 100:.0f} cm and {turned:.0f} degrees apart, "
                                  "about equally well: point at its corners, or look from where more of it shows",
                       err_m=best.err_m, rival_m=apart, rival_deg=turned, **best.brief())
    return best


def _door_across_px(view: View, pose: Sequence[float]) -> float:
    """How wide the open door's panel shows in the image, hinge to free end (px)."""
    mw = _scene().microwave
    z = (mw.door_bottom_z + mw.door_top_z) / 2
    hinge, free = (mw.on_door([0.0, y], float(pose[3])) for y in (mw.door_left, mw.door_right))
    uv, _ = view.pixels(np.array([known.to_world(pose[:3], [q[0], q[1], z]) for q in (hinge, free)]))
    return float(np.linalg.norm(uv[1] - uv[0]))


def _door_missing(fit: Fit, open_: bool, view: Optional[View] = None) -> Optional[str]:
    """What of the door a fit should show and does not, or None; view gives how wide the door shows."""
    def lacks(group: str, least: int, share: float) -> bool:
        g = fit.groups.get(group)
        return bool(g) and g["expected"] >= least and g["found"] < share * g["expected"]
    if lacks("bar", 8, 1 / 3):
        return "the door's bar is not where the outline has it"
    end = fit.groups.get("door")
    end_shows = bool(end) and end["expected"] >= 8 and end["found"] >= 0.5 * end["expected"]
    # Seen nearly edge on the door's ends are ambiguous: the free end stands in only for a panel DOOR_ACROSS_PX wide.
    across = _door_across_px(view, fit.p) if view is not None else 0.0
    if open_ and float(fit.p[3]) >= PANEL_SHOWS_DEG and lacks("panel", 10, 0.4) and not (end_shows and across >= DOOR_ACROSS_PX):
        # Below PANEL_SHOWS_DEG the door's upper and lower ends lie on the front's, so they cannot be required.
        return "the open door's upper and lower end are not where the outline has them"
    return None


def _quality(fit: Fit) -> float:
    """A score to choose between fits: more points, lower rms, less outline over non-dark; a missing edge halves it."""
    whole = 1.0
    for v in fit.groups.values():
        if v["expected"] >= 6:
            whole *= 0.5 + 0.5 * v["found"] / v["expected"]
    return fit.found * whole / (1.0 + fit.rms_px) * max(1.0 - 3.0 * fit.out, 0.0)


def _judge_microwave(fit: Fit, tuned: Mapping[str, Any], eye_above_m: Optional[float] = None) -> None:
    """Raise Fail bad_fit unless a microwave fit is good enough; eye_above_m: camera height above the worktop (m)."""
    ev = {"err_m": fit.err_m, "err_deg": fit.err_deg, **fit.brief()}
    if fit.found < tuned["min_points"] or fit.share < tuned["min_share"]:
        raise Fail("bad_fit", f"only {fit.found} points of the microwave's outline were found in the image, {fit.share:.0%} of those that "
                              "should show: too little of it is seen", **ev)
    if fit.rms_px > tuned["max_rms_px"]:
        raise Fail("bad_fit", f"the microwave's outline lies {fit.rms_px:.1f} pixels from the image's edges on average: this is not its shape", **ev)
    if fit.out > tuned["max_out_share"]:
        raise Fail("bad_fit", f"just inside {fit.out:.0%} of the outline the image is not dark as the microwave's front is: the outline lies "
                              "partly over something else", **ev)
    bottom = fit.groups.get("bottom")
    if bottom and bottom["expected"] >= 6 and bottom["near"] < 0.5 * bottom["expected"]:
        # From a camera just above the worktop, the front's lower edge lies nearly in its plane and does not show.
        low = (f"; the camera is only {eye_above_m * 100:.0f} cm above the worktop, too low to see that edge: raise the lift "
               "to about 0.65 m (set_lift), observe and measure again") if eye_above_m is not None and eye_above_m < LOW_EYE_M else ""
        raise Fail("bad_fit", "the front's lower edge, dark against the worktop it stands on, is not where the outline has it "
                              f"({bottom['near']} of {bottom['expected']} points have an edge near them){low}", **ev)
    off ={k: v["off_px"] for k, v in fit.groups.items() if v["found"] >= 5 and abs(v["off_px"]) > tuned["max_edge_off_px"] + v["slack_px"]}
    if off:
        raise Fail("bad_fit", f"the {sorted(off)[0]} edge lies {abs(off[sorted(off)[0]]):.1f} pixels from where the microwave's known lengths "
                              "put it with the other edges: something else is taken for a part of it", **ev)
    if fit.err_m > tuned["max_err_m"] or fit.err_deg > tuned["max_err_deg"]:
        raise Fail("bad_fit", f"what is seen of the microwave fixes its place only to {fit.err_m * 100:.1f} cm and {fit.err_deg:.1f} degrees: "
                              "look from nearer, from higher, or with more of it in view", **ev)


def fit_door(frame: Any, at: Sequence[float], tuned: Mapping[str, Any], occluders: Optional[Sequence[Capsule]] = None) -> Optional[Fit]:
    """The door angle (Fit.door_deg) with the microwave at pose `at`, by the bar then the door's own edges; None when
    no bar shows anywhere the door could have it."""
    view = View(frame, occluders)
    contrast, bias = float(tuned["edge_contrast"]), float(tuned["edge_bias_px"])
    angle, score, _ = _door_scan(view, at, contrast)
    if angle < WIDE_FROM_DEG:     # a bar read low may be one seen over the opening's top edge (WIDE_MIN)
        wide, wide_score = _window_scan(view, at, contrast, WIDE_FROM_DEG)
        if wide_score >= WIDE_MIN:
            angle, score = wide, wide_score
    if score < BAR_MIN:
        return None
    if angle <= SHUT_DEG:
        return Fit(np.array([*at[:3], 0.0]), door_deg=0.0, err=np.zeros(1))
    o = _microwave_outline(True)
    fit = _solve(view, view.grey, o, _microwave_model(o, view, np.isin(o.group, [_G["bar"], _G["door"]])), [*at[:3], angle], (3,), contrast, bias,
                 reaches=REACHES_PX[1:], bounds={3: (SHUT_DEG, _scene().microwave.stop_deg + 8.0)})
    if not fit.found or fit.err is None or fit.err[0] > tuned["max_door_err_deg"]:
        # the door's own edges did not settle it: what the bar showed is good to its step
        return Fit(np.array([*at[:3], angle]), door_deg=angle, err=np.array([BAR_STEP_DEG]))
    fit.door_deg = float(fit.p[3])
    return fit


# ---- the plate --------------------------------------------------------------------------------------
Window = Tuple[Sequence[float], np.ndarray, np.ndarray]   # microwave pose, two opposite opening corners in its frame


def _through(window: Window, eye: np.ndarray, P: np.ndarray) -> np.ndarray:
    """Which world points (..., 3) inside the microwave the camera sees through its opening."""
    at, lo, hi = window
    c, s = math.cos(at[2]), math.sin(at[2])

    def inside(q: np.ndarray) -> np.ndarray:
        dx, dy = q[..., 0] - at[0], q[..., 1] - at[1]
        return np.stack([c * dx + s * dy, -s * dx + c * dy, q[..., 2]], axis=-1)
    e, q = inside(eye), inside(P)
    t = (lo[0] - e[0]) / np.where(np.abs(q[..., 0] - e[0]) < 1e-9, 1e-9, q[..., 0] - e[0])
    y, z = e[1] + t * (q[..., 1] - e[1]), e[2] + t * (q[..., 2] - e[2])
    return (t > 0) & (t < 1) & (y > lo[1]) & (y < hi[1]) & (z > lo[2]) & (z < hi[2])


@lru_cache(maxsize=2)
def _disc(radius: float) -> Tuple[np.ndarray, np.ndarray]:
    """Offsets (away from the camera, left) on the rim's plane: inside the rim, and outside it but for the near side."""
    a = 2 * math.pi * np.arange(24) / 24
    ring = np.stack([np.cos(a), np.sin(a)], axis=1)
    inner = np.concatenate([radius * f * ring for f in (0.3, 0.5, 0.7, 0.9)])
    far = ring[ring[:, 0] > -0.5]
    outer = np.concatenate([radius * f * far for f in (1.15, 1.3, 1.45)])
    return inner, outer


def _region(view: View, centres: np.ndarray, radius: float, contrast: float, window: Optional[Window] = None
            ) -> Tuple[np.ndarray, np.ndarray]:
    """How plate-like each centre (C, 3) is (1: a uniform disc on something else, 0: none), and the tint mix in which
    inside and outside differ (inside to outside)."""
    centres = np.atleast_2d(np.asarray(centres, float))
    C = len(centres)
    inner, outer = _disc(radius)
    away = centres[:, :2] - view.eye[:2]
    away = away / np.maximum(np.linalg.norm(away, axis=1, keepdims=True), 1e-9)
    left = np.stack([-away[:, 1], away[:, 0]], axis=1)

    def spread(offsets: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        xy = centres[:, None, :2] + offsets[None, :, 0:1] * away[:, None, :] + offsets[None, :, 1:2] * left[:, None, :]
        P = np.concatenate([xy, np.broadcast_to(centres[:, None, 2:3], (C, len(offsets), 1))], axis=2)
        uv, seen = view.pixels(P)
        if window is not None:
            seen = seen & _through(window, view.eye, P)
        return view.read(view.tint(), uv), seen
    f_in, s_in = spread(inner)
    f_out, s_out = spread(outer)
    score, mix = np.zeros(C), np.zeros((C, 3))
    for i in np.flatnonzero((s_in.mean(axis=1) > 0.6) & (s_out.mean(axis=1) > 0.6)):
        a, b = f_in[i][s_in[i]], f_out[i][s_out[i]]
        m_in, m_out = np.median(a, axis=0), np.median(b, axis=0)
        w = m_out - m_in
        gap = float(np.linalg.norm(w))
        if gap < contrast:
            continue
        mid, unit = (m_in + m_out) / 2, w / gap
        def side(f: np.ndarray, mid: np.ndarray = mid, unit: np.ndarray = unit, gap: float = gap) -> np.ndarray:
            return np.clip((f - mid) @ unit / (gap / 2), -1.0, 1.0)     # -1: like the inside, 1: like what is around
        score[i] = (side(b).mean() - side(a).mean()) / 2
        mix[i] = w
    return score, mix


def fit_plate(frame: Any, tuned: Mapping[str, Any], pixels: Optional[Mapping[str, Sequence[float]]] = None,
              near: Optional[Sequence[float]] = None, support_z: Optional[float] = None, microwave_at: Optional[Sequence[float]] = None,
              beside: Optional[Sequence[float]] = None, occluders: Optional[Sequence[Capsule]] = None) -> Fit:
    """The plate rim's world centre (Fit.p: x, y, z) from one image, the plate on a level surface support_z high (m).

    Looked for inside the microwave at microwave_at; else about pixels or near; else on the free worktop right of the
    microwave at `beside`. Found as a disc unlike its surroundings, then the far rim is fitted. Raises Fail."""
    sc = _scene()
    mw = sc.microwave
    view = View(frame, occluders)
    radius = sc.plate_radius
    z = (sc.worktop_z if support_z is None else float(support_z)) + (sc.plate_rim_z - sc.worktop_z)
    contrast, bias = float(tuned["inside_edge_contrast" if microwave_at is not None else "edge_contrast"]), float(tuned["edge_bias_px"])
    step = float(tuned["search_step_m"])
    o = _rim_outline(radius)
    window: Optional[Window] = None
    if microwave_at is not None:
        window = (tuple(microwave_at[:3]), np.array([mw.opening_x, mw.opening_right, mw.floor_z]), np.array([mw.opening_x, mw.opening_left, mw.opening_top_z]))
        xs = np.arange(mw.opening_x + radius - 0.02, mw.back_x - radius + 0.02 + 1e-9, step)
        ys = np.arange(mw.opening_right + radius - 0.02, mw.opening_left - radius + 0.02 + 1e-9, step)
        grid = np.array([known.to_world(microwave_at, [x, y, z]) for x in xs for y in ys])
    elif not pixels and near is None and beside is not None:
        xs = np.arange(mw.worktop_front_x + radius - 0.02, mw.worktop_front_x + float(tuned["free_in_m"]) + 1e-9, step)
        ys = np.arange(mw.right - sc.measured["free_worktop_right"] + radius - 0.02, mw.right - radius + 0.02 + 1e-9, step)
        grid = np.array([known.to_world(beside, [x, y, z]) for x in xs for y in ys])
    else:
        if pixels:
            pts = [q for q in (view.on_plane(u, v, z) for u, v in pixels.values()) if q is not None]
            if not pts:
                raise Fail("bad_pixels", "the pixels given for the plate do not look down onto the surface it stands on")
            mid = np.mean(pts, axis=0)
            ray = mid[:2] - view.eye[:2]
            dist = float(np.linalg.norm(ray))
            # a pixel a few lines off is far off along the line of sight when the camera looks flat across the surface
            along = min(max(float(tuned["pixel_off"]) * dist ** 2 / max(abs(view.eye[2] - z), 0.05) / float(view.K[1, 1]), float(tuned["search_m"])), 0.6)
            across = max(float(tuned["pixel_off"]) * dist / float(view.K[0, 0]), float(tuned["search_m"]))
        elif near is not None:
            mid = np.array([near[0], near[1], z])
            ray = mid[:2] - view.eye[:2]
            along = across = float(tuned["search_near_m"])
        else:
            raise Fail("not_found", "nothing says where the plate is: give a pixel of it, or locate the microwave first")
        ray = ray / max(float(np.linalg.norm(ray)), 1e-9)
        side = np.array([-ray[1], ray[0]])
        grid = np.array([[*(mid[:2] + ray * a + side * b), z] for a in np.arange(-along, along + 1e-9, step) for b in np.arange(-across, across + 1e-9, step)])
    scores, _ = _region(view, grid, radius, contrast, window)
    order = [i for i in np.argsort(-scores) if scores[i] > 0.0]
    if not order:
        raise Fail("not_found", "no plate was found in the image where it was looked for: nothing there is a disc of its size that differs from "
                                "what is around it", best_score=float(scores.max()) if len(scores) else 0.0)

    def model(ps: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        P, D, e = _rim_placed(o, ps[:, :3], view.eye, window)
        return P, D, e, np.zeros(len(o.P))
    best: Optional[Fit] = None
    best_score = 0.0
    taken: List[np.ndarray] = []
    for i in order:
        if len(taken) >= int(tuned["tries"]):
            break
        if any(np.linalg.norm(grid[i] - g) < 2.5 * step for g in taken):
            continue
        taken.append(grid[i])
        # refine on a finer grid about the rough place
        fine = np.arange(-step, step + 1e-9, step / 4)
        local = np.array([[grid[i][0] + a, grid[i][1] + b, z] for a in fine for b in fine])
        local_scores, mixes = _region(view, local, radius, contrast, window)
        j = int(np.argmax(local_scores))
        if local_scores[j] <= 0.0:
            continue
        # along the mix the plate is low: "dark inside the outline", as _match expects
        image = view.tint() @ (mixes[j] / np.linalg.norm(mixes[j])).astype(np.float32)
        fit = _solve(view, image, o, model, local[j], (0, 1), contrast, bias, reaches=REACHES_PX[1:])
        if not fit.found:
            continue
        score = float(_region(view, fit.p[None, :], radius, contrast, window)[0][0])
        if best is None or score * _quality(fit) > best_score * _quality(best):
            best, best_score = fit, score
    if best is None:
        raise Fail("not_found", "something of about the plate's size was found where it was looked for, but no round rim of its size about it",
                   best_score=float(scores.max()))
    ev = {"err_m": best.err_m, "disc": round(best_score, 2), **best.brief()}
    if best_score < tuned["min_disc"]:
        raise Fail("bad_fit", f"what was found is like a plate of this size only by {best_score:.0%}: part of it is hidden or out of the image, or it "
                              "is something else", **ev)
    if best.found < tuned["min_points"] or best.share < tuned["min_share"]:
        raise Fail("bad_fit", f"only {best.found} points of the plate's far rim were found, {best.share:.0%} of those that should show", **ev)
    if best.rms_px > tuned["max_rms_px"]:
        raise Fail("bad_fit", f"the rim's circle lies {best.rms_px:.1f} pixels from the image's edges on average: this is not the plate's rim", **ev)
    if best.err_m > tuned["max_err_m"]:
        raise Fail("bad_fit", f"what is seen of the rim fixes the plate's place only to {best.err_m * 100:.1f} cm (the camera looks too flat across "
                              "it, or from too far): look from nearer or from higher", **ev)
    best.groups["rim"]["disc"] = best_score
    return best


def likeliest_plate(frame: Any, tuned: Mapping[str, Any], microwave_at: Sequence[float], support_z: float,
                    occluders: Optional[Sequence[Capsule]] = None, why: str = "") -> Fit:
    """The likeliest plate centre in the cavity, for when fit_plate finds none but the task says one is there.

    Scored like _region, weighted toward the cavity's middle; Fit.err_m is rough_err_m. Raises Fail not_found when the
    cavity does not show through the opening."""
    sc = _scene()
    mw = sc.microwave
    view = View(frame, occluders)
    radius = sc.plate_radius
    z = float(support_z) + (sc.plate_rim_z - sc.worktop_z)
    at = tuple(microwave_at[:3])
    window = (at, np.array([mw.opening_x, mw.opening_right, mw.floor_z]), np.array([mw.opening_x, mw.opening_left, mw.opening_top_z]))
    step = float(tuned["search_step_m"]) / 4
    xs = np.arange(mw.opening_x + radius - 0.02, mw.back_x - radius + 0.02 + 1e-9, step)
    ys = np.arange(mw.opening_right + radius - 0.02, mw.opening_left - radius + 0.02 + 1e-9, step)
    local = np.array([[x, y] for x in xs for y in ys])
    grid = np.array([known.to_world(at, [x, y, z]) for x, y in local])
    seen = view.pixels(grid)[1] & _through(window, view.eye, grid)
    if not seen.any():
        raise Fail("not_found", "the image does not show the inside of the microwave through its opening")
    scores, _ = _region(view, grid, radius, 1e-6, window)
    near = np.exp(-np.sum((local - [(mw.opening_x + mw.back_x) / 2, mw.opening_mid]) ** 2, axis=1) / (2 * float(tuned["inside_prior_m"]) ** 2))
    odds = np.maximum(scores, 0.0) * near
    i = int(np.argmax(odds if odds.max() > 0.0 else near * seen))     # the image shows no likeness anywhere: the middle
    return Fit(p=grid[i], err_m=float(tuned["rough_err_m"]), groups={"rim": {"found": 0, "expected": 0, "off_px": 0.0, "disc": float(max(scores[i], 0.0))}},
               rough=why or "no measurement")


# ---- a plate in a hand ------------------------------------------------------------------------------
HELD_RIM_ABOVE_TIP_M = 0.015    # rim's upper side above the fingertip, along the plate's axis (m)
HELD_A_M = (-0.04, 0.04, 0.01)  # rough search: centre offset along the plate from the hold's (from, to, step; m)
HELD_B_M = (-0.04, 0.04, 0.01)  # centre offset to the side (m)
HELD_TILT_DEG = (10.0, 50.0, 8.0)   # tilt, far side up (deg)
HELD_ROLL_DEG = (-16.0, 16.0, 8.0)  # roll to the side (deg)


def held_axes(tip: Sequence[float], finger: Sequence[float], p: Sequence[float]) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """For a hold p = (a m, b m, tilt rad, roll deg): the world centre of the rim's upper circle, and the plate's axes
    u (away from the hand), s (left) and n (up out of it). Centre = fingertip + a u + b s + HELD_RIM_ABOVE_TIP_M n."""
    t = np.asarray(tip, float)
    f = np.asarray(finger, float)
    lv = np.array([f[0], f[1], 0.0]) / max(float(np.hypot(f[0], f[1])), 1e-9)
    up = np.array([0.0, 0.0, 1.0])
    side = np.cross(up, lv)
    th, ro = float(p[2]), math.radians(float(p[3]))
    u, n0 = math.cos(th) * lv + math.sin(th) * up, -math.sin(th) * lv + math.cos(th) * up
    s, n = math.cos(ro) * side + math.sin(ro) * n0, -math.sin(ro) * side + math.cos(ro) * n0
    return t + float(p[0]) * u + float(p[1]) * s + HELD_RIM_ABOVE_TIP_M * n, u, s, n


def fit_held_plate(frame: Any, tuned: Mapping[str, Any], tip: Sequence[float], finger: Sequence[float], ahead_m: float,
                   occluders: Optional[Sequence[Capsule]] = None) -> Fit:
    """How a plate hangs in a hand (Fit.p as held_axes' p) from one head image; ahead_m: the hold's centre distance
    from the fingertip along the plate (m). Raises Fail not_found or bad_fit."""
    view = View(frame, occluders)
    radius = _scene().plate_radius
    contrast, bias = float(tuned["edge_contrast"]), float(tuned["edge_bias_px"])
    o = _rim_outline(radius)
    ring = o.P / radius                                      # (cos, sin, 0) of each rim point about the centre
    far = ring[:, 0] > -0.2                                  # the half away from the hand, and a little more
    a = 2 * math.pi * np.arange(24) / 24
    dirs = np.stack([np.cos(a), np.sin(a)], axis=1)
    band = np.concatenate([radius * k * dirs[dirs[:, 0] > -0.5] for k in (0.62, 0.72, 0.82)])
    around = np.concatenate([radius * k * dirs[dirs[:, 0] > 0.0] for k in (1.25, 1.4, 1.55)])

    def placed(ps: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        Ps, Ds, Es = [], [], []
        for q in np.atleast_2d(ps):
            c, u, s, n = held_axes(tip, finger, q)
            out = ring[:, 0:1] * u + ring[:, 1:2] * s
            Ps.append(c + radius * out)
            Ds.append(-out)
            Es.append(far & (float(n @ (view.eye - c)) > 0.02))   # the camera above the plate's upper side
        return np.array(Ps), np.array(Ds), np.array(Es)

    def model(ps: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        P, D, E = placed(ps)
        return P, D, E, np.zeros(len(o.P))

    def sampled(ps: np.ndarray, offsets: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """The tint image at plate-plane offsets about each hold (C, K, 3), and which the image shows."""
        pts = []
        for q in np.atleast_2d(ps):
            c, u, s, _ = held_axes(tip, finger, q)
            pts.append(c + offsets[:, 0:1] * u + offsets[:, 1:2] * s)
        uv, seen = view.pixels(np.array(pts))
        return view.read(view.tint(), uv), seen
    hold = np.array([[ahead_m, 0.0, math.radians(28.0), 0.0]])
    f_in, s_in = sampled(hold, band)
    f_out, s_out = sampled(hold, around)
    if s_in.mean() < 0.5 or s_out.mean() < 0.5:
        raise Fail("not_found", "the head image does not show the plate in the hand clear of the arm", inside=float(s_in.mean()), around=float(s_out.mean()))
    m_in, m_out = np.median(f_in[s_in], axis=0), np.median(f_out[s_out], axis=0)
    mix = m_out - m_in
    gap = float(np.linalg.norm(mix))
    if gap < contrast:
        raise Fail("not_found", "the plate in the hand does not differ from what is behind it in the head image", contrast=gap)
    unit = (mix / gap).astype(np.float32)
    image = view.tint() @ unit                                # plate low, surroundings high: dark inside the rim
    mid = float((m_in + m_out) @ unit) / 2
    span = lambda lo, hi, st: np.arange(lo, hi + 1e-9, st)
    grid = np.array([[ahead_m + da, db, math.radians(t), r] for da in span(*HELD_A_M) for db in span(*HELD_B_M)
                     for t in span(*HELD_TILT_DEG) for r in span(*HELD_ROLL_DEG)])
    scores = np.zeros(len(grid))
    for k in range(0, len(grid), 500):
        part = grid[k:k + 500]
        P, D, E = placed(part)
        edge = _rough(view, image, o, P, D, E, contrast)
        like = []
        for offsets in (band, around):     # -1: like the plate, 1: like what is around it
            f, seen = sampled(part, offsets)
            side = np.clip(((f @ unit) - mid) / (gap / 2), -1.0, 1.0)
            like.append(np.where(seen, side, 0.0).sum(axis=1) / np.maximum(seen.sum(axis=1), 1))
        scores[k:k + 500] = (like[1] - like[0]) / 2 + edge
    tops = _best(scores, grid, int(tuned["tries"]), np.array([0.015, 0.015, math.radians(10.0), 10.0]))
    best: Optional[Fit] = None
    for i in tops:
        fit = _solve(view, image, o, model, grid[i], (0, 1, 2, 3), contrast, bias, reaches=REACHES_PX[1:],
                     bounds={2: (math.radians(0.0), math.radians(70.0)), 3: (-30.0, 30.0)})
        if fit.found and (best is None or _quality(fit) > _quality(best)):
            best = fit
    if best is None:
        raise Fail("not_found", "no round rim of the plate's size was found about the hand", best_score=float(scores.max()) if len(scores) else 0.0)
    ev = {"err_m": best.err_m, **best.brief()}
    if best.found < tuned["min_points"] or best.share < tuned["min_share"]:
        raise Fail("bad_fit", f"only {best.found} points of the plate's rim were found about the hand, {best.share:.0%} of those that should show", **ev)
    if best.rms_px > tuned["max_rms_px"]:
        raise Fail("bad_fit", f"the rim's circle lies {best.rms_px:.1f} pixels from the image's edges on average: this is not the plate's rim", **ev)
    if best.err_m > tuned["max_err_m"]:
        raise Fail("bad_fit", f"what is seen of the rim fixes the plate in the hand only to {best.err_m * 100:.1f} cm", **ev)
    return best


# ---- for a task: measure, and write it down ---------------------------------------------------------
def _tuned(ctx: SkillContext, skill: str) -> Mapping[str, Any]:
    return ctx.tuned(skill)


def own_parts(ctx: SkillContext, plate: bool = True) -> List[Capsule]:
    """Capsules for the robot's arms and hands as they stand now, plus the held plate (memory "plate_hold") if plate."""
    import mujoco
    box = ctx._box
    parts: List[Capsule] = []
    for arm in box.robot.arms:
        man = box._manipulator(arm)
        kin = man.kin
        state = man.state()
        with kin.lock:
            kin.set_state(state)
            mujoco.mj_kinematics(kin.m, kin.d)
            chain = [kin.d.xanchor[kin._jid(n)].copy() for n in man.arm.free_joints()]
            chain.append(kin.d.site_xpos[mujoco.mj_name2id(kin.m, mujoco.mjtObj.mjOBJ_SITE, man.tip)].copy())
        parts += [(a, b, ARM_R) for a, b in zip(chain[:-2], chain[1:-1], strict=True)]
        parts.append((chain[-2], chain[-1], HAND_R))
    hold = ctx.memory.get("plate_hold")
    if plate and hold and hold.get("arm") in box.robot.arms and "centre_ahead_m" in hold:
        f = np.asarray(ctx.finger(hold["arm"]), float)
        level = np.array([f[0], f[1], 0.0]) / max(float(np.hypot(f[0], f[1])), 1e-9)
        c = (np.asarray(ctx.tip(hold["arm"]), float) + level * float(hold["centre_ahead_m"])
             + np.array([-level[1], level[0], 0.0]) * float(hold.get("centre_side_m", 0.0)))
        r = _scene().plate_radius
        # the plate hangs tilted: cover its disc with balls rather than model the tilt
        parts.append((c, c, 0.6 * r))
        for a in np.radians(np.arange(0, 360, 60)):
            q = c + 0.6 * r * np.array([math.cos(a), math.sin(a), 0.0])
            parts.append((q, q, 0.6 * r))
    return parts


def aim(ctx: SkillContext, point: Sequence[float], reach_m: float, margin_px: float = 30.0) -> bool:
    """Turn the head toward a world point unless the newest image shows all within reach_m; returns whether it did."""
    frame = ctx.frame()
    if frame.K is None or frame.T_world_cam is None:
        return False
    view = View(frame)
    p = np.asarray(point, float)
    ball = p + reach_m * np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], float)
    uv, seen = view.pixels(ball)
    inside = seen & (uv[:, 0] > margin_px) & (uv[:, 0] < view.w - margin_px) & (uv[:, 1] > margin_px) & (uv[:, 1] < view.h - margin_px)
    if inside.all():
        return False
    head = ctx._box.robot.head
    if head is None:
        return False
    turn = head_toward(frame, p, head.joints(), head.limits(), least_deg=3.0)
    if not turn:
        return False
    ctx.must("look_at", **turn)
    return True


def microwave(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None) -> Tuple[float, float, float]:
    tuned = _tuned(ctx, MICROWAVE)
    rec = ctx.world.get("microwave")
    near = (rec.pos[0], rec.pos[1], float(rec.yaw)) if rec is not None and rec.yaw is not None else None
    if not pixels and near is not None:
        aim(ctx, front_middle(near), 0.40)
    frame = ctx.frame()
    believed = (ctx.memory.get("door") or {}).get("deg")
    fit = fit_microwave(frame, tuned, near=None if pixels else near, pixels=pixels or None, door=believed, occluders=own_parts(ctx))
    x, y, yaw = float(fit.p[0]), float(fit.p[1]), _wrap(float(fit.p[2]))
    extra = {"err_deg": round(fit.err_deg, 2), **fit.brief()}
    if fit.door_deg is not None:
        extra["door_deg"] = round(fit.door_deg, 1)
        # An image that reads the door replaces whatever door state was believed before.
        ctx.memory["door"] = {"deg": round(float(fit.door_deg), 1), "source": "image"}
    ctx.world.put("microwave", "microwave", (x, y, 0.0), yaw=yaw, source="head", err_m=round(fit.err_m, 4), frame_id=frame.frame_id, extra=extra)
    return x, y, yaw


def door_deg(ctx: SkillContext, at: Sequence[float]) -> Optional[float]:
    frame = ctx.frame()
    fit = fit_door(frame, at, _tuned(ctx, MICROWAVE), occluders=own_parts(ctx))
    return None if fit is None else fit.door_deg


def plate(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None, support_z: Optional[float] = None) -> np.ndarray:
    sc = _scene()
    tuned = _tuned(ctx, PLATE)
    support = sc.worktop_z if support_z is None else float(support_z)
    inside = abs(support - sc.microwave.floor_z) < 0.02
    at = None
    if inside:
        rec = ctx.world.get("microwave")
        if rec is None or rec.yaw is None:
            raise Fail("not_found", "a plate inside the microwave is looked for through its opening: measure the microwave first")
        at = (rec.pos[0], rec.pos[1], float(rec.yaw))
    rec = ctx.world.get("plate")
    near = rec.pos if rec is not None and abs((rec.extra or {}).get("support_z", sc.worktop_z) - support) < 0.02 else None
    beside = None   # nothing says where it is: on the free worktop beside the microwave, when that has been measured
    if not pixels and near is None and not inside and (mw_rec := ctx.world.get("microwave")) is not None and mw_rec.yaw is not None:
        beside = (mw_rec.pos[0], mw_rec.pos[1], float(mw_rec.yaw))
    mw = sc.microwave
    if not pixels and near is not None:
        aim(ctx, near, 0.15)
    elif not pixels and at is not None:
        aim(ctx, known.to_world(at, [mw.opening_x + 0.16, mw.opening_mid, support]), 0.15)
    elif beside is not None:
        x_mid = mw.worktop_front_x + (sc.plate_radius + float(tuned["free_in_m"])) / 2
        aim(ctx, known.to_world(beside, [x_mid, mw.right - sc.measured["free_worktop_right"] / 2, support]), 0.2)
    frame = ctx.frame()
    parts = own_parts(ctx)
    try:
        fit = fit_plate(frame, tuned, pixels=pixels or None, near=near, support_z=support, microwave_at=at, beside=beside, occluders=parts)
    except Fail as e:
        # inside the microwave a plate is there (the task says so): where it most likely stands, rather than nothing
        if at is None or e.reason not in ("not_found", "bad_fit"):
            raise
        fit = likeliest_plate(frame, tuned, at, support, occluders=parts, why=e.why)
    centre = np.array([float(fit.p[0]), float(fit.p[1]), float(fit.p[2])])
    ctx.world.put("plate", "plate", centre, size={"radius": sc.plate_radius}, source="head", err_m=round(fit.err_m, 4), frame_id=frame.frame_id,
                  extra={"support_z": support, **fit.brief()})
    return centre


def held_plate(ctx: SkillContext, arm: str, centre: Sequence[float], ahead_m: float) -> Tuple[Fit, np.ndarray, str]:
    """How the plate in a hand hangs, from a head image aimed at centre: the fit, the rim's world centre, frame_id."""
    aim(ctx, centre, 0.15)
    frame = ctx.frame()
    tip, finger = np.asarray(ctx.tip(arm), float), np.asarray(ctx.finger(arm), float)
    fit = fit_held_plate(frame, _tuned(ctx, PLATE), tip, finger, ahead_m, occluders=own_parts(ctx, plate=False))
    return fit, held_axes(tip, finger, fit.p)[0], frame.frame_id
