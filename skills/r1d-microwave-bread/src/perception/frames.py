"""Camera frames: each image kept by id with its calibration (K, distortion, camera pose), and pixel geometry."""
from __future__ import annotations

import io
import math
import threading
from collections import OrderedDict
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np
from PIL import Image


def encode_jpeg(rgb: np.ndarray, quality: int = 80) -> bytes:
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, "JPEG", quality=quality)
    return buf.getvalue()


@dataclass
class Frame:
    frame_id: str
    t: float
    camera: str
    rgb: np.ndarray
    depth_m: Optional[np.ndarray] = None  # float32 meters; NaN marks an invalid pixel
    K: Optional[np.ndarray] = None  # 3x3 intrinsics, None when not calibrated
    T_world_cam: Optional[np.ndarray] = None  # 4x4, OpenCV convention (x right, y down, z forward)
    meta: Dict[str, Any] = field(default_factory=dict)  # audit only, never returned to the model
    dist: Optional[Dict[str, Any]] = None  # {"model": "fisheye"|"pinhole", "coeffs": [...], "depth": "z"|"range"}
    depth_fn: Optional[Callable[[], np.ndarray]] = None  # computes depth_m on first use (load_depth)
    _depth_lock: threading.Lock = field(default_factory=threading.Lock, repr=False, compare=False)

    def load_depth(self) -> Optional[str]:
        """Compute depth_m on demand via depth_fn; returns the error text on failure (retried next call), else None."""
        with self._depth_lock:
            if self.depth_m is not None or self.depth_fn is None:
                return None
            try:
                self.depth_m = self.depth_fn()
            except Exception as e:
                return f"{type(e).__name__}: {e}"
            self.depth_fn = None  # what it held (the stereo pair) is no longer needed
            return None

    def sample_depth(self, u: float, v: float, window: int = 2) -> Optional[float]:
        """Median of valid depth around a pixel. Returns None when nothing there is valid."""
        if self.depth_m is None:
            return None
        h, w = self.depth_m.shape
        iu, iv = int(round(u)), int(round(v))
        if not (0 <= iu < w and 0 <= iv < h):
            return None
        patch = self.depth_m[max(0, iv - window):iv + window + 1, max(0, iu - window):iu + window + 1]
        valid = patch[np.isfinite(patch)]
        return float(np.median(valid)) if valid.size else None

    def deproject(self, u: float, v: float, depth: float) -> Optional[np.ndarray]:
        """Pixel plus depth to a world point. None until the camera is calibrated."""
        if self.K is None or self.T_world_cam is None:
            return None
        xy = undistort_point(self.K, self.dist, u, v)
        if xy is None:
            return None
        ray = np.array([xy[0], xy[1], 1.0])
        if (self.dist or {}).get("depth") == "range":
            p = ray / np.linalg.norm(ray) * depth
        else:
            p = ray * depth
        return self.T_world_cam[:3, :3] @ p + self.T_world_cam[:3, 3]

    def floor_point(self, u: float, v: float, max_range_m: float = 4.0) -> Optional[np.ndarray]:
        """Where the pixel's ray meets the floor (world z = 0), for a pixel showing something flat on the floor; None
        beyond max_range_m or before calibration."""
        return self.plane_point(u, v, 0.0, max_range_m)

    def plane_point(self, u: float, v: float, z: float, max_range_m: float = 4.0) -> Optional[np.ndarray]:
        """Where the pixel's ray, going down, meets the level plane at world height z; None beyond max_range_m or
        before calibration."""
        if self.K is None or self.T_world_cam is None:
            return None
        xy = undistort_point(self.K, self.dist, u, v)
        if xy is None:
            return None
        d = self.T_world_cam[:3, :3] @ np.array([xy[0], xy[1], 1.0])
        d /= np.linalg.norm(d)
        o = self.T_world_cam[:3, 3]
        if d[2] > -1e-3 or o[2] <= z:
            return None
        s = (z - o[2]) / d[2]
        return o + s * d if s <= max_range_m else None

    def up_in_image_deg(self) -> Optional[float]:
        """World up in this image, in degrees clockwise from the image's top (90: toward the right); None before
        calibration or for a camera within about 6 degrees of vertical."""
        if self.T_world_cam is None:
            return None
        up = self.T_world_cam[:3, :3].T @ np.array([0.0, 0.0, 1.0])   # in camera axes: x right, y down, z forward
        if math.hypot(up[0], up[1]) < 0.1:
            return None
        return float(math.degrees(math.atan2(up[0], -up[1])))


def undistort_point(K: np.ndarray, dist: Optional[Dict[str, Any]], u: float, v: float, iters: int = 30,
                    tol_px: float = 0.2) -> Optional[tuple]:
    """Pixel to normalized pinhole coordinates (x, y), or None where the inversion does not converge. pinhole: OpenCV
    rational k1, k2, p1, p2, k3, k4, k5, k6; fisheye: OpenCV equidistant k1..k4."""
    xd, yd = (u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1]
    model = (dist or {}).get("model", "pinhole")
    c = [float(x) for x in ((dist or {}).get("coeffs") or [])]
    if not any(c) and model != "fisheye":   # an equidistant fisheye bends even with no coefficients
        return xd, yd
    if model == "fisheye":
        k = (c + [0.0] * 4)[:4]
        theta_d = float(np.hypot(xd, yd))
        if theta_d < 1e-12:
            return xd, yd
        theta = theta_d
        for _ in range(iters):
            t2 = theta * theta
            theta = theta_d / (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)
        scale = np.tan(theta) / theta_d
        return xd * scale, yd * scale
    k1, k2, p1, p2, k3, k4, k5, k6 = (c + [0.0] * 8)[:8]

    def distort(x: float, y: float) -> tuple:
        r2 = x * x + y * y
        radial = (1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3) / (1 + k4 * r2 + k5 * r2 ** 2 + k6 * r2 ** 3)
        return (x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)
    x, y = xd, yd
    for _ in range(iters):
        r2 = x * x + y * y
        radial = (1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3) / (1 + k4 * r2 + k5 * r2 ** 2 + k6 * r2 ** 3)
        if radial <= 0:
            return None
        dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        x, y = (xd - dx) / radial, (yd - dy) / radial
    ex, ey = distort(x, y)
    if np.hypot((ex - xd) * K[0, 0], (ey - yd) * K[1, 1]) > tol_px:
        return None
    return x, y


class FrameRegistry:
    """Bounded, thread-safe store. Old frames are dropped because depth arrays are large."""

    def __init__(self, capacity: int = 32):
        self._frames: "OrderedDict[str, Frame]" = OrderedDict()
        self._lock = threading.Lock()
        self._capacity = capacity
        self._next = 0

    def add(self, t: float, camera: str, rgb: np.ndarray, **kw: Any) -> Frame:
        with self._lock:
            self._next += 1
            frame = Frame(frame_id=f"f{self._next:05d}", t=t, camera=camera, rgb=rgb, **kw)
            self._frames[frame.frame_id] = frame
            while len(self._frames) > self._capacity:
                self._frames.popitem(last=False)
            return frame

    def get(self, frame_id: str) -> Optional[Frame]:
        with self._lock:
            return self._frames.get(frame_id)


def parse_points(points: Any) -> List[Tuple[float, float]]:
    """Accept [[u, v], ...] and validate it, since this comes straight from the model."""
    if not isinstance(points, (list, tuple)) or not points or len(points) > 32:
        raise ValueError("points must be a list of 1 to 32 [u, v] pixel pairs")
    out = []
    for p in points:
        if not isinstance(p, (list, tuple)) or len(p) != 2:
            raise ValueError("each point must be [u, v]")
        out.append((float(p[0]), float(p[1])))
    return out
