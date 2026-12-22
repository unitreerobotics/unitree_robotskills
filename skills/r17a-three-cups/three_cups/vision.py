"""OpenCV wrist images and a known camera pose, in tabletop metres."""

import cv2
import numpy as np

from .silver import silver_cups
from .tracking import Flow

CENTER_HEIGHT = 0.045


def orange_ball(small):
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (10, 110, 80), (38, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        x, y, w, h = cv2.boundingRect(contour)
        u, v = x + w / 2, y + h / 2
        if (
            0.06 * 640 < u < 0.94 * 640
            and 0.04 * 360 < v < 0.96 * 360
            and 0.55 < w / h < 1.8
            and max(w, h) < 65
            and cv2.contourArea(contour) >= max(45, 0.48 * w * h)
        ):
            return [2 * u, 2 * v]


class Camera:
    def __init__(self, K, dist=None):
        self.K = np.array(K, dtype=float)
        self.dist = np.zeros(5) if dist is None else np.array(dist, dtype=float).ravel()
        if (
            self.K.shape != (3, 3)
            or not np.isfinite(self.K).all()
            or min(self.K[0, 0], self.K[1, 1]) <= 0
            or not np.allclose(self.K[2], [0, 0, 1])
            or self.dist.size not in (4, 5, 8, 12, 14)
            or not np.isfinite(self.dist).all()
        ):
            raise ValueError("Invalid OpenCV camera intrinsics")
        self.flow = Flow()
        self.last_scan = -np.inf

    @staticmethod
    def at(xy, height):
        return np.array([*xy, height], dtype=float)

    def project(self, pose, pts):
        origin, rotation = pose
        pc = (np.atleast_2d(pts) - origin) @ rotation
        if np.any(pc[:, 2] < 0.02):
            raise ValueError("Point behind camera")
        return cv2.projectPoints(pc, np.zeros(3), np.zeros(3), self.K, self.dist)[0].reshape(-1, 2)

    def on_plane(self, pose, uv, height):
        origin, rotation = pose
        xy = cv2.undistortPoints(np.array(uv, float).reshape(-1, 1, 2), self.K, self.dist).reshape(
            -1, 2
        )
        rays = np.c_[xy, np.ones(len(xy))] @ rotation.T
        with np.errstate(invalid="ignore", divide="ignore"):
            depth = (height - origin[2]) / rays[:, 2]
            depth[(depth < 0.035) | (depth > 1.0)] = np.nan
            return (origin + depth[:, None] * rays)[:, :2]

    def detect(self, frame, stamp, table_from_camera, tracker, locked):
        if frame is None or frame.shape != (720, 1280, 3) or frame.dtype != np.uint8:
            raise ValueError("Expected a 1280x720 BGR image")
        T = np.array(table_from_camera, float)
        if T.shape != (4, 4) or not np.isfinite(T).all() or not np.allclose(T[3], [0, 0, 0, 1]):
            raise ValueError("Expected a 4x4 camera-to-table transform")
        R = T[:3, :3]
        if (
            not np.allclose(R.T @ R, np.eye(3), atol=1e-5)
            or np.linalg.det(R) < 0.999
            or T[2, 3] <= 0
        ):
            raise ValueError("Invalid camera pose above the table")
        pose = T[:3, 3], R
        small = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
        ball = orange_ball(small)
        if ball is not None:
            ball = self.on_plane(pose, [ball], 0)[0]
            if not np.isfinite(ball).all():
                ball = None
        tracks = tracker.tracks
        flow = self.flow.measure(self, pose, small, tracks, CENTER_HEIGHT, stamp)
        if (
            locked
            and len(flow) == 3
            and stamp - self.last_scan < 0.065
            and ball is None
            and all(np.linalg.norm(flow[i] - tr.measured) < 0.005 for i, tr in enumerate(tracks))
            and all(np.linalg.norm(flow[i] - flow[j]) > 0.10 for i, j in ((0, 1), (0, 2), (1, 2)))
        ):
            groups = list(flow.values())
        else:
            hints = [
                flow.get(i, tr.x[:2] + tr.x[2:] * (stamp - tracker.last))
                for i, tr in enumerate(tracks)
                if 0 < stamp - tr.seen < 0.18
            ]
            groups = self.flow.fuse(silver_cups(small, self, pose, hints), flow)
            self.last_scan = stamp
        groups.sort(key=lambda xy: self.project(pose, self.at(xy, CENTER_HEIGHT))[0, 0])
        return groups, ball, pose
