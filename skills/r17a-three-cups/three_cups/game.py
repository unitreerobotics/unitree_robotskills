"""Track observations for one round. The calling agent owns game decisions."""

from base64 import b64encode
from collections import deque
from copy import deepcopy

import cv2
import numpy as np

from .tracking import Tracker
from .vision import CENTER_HEIGHT


class Game:
    def __init__(self, camera=None):
        self.camera = camera
        self.stamp = None
        self.epoch = 0
        self._reset_tracks()

    def _reset_tracks(self):
        self.tracker = Tracker()
        self.epoch += 1
        self.target = self.ball = self.pixels = None
        self.centers = {}
        self.stationary = {}
        self.samples = deque(maxlen=80)
        self.latest = self.last_visible = self.first_missing = None
        if self.camera is not None:
            self.camera.flow.prev = None
            self.camera.last_scan = -np.inf

    def _check_time(self, t):
        if (
            type(t) not in (float, int)
            or not np.isfinite(t)
            or (self.stamp is not None and t <= self.stamp)
        ):
            raise ValueError("Capture time must be finite and strictly increasing")

    def frame(self, t, bgr, table_from_camera):
        """Feed a calibrated 1280x720 frame. Pixel centers refer to the source image."""
        self._check_time(t)
        if self.camera is None:
            raise ValueError("Supply Camera(K, dist) to Game for image input")
        cups, ball, pose = self.camera.detect(
            bgr, t, table_from_camera, self.tracker, self.target is not None
        )
        return self._update(t, cups, ball, bgr, pose)

    def observe(self, t, cups, ball=None):
        """Feed unordered table XY detections in metres. Initial order sets IDs."""
        self._check_time(t)
        if not isinstance(cups, (list, tuple, np.ndarray)) or len(cups) > 3:
            raise ValueError("Provide up to three cup centers")
        points = [np.array(p, dtype=float) for p in cups]
        if ball is not None:
            ball = np.array(ball, dtype=float)
        for p in points + ([] if ball is None else [ball]):
            if p.shape != (2,) or not np.isfinite(p).all():
                raise ValueError("Each detection must be a finite XY pair")
        return self._update(t, points, ball)

    def _update(self, t, points, ball, image=None, pose=None):
        self.stamp = t
        self.tracker.step(points, t, None if self.target is None else self.target - 1)
        tracks = self.tracker.tracks
        reason = self.tracker.reason
        if self.tracker.lost or (
            self.target is None
            and tracks
            and (len(points) > len(tracks) or any(t - tr.seen > 0.18 for tr in tracks))
        ):
            reason = reason or "Cup IDs changed"
            self._reset_tracks()
            self.tracker.step(points, t)
        self.centers = {
            i: tr.x[:2].copy() for i, tr in enumerate(self.tracker.tracks, 1) if tr.seen == t
        }
        # Retain continuous stillness for each visible cup, even during agent latency.
        steady = {}
        for i, point in self.centers.items():
            anchor, since = self.stationary.get(i, (point, t))
            steady[i] = (point, t) if np.linalg.norm(point - anchor) > 0.012 else (anchor, since)
        self.stationary = steady
        self.ball = None if ball is None else ball.tolist()
        self.pixels = None
        if image is not None:
            self.pixels = {
                i: np.rint(self.camera.project(pose, self.camera.at(p, CENTER_HEIGHT))[0])
                .astype(int)
                .tolist()
                for i, p in self.centers.items()
            }
        state = self.state()
        sample = {k: state[k] for k in ("t", "cups", "ball", "pixels") if k in state}
        thumb = (
            None if image is None else cv2.resize(image, (320, 180), interpolation=cv2.INTER_AREA)
        )
        self.latest = (deepcopy(sample), thumb)
        if not self.samples or t - self.samples[-1][0]["t"] >= 0.14:
            self.samples.append(self.latest)
        # Preserve both sides of a change in visibility without inferring a cover.
        if ball is not None:
            self.last_visible, self.first_missing = self.latest, None
        elif self.last_visible is not None and self.first_missing is None:
            self.first_missing = self.latest
        if reason:
            state["reason"] = reason
        return state

    def state(self):
        info = dict(
            t=self.stamp,
            epoch=self.epoch,
            cups={i: p.tolist() for i, p in self.centers.items()},
            ball=None if self.ball is None else self.ball.copy(),
            target=self.target,
            settled=self.target in self.stationary
            and self.stamp - self.stationary[self.target][1] >= 0.35,
        )
        if self.pixels is not None:
            info["pixels"] = deepcopy(self.pixels)
        return info

    def evidence(self, images=True, after=None):
        """Collect a short trace and time-ordered samples only when the agent asks."""
        if self.latest is None:
            raise ValueError("Need a new observation")
        if after is None:
            after = self.stamp - 3
        if type(after) not in (float, int) or not np.isfinite(after) or after > self.stamp:
            raise ValueError("Invalid history start time")
        samples = [s for s in self.samples if s[0]["t"] >= after]
        if not samples or samples[-1] is not self.latest:
            samples.append(self.latest)

        def evenly(n):
            return [
                samples[i]
                for i in np.linspace(0, len(samples) - 1, min(n, len(samples)), dtype=int)
            ]

        info = self.state()
        info["trace"] = [
            dict(t=s["t"], cups={i: [round(v, 3) for v in xy] for i, xy in s["cups"].items()})
            for s, _ in evenly(16)
        ]
        frames = {f[0]["t"]: f for f in (*evenly(6), self.last_visible, self.first_missing) if f}
        info["keyframes"] = []
        for t in sorted(frames):
            sample, thumb = frames[t]
            item = deepcopy(sample)
            if images and thumb is not None:
                ok, jpg = cv2.imencode(".jpg", thumb, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if not ok:
                    raise ValueError("Could not encode keyframe")
                item["image"] = "data:image/jpeg;base64," + b64encode(jpg).decode("ascii")
            info["keyframes"].append(item)
        return info

    def select(self, cup_id, epoch):
        """Bind the agent's choice to a physical ID, or pass None to release it."""
        if (
            type(epoch) is not int
            or epoch != self.epoch
            or (cup_id is not None and (type(cup_id) is not int or cup_id not in self.centers))
        ):
            raise ValueError("Stale decision or invisible cup")
        self.target = cup_id
        self.epoch += 1
        return self.state()

    def reveal(self, now, epoch, since):
        """Resolve a fresh position only if stable since the agent's input frame."""
        state = self.state()
        if (
            type(epoch) is not int
            or epoch != self.epoch
            or not state["settled"]
            or type(now) not in (float, int)
            or not 0 <= now - self.stamp <= 0.25
            or type(since) not in (float, int)
            or not self.stationary[self.target][1] <= since <= self.stamp
            or now - since > 5
        ):
            raise ValueError("Need fresh evidence of a continuously visible, stationary cup")
        return dict(epoch=epoch, t=self.stamp, cup=self.target, xy=state["cups"][self.target])

    def answered(self, epoch):
        """Discard pre-reach tracks after pointing. The agent keeps the round open."""
        if type(epoch) is not int or epoch != self.epoch:
            raise ValueError("Stale completion")
        self._reset_tracks()
        return self.state()
