"""Table XY tracking in metres. Internal indices start at zero."""

import itertools
import cv2
import numpy as np


class Track:
    def __init__(self, xy, t):
        self.x = np.r_[xy, 0.0, 0.0]
        self.P = np.diag([0.006**2] * 2 + [0.35**2] * 2)
        self.seen = t
        self.measured = xy.copy()

    def predict(self, dt):
        identity = np.eye(2)
        F = np.eye(4)
        F[:2, 2:] = dt * identity
        G = np.vstack([0.5 * dt**2 * identity, dt * identity])
        # Rapid swaps reverse direction in a few frames. Allow more acceleration
        # in motion while keeping the low-noise estimate on a stationary table.
        accel = min(55.0, 8.0 + 85.0 * np.linalg.norm(self.x[2:]))
        self.P = F @ self.P @ F.T + accel**2 * (G @ G.T)
        self.x = F @ self.x

    def update(self, xy, t):
        self.measured = xy.copy()
        K = self.P[:, :2] @ np.linalg.inv(self.P[:2, :2] + 0.005**2 * np.eye(2))
        self.x += K @ (xy - self.x[:2])
        self.x[2:] *= min(1.0, 1.6 / max(0.01, np.linalg.norm(self.x[2:])))
        self.P -= K @ self.P[:2]
        self.seen = t


class Tracker:
    def __init__(self):
        self.reason = ""
        self.tracks = []
        self.last = None
        self.lost = False

    def step(self, obs, t, target=None):
        if self.lost:
            return
        if not self.tracks:
            if 0 < len(obs) <= 3 and all(
                np.linalg.norm(a - b) > 0.055 for a, b in itertools.combinations(obs, 2)
            ):
                self.tracks = [Track(p, t) for p in obs]  # sorted left to right at init ONLY
                self.last = t
            return
        dt = t - self.last
        if dt <= 0:
            return
        if dt > 0.18:
            self.reason = f"Frame gap {dt * 1000:.0f} ms"
            self.lost = True
            return
        self.last = t
        # A wrist turn can take other cups out of view. Never recycle a missing
        # ID into a new detection. Reinitialize explicitly to select a lost cup.
        inactive = [t - tr.seen > 0.18 for tr in self.tracks]
        if target is not None and not 0 <= target < len(self.tracks):
            self.reason = "Missing cup ID"
            self.lost = True
            return
        if all(inactive) or (target is not None and inactive[target]):
            if target is not None:
                gap = t - self.tracks[target].seen
                self.reason = f"Cup {target + 1} unseen for {gap * 1000:.0f} ms"
            self.lost = True
            return
        for tr, gone in zip(self.tracks, inactive):
            if not gone:
                tr.predict(dt)
        # Global assignment with an explicit no-observation option for each cup.
        cost = np.array([[np.linalg.norm(tr.x[:2] - p) for p in obs] for tr in self.tracks])
        cost[inactive, :] = 1.0
        # A rapid reversal can exceed the usual residual speed. Use the wider
        # gate only when all three tracks have independent, current observations.
        complete = len(obs) == len(self.tracks) == 3 and not any(inactive)
        limit = 2.35 if complete else 1.22
        choices = [
            [-1] + list(np.flatnonzero(row < min(0.095, 0.024 + limit * (t - tr.seen))))
            for row, tr in zip(cost, self.tracks)
        ]
        ranked = []
        for order in itertools.product(*choices):
            picked = [i for i in order if i >= 0]
            if len(set(picked)) == len(picked):
                ranked.append(
                    (sum(0.10 if j < 0 else cost[i, j] for i, j in enumerate(order)), order)
                )
        ranked.sort()
        chosen = ranked[0][1]
        if len(ranked) > 1 and ranked[1][0] - ranked[0][0] < 0.009:
            # Do not discard the target just because the other two cups overlap.
            close = [order for score, order in ranked if score - ranked[0][0] < 0.009]
            # A single distant blob may barely beat "unobserved". With no
            # competing identity, skip that measurement and keep the original
            # expiry time. A real competition for an ID still stops tracking.
            without_target = tuple(-1 if i == target else j for i, j in enumerate(chosen))
            only_miss = close == [chosen, without_target]
            if target is None or (
                not only_miss and any(o[target] != chosen[target] for o in close)
            ):
                self.reason = "Ambiguous cup assignment"
                self.lost = True
                return
            chosen = tuple(j if all(o[i] == j for o in close) else -1 for i, j in enumerate(chosen))
        for tr, j in zip(self.tracks, chosen):
            if j >= 0:
                # At lower frame rates the acceleration model can overcorrect
                # speed on reversals. Blend measured displacement and prior speed.
                velocity = 0.74 * (obs[j] - tr.measured) / (t - tr.seen) + 0.26 * tr.x[2:]
                tr.update(obs[j], t)
                tr.x[2:] = velocity * min(1.0, 1.6 / max(0.01, np.linalg.norm(velocity)))
            else:
                # A fast cup can brake or reverse behind a hand. Do not keep
                # extrapolating at full speed after a missed association.
                tr.x[2:] *= 0.15


class Flow:
    """Constrain cup-centre jitter with short optical-flow tracks on each cup."""

    def __init__(self):
        self.prev = None

    def measure(self, geo, pose, small, tracks, height, stamp):
        grey = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        prev, self.prev = self.prev, (grey, pose, stamp)
        if prev is None or not tracks:
            return {}
        old, cam, at = prev
        if at is not None and not 0 < stamp - at < 0.055:
            return {}
        points, owners = [], []
        for i, tr in enumerate(tracks):
            if at is not None and tr.seen != at:
                continue
            try:
                x, y = np.rint(geo.project(cam, geo.at(tr.measured, height))[0] / 2).astype(int)
            except ValueError:
                continue
            x0, y0 = max(0, x - 33), max(0, y - 30)
            if x0 >= 635 or y0 >= 355 or x + 33 < 6 or y + 30 < 6:
                continue
            patch = old[y0 : y + 30, x0 : x + 33]
            corners = cv2.goodFeaturesToTrack(patch, 15, 0.02, 5)
            if corners is not None:
                points.extend(corners.reshape(-1, 2) + [x0, y0])
                owners.extend([i] * len(corners))
        if not points:
            return {}
        a = np.array(points, np.float32)
        b, ok, err = cv2.calcOpticalFlowPyrLK(old, grey, a, None, winSize=(19, 19), maxLevel=2)
        back, valid, _ = cv2.calcOpticalFlowPyrLK(grey, old, b, None, winSize=(19, 19), maxLevel=2)
        d = geo.on_plane(pose, b * 2, height) - geo.on_plane(cam, a * 2, height)
        good = (ok.ravel() > 0) & (err.ravel() < 16) & np.isfinite(d).all(axis=1)
        good &= (valid.ravel() > 0) & (np.linalg.norm(back - a, axis=1) < 1.2)
        owners = np.asarray(owners)
        estimates = {}
        for i, tr in enumerate(tracks):
            own = owners == i
            moves = d[good & own]
            if len(moves) < 5 or len(moves) * 2 < own.sum():
                continue
            median = np.median(moves, axis=0)
            inliers = np.linalg.norm(moves - median, axis=1) < 0.006
            if inliers.sum() < 5 or inliers.sum() < 0.65 * len(moves):
                continue
            # Displacement is relative to the actual previous frame. Adding it
            # to a smoothed position would feed the filter's lag back each frame.
            estimates[i] = tr.measured + median
        return estimates

    @staticmethod
    def fuse(groups, estimates):
        if not groups:
            return groups
        used = set()
        for expected in estimates.values():
            distance = np.linalg.norm(groups - expected, axis=1)
            j = int(np.argmin(distance))
            if j not in used and distance[j] < 0.025 and (distance < 0.035).sum() == 1:
                groups[j] = expected * 0.45 + groups[j] * 0.55
                used.add(j)
        return groups
