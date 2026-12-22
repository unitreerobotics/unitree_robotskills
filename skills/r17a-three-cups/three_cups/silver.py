"""Detect the inverted silver cups on the calibrated table at 320 by 180."""

import cv2
import numpy as np

TOP = 0.080
FOOT = 0.007
GRID = np.dstack(np.meshgrid(np.arange(320), np.arange(180))).astype(np.float32)
SAMPLE = np.dstack(np.meshgrid(np.arange(0, 321, 10), np.arange(0, 181, 10))).reshape(-1, 2)
NEIGHBORHOOD = np.ones((17, 17), np.uint8)


def _ring(rx, ry, lower=False):
    # Expected projected radii at the observation pose. A soft band tolerates
    # perspective, small changes of range and blur during a swap.
    y, x = np.mgrid[-17:18, -17:18].astype(np.float32)
    x /= rx
    y /= ry
    k = np.exp(-0.5 * ((np.hypot(x, y) - 1) / 0.105) ** 2)
    if lower:
        k *= np.clip(2 * y + 0.45, 0, 1)
    return k / k.sum(), x, y


def _kernels():
    k, x, y = _ring(11.5, 9.8)
    rim = k * x * x, k * y * y, 2 * k * x * y
    k, x, y = _ring(13.7, 11.7, True)
    return rim, (k * x, k * y), _ring(12.5, 10.6, True)[0]


RIM, EDGE, BAND = _kernels()


def _foot_map(geo, pose):
    # The rim and foot are not concentric in the image, especially at the
    # sides. Interpolate the displacement field of the two calibrated planes.
    xy = geo.on_plane(pose, 4 * SAMPLE + 1.5, TOP)
    valid = np.isfinite(xy).all(axis=1)
    z = np.full(valid.sum(), FOOT)
    offset = np.full(SAMPLE.shape, -500, np.float32)
    if valid.any():
        xyz = np.column_stack((xy[valid], z))
        offset[valid] = (geo.project(pose, xyz) - 1.5) / 4 - SAMPLE[valid]
    return GRID + cv2.resize(offset.reshape(19, 33, 2), (330, 190))[5:185, 5:325]


def _filter(im, kernel):
    return cv2.filter2D(im, -1, kernel)


def _response(small, geo, pose):
    im = cv2.resize(small, (320, 180), interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    white = max(90, np.percentile(gray[::6, ::6], 75))
    gray = cv2.convertScaleAbs(gray, alpha=200 / white).astype(np.float32)
    dx = cv2.Sobel(gray, -1, 1, 0, scale=0.125)
    dy = cv2.Sobel(gray, -1, 0, 1, scale=0.125)
    mag = cv2.magnitude(dx, dy)
    # Reflective rims reverse contrast. Accumulate squared radial gradients.
    x, y = dx / np.maximum(mag, 24), dy / np.maximum(mag, 24)
    rim = _filter(x * x, RIM[0]) + _filter(y * y, RIM[1]) + _filter(x * y, RIM[2])
    # A hand can hide the entire top. Look separately for the lower arc,
    # the narrow dark band inside it, and a patch of silver wall.
    norm = np.maximum(mag, 9)
    edge = _filter(dx / norm, EDGE[0]) + _filter(dy / norm, EDGE[1])
    dark = np.clip((cv2.GaussianBlur(gray, (13, 13), 2.6) - gray) / 24, 0, 1)
    band = _filter(dark, BAND)
    br = im[:, :, 0].astype(np.float32) - im[:, :, 2]
    metal = (
        np.clip((br + 4) / 8, 0, 1)
        * np.clip((gray - 24) / 28, 0, 1)
        * np.clip((182 - gray) / 36, 0, 1)
    )
    disk = cv2.blur(metal, (16, 14))
    base = _foot_map(geo, pose)
    edge = cv2.remap(edge, base, None, cv2.INTER_LINEAR)
    band = cv2.remap(band, base, None, cv2.INTER_LINEAR)
    base[:, :, 1] += 4
    wall = cv2.remap(cv2.blur(metal, (16, 11)), base, None, cv2.INTER_LINEAR)
    score = rim + 0.70 * edge + 0.12 * wall + 0.05 * disk + 0.88 * band
    return score, rim, edge, wall, disk


def silver_cups(small, geo, pose, hints=()):
    score, rim, edge, wall, disk = _response(small, geo, pose)
    # Require a strong complete detection for a new cup. A previously seen
    # cup may be supported by its foot alone, within reach of that track.
    peak = (score == cv2.dilate(score, NEIGHBORHOOD)) & (score > 0.76)
    peak &= (edge >= 0.13) & ((wall >= 0.08) | ((rim >= 0.20) & (edge >= 0.50)))
    # When the cup is raised off the table its foot no longer falls at the
    # calibrated location. A distinct rim and metal directly below can stand alone.
    rim_peak = (rim == cv2.dilate(rim, NEIGHBORHOOD)) & (rim > 0.26) & (disk > 0.08)
    strong = rim_peak & (rim > 0.43)
    strong[:-14] &= disk[14:] > 0.32
    strong[-14:] = False
    # During a close pass the front cup hides the rear cup's foot. Keep
    # local rim maxima until we can check them against each track in metres.
    visible = rim_peak & ((wall > 0.38) | (disk > 0.32))
    y, x = np.nonzero(peak | strong | visible)
    # A clipped top can support a track but cannot start one at the border.
    keep = (x >= 13) & (x <= 306) & (y >= 4) & (y < 150)
    y, x = y[keep], x[keep]
    if not len(x):
        return []
    xy = geo.on_plane(pose, np.column_stack((x, y)) * 4 + 2, TOP)
    dist = np.full(len(x), np.inf)
    for hint in hints:
        dist = np.minimum(dist, np.linalg.norm(xy - hint, axis=1))
    valid = np.isfinite(xy).all(axis=1)
    near = dist < 0.092
    full = peak[y, x] & (score[y, x] > 1.03) & (rim[y, x] > 0.18) & (wall[y, x] > 0.20)
    full = (full | strong[y, x]) & (y >= 8)
    partial = near & peak[y, x] & ((rim[y, x] > 0.16) | (edge[y, x] > 0.49))
    local_rim = visible[y, x] & (dist < 0.032)
    valid &= full | partial | local_rim
    rank = score[y, x] + 0.48 * rim[y, x] + 0.12 * disk[y, x]
    # A crisp rim is the most direct measurement of the cup centre.
    rank = np.maximum(rank, np.where(strong[y, x], 1.1 + rim[y, x], 0.0))
    rank = np.maximum(rank, np.where(local_rim, 0.84 + rim[y, x], 0.0))
    # Rank before truncation so that static clutter cannot displace a
    # supported observation during a wrist turn.
    rank += 0.10 * np.maximum(0, 1 - dist / 0.06)
    if len(hints) == 3:
        rank += 0.55 * near
    groups = []
    for i in np.argsort(-rank):
        if not valid[i]:
            continue
        if all(np.linalg.norm(p - xy[i]) >= 0.068 for p in groups):
            groups.append(xy[i])
            if len(groups) == 3:
                break
    return groups
