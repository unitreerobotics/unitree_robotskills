"""mrsee - table-top perception for the meeting-room task from the head stereo pair, in metric robot coordinates.

No learned model: geometry does the measuring, the agent (an LLM looking at the annotated overview) does the naming.

  V = View(cal, imgL, imgR, head=(pitch, yaw), waist=w, lift=h)       raw 1280 x 1088 eyes (cams.head_frames)
  sc = scan(V, table_h)        -> dict: table (hull / edges in P), objects [...]; each object:
        id, xy (centre of its footprint, P frame, metres), size (length, width), yaw (long axis, rad, in P),
        h (height above the table, m), top (x, y, z_P of its highest part), bgr, area_cm2, px (left-eye pixel box)
  draw(V, sc)                  -> annotated left-eye picture + top-down picture (numbered), for the agent / the log

Frames: P = pelvis frame of selfcal (x forward, y left, z up, origin on the waist axis, rides the lift).
Table plane: z_P = table_h - (0.339 + lift / 1000)   (PELVIS_Z0; it was 0.315 before 2026-11-20).
The top-down picture ("bev") is the left eye re-projected onto a horizontal plane: 1 px = RES m, +x (forward) is
up, +y (left) is left. Things lying flat appear true to size; tall things smear away from the camera.
"""
import math

import cv2
import numpy as np

RES = 0.002                                   # m per bev pixel
X0, X1, Y0, Y1 = 0.15, 1.95, -1.10, 1.10      # bev window in P
PELVIS_Z0 = 0.339                             # pelvis above the floor at lift 0 (selfcal pose.py said 0.315; measured 2026-11-20, see mrlib)

HEAD_K = {"left": np.array([[496.965, 0, 657.046], [0, 497.492, 526.369], [0, 0, 1.0]]),
          "right": np.array([[494.208, 0, 664.32], [0, 494.599, 545.471], [0, 0, 1.0]])}
HEAD_D = {"left": np.array([-0.369391, 4.37147, -0.000178897, -0.000127368, 0.577042, -0.063999, 4.27199, 1.88017]),
          "right": np.array([0.812482, 4.99365, -0.000317252, -4.46895e-05, 0.595793, 1.11661, 5.28869, 2.00763])}

# 2026-11-24: another robot's head camera. When $R1D_SELF_DATA/head_cam_robot.json exists ({"K": {"left": .., "right": ..},
# "D": {...}}, made from that robot's own http://<robot-main-board>:9080/cam_param.txt) it replaces the factory values above.
try:
    import json as _json, os as _os
    _f = _os.path.join(_os.environ.get("R1D_SELF_DATA") or _os.path.expanduser("~/selfcal/data"), "head_cam_robot.json")
    if _os.path.exists(_f):
        _o = _json.load(open(_f))
        HEAD_K = {k: np.array(v, float) for k, v in _o["K"].items()}
        HEAD_D = {k: np.array(v, float) for k, v in _o["D"].items()}
except Exception as _e:  # noqa: BLE001
    print("head_cam_robot.json not used:", _e)
# stereo depth scale. MEASURED 2026-11-19 on the meeting table (top 0.745 m, known from the arm calibration): the
# disparities of 58 000 points lying in the table plane 0.4 .. 1.0 m ahead are 0.957 - 0.963 of what the calibrated
# geometry predicts, the same at every distance (so a scale, not an offset). Uncorrected, the table read 19 mm low
# and things 1 m away 4 cm too far.
STEREO_K = 0.960
MAX_ANGLE = math.radians(66)                  # rays further off the optical axis are not used (lens edge)


def inv(T):
    Ti = np.eye(4); Ti[:3, :3] = T[:3, :3].T; Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


class View:
    def __init__(self, cal, imgL, imgR, head, waist, lift, yaw0=0.0):
        """yaw0: work in a frame turned by yaw0 about the vertical through the waist axis (x along that direction).
        Used when the head looks to the side: everything this View returns is then in that turned frame."""
        self.cal, self.L, self.R = cal, imgL, imgR
        self.head, self.waist, self.lift = tuple(float(v) for v in head), float(waist), float(lift)
        self.yaw0 = float(yaw0)
        c0, s0 = math.cos(-self.yaw0), math.sin(-self.yaw0)
        R0 = np.array([[c0, -s0, 0, 0], [s0, c0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
        self.T = {e: R0 @ cal.head_cam(self.head[0], self.head[1], self.waist, eye=e) for e in ("left", "right")}   # T_frame_cam
        self.img = {"left": imgL, "right": imgR}
        self._rect = None

    def table_z(self, table_h):
        return table_h - (PELVIS_Z0 + self.lift / 1000.0)

    # ------------------------------------------------------------ projection
    def project(self, pts_P, eye="left"):
        """(N,3) points in P -> (N,2) pixels in the raw eye, and a validity mask (in front, inside the usable lens)."""
        p = np.asarray(pts_P, float).reshape(-1, 3)
        Tc = inv(self.T[eye])
        pc = p @ Tc[:3, :3].T + Tc[:3, 3]
        ang = np.arctan2(np.linalg.norm(pc[:, :2], axis=1), pc[:, 2])
        ok = (pc[:, 2] > 0.05) & (ang < MAX_ANGLE)
        uv = np.full((len(p), 2), -1.0)
        if ok.any():
            q, _ = cv2.projectPoints(pc[ok].reshape(-1, 1, 3), np.zeros(3), np.zeros(3), HEAD_K[eye], HEAD_D[eye])
            uv[ok] = q.reshape(-1, 2)
        h, w = self.img[eye].shape[:2]
        ok &= (uv[:, 0] >= 0) & (uv[:, 0] <= w - 1) & (uv[:, 1] >= 0) & (uv[:, 1] <= h - 1)
        return uv, ok

    def ray(self, uv, eye="left"):
        """pixel(s) -> (origin (3,), unit directions (N,3)) in P"""
        uv = np.asarray(uv, float).reshape(-1, 1, 2)
        n = cv2.undistortPoints(uv, HEAD_K[eye], HEAD_D[eye]).reshape(-1, 2)
        d = np.c_[n, np.ones(len(n))]
        d /= np.linalg.norm(d, axis=1)[:, None]
        T = self.T[eye]
        return T[:3, 3].copy(), d @ T[:3, :3].T

    def to_plane(self, uv, z, eye="left"):
        """pixel(s) -> (N,3) points in P where the viewing ray meets the horizontal plane z_P = z"""
        o, d = self.ray(uv, eye)
        t = (z - o[2]) / np.where(np.abs(d[:, 2]) < 1e-9, 1e-9, d[:, 2])
        return o + d * t[:, None]

    def bev(self, z, eye="left", win=(X0, X1, Y0, Y1), res=RES):
        """the eye re-projected onto the plane z_P = z. Returns (image, valid mask)."""
        x0, x1, y0, y1 = win
        xs = np.arange(x1, x0, -res); ys = np.arange(y1, y0, -res)
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        pts = np.c_[gx.ravel(), gy.ravel(), np.full(gx.size, z)]
        uv, ok = self.project(pts, eye)
        mx = uv[:, 0].reshape(gx.shape).astype(np.float32); my = uv[:, 1].reshape(gx.shape).astype(np.float32)
        img = cv2.remap(self.img[eye], mx, my, cv2.INTER_LINEAR, borderValue=0)
        return img, ok.reshape(gx.shape)

    # ------------------------------------------------------------ stereo
    def rectify(self):
        """rectified pair for dense stereo (pinhole, f 430, same size), cached."""
        if self._rect is None:
            E = inv(self.T["left"]) @ self.T["right"]              # T_left_right: right-eye points -> left-eye frame
            R = np.ascontiguousarray(E[:3, :3].T, np.float64)      # x_right = R x_left + t
            t = np.ascontiguousarray((-E[:3, :3].T @ E[:3, 3]).reshape(3, 1), np.float64)
            size = (self.L.shape[1], self.L.shape[0])
            R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(HEAD_K["left"], HEAD_D["left"], HEAD_K["right"], HEAD_D["right"], size, R, t,
                                                         flags=cv2.CALIB_ZERO_DISPARITY, alpha=-1, newImageSize=size)
            f = 430.0
            P1 = P1.copy(); P2 = P2.copy()
            for P in (P1, P2):
                P[0, 0] = P[1, 1] = f; P[0, 2] = size[0] / 2; P[1, 2] = size[1] / 2
            P2[0, 3] = -f * float(np.linalg.norm(t))
            m1 = cv2.initUndistortRectifyMap(HEAD_K["left"], HEAD_D["left"], R1, P1, size, cv2.CV_32FC1)
            m2 = cv2.initUndistortRectifyMap(HEAD_K["right"], HEAD_D["right"], R2, P2, size, cv2.CV_32FC1)
            rl = cv2.remap(self.L, m1[0], m1[1], cv2.INTER_LINEAR); rr = cv2.remap(self.R, m2[0], m2[1], cv2.INTER_LINEAR)
            # the calibrated eye-to-eye rotation leaves a few pixels of vertical offset (MEASURED 2026-11-19: 0 .. -4 px
            # across the picture), enough to ruin block matching: measure it on this pair and shear the right image.
            ax, ay, n, rms = _row_align(rl, rr)
            if ax is not None:
                rr = cv2.remap(rr, ax, ay, cv2.INTER_LINEAR)
            self._rect = dict(R1=R1, P1=P1, m1=m1, m2=m2, f=f, b=float(np.linalg.norm(t)), size=size, rl=rl, rr=rr,
                              align_n=n, align_rms=rms)
        return self._rect

    def rect_px(self, pts_P):
        """P points -> pixels in the rectified left image, depth along its axis"""
        r = self.rectify()
        Tc = inv(self.T["left"])
        pc = np.asarray(pts_P, float).reshape(-1, 3) @ Tc[:3, :3].T + Tc[:3, 3]
        pr = pc @ r["R1"].T
        z = np.maximum(pr[:, 2], 1e-6)
        return np.c_[r["f"] * pr[:, 0] / z + r["size"][0] / 2, r["f"] * pr[:, 1] / z + r["size"][1] / 2], pr[:, 2]

    def rect_to_P(self, u, v, disp):
        r = self.rectify()
        z = r["f"] * r["b"] * STEREO_K / np.maximum(disp, 1e-6)
        pr = np.c_[(u - r["size"][0] / 2) * z / r["f"], (v - r["size"][1] / 2) * z / r["f"], z]
        pc = pr @ r["R1"]                       # R1^T applied to rows
        T = self.T["left"]
        return pc @ T[:3, :3].T + T[:3, 3]

    def disparity(self, max_disp=160):
        r = self.rectify()
        if "disp" not in r:
            gl = cv2.cvtColor(r["rl"], cv2.COLOR_BGR2GRAY); gr = cv2.cvtColor(r["rr"], cv2.COLOR_BGR2GRAY)
            sg = cv2.StereoSGBM_create(minDisparity=4, numDisparities=max_disp, blockSize=5, P1=8 * 25, P2=32 * 25,
                                       uniquenessRatio=12, speckleWindowSize=80, speckleRange=2, disp12MaxDiff=1,
                                       mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
            r["disp"] = sg.compute(gl, gr).astype(np.float32) / 16.0
        return r["disp"]


def _row_align(rl, rr, max_disp=230, max_dy=9):
    """vertical offset of the right rectified image against the left one, dy(x, y) = quadratic surface fitted to patch
    matches. Returns (map_x, map_y for cv2.remap of the right image, n matches, rms px) or (None, None, n, None)."""
    gl = cv2.cvtColor(rl, cv2.COLOR_BGR2GRAY); gr = cv2.cvtColor(rr, cv2.COLOR_BGR2GRAY)
    H, W = gl.shape
    rows = []
    for y in range(120, H - 120, 40):
        for x in range(60, W - 60, 48):
            t = gl[y - 16:y + 16, x - 16:x + 16]
            if t.std() < 12:
                continue
            xa = max(0, x - 16 - max_disp)
            s = gr[y - 16 - max_dy:y + 16 + max_dy, xa:x + 16 + 4]
            res = cv2.matchTemplate(s, t, cv2.TM_CCOEFF_NORMED)
            _, mv, _, ml = cv2.minMaxLoc(res)
            if mv > 0.88 and 0 < ml[1] < 2 * max_dy:
                # sub-pixel in y: parabola through the three scores around the peak
                c0, c1, c2 = res[ml[1] - 1, ml[0]], res[ml[1], ml[0]], res[ml[1] + 1, ml[0]]
                den = c0 - 2 * c1 + c2
                sub = 0.5 * (c0 - c2) / den if abs(den) > 1e-6 else 0.0
                rows.append((x + (ml[0] + xa - (x - 16)), y, ml[1] - max_dy + float(np.clip(sub, -0.5, 0.5))))
    if len(rows) < 20:
        return None, None, len(rows), None
    r = np.array(rows, float)
    xn, yn = (r[:, 0] - W / 2) / W, (r[:, 1] - H / 2) / H          # x of the match in the RIGHT image
    X = np.c_[np.ones(len(r)), xn, yn, xn * yn, xn ** 2, yn ** 2]
    keep = np.ones(len(r), bool)
    for _ in range(5):
        k, *_ = np.linalg.lstsq(X[keep], r[keep, 2], rcond=None)
        e = np.abs(X @ k - r[:, 2])
        keep = e < max(0.8, 2.5 * np.median(e[keep]))
        if keep.sum() < 15:
            return None, None, int(keep.sum()), None
    gx, gy = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    a, b = (gx - W / 2) / W, (gy - H / 2) / H
    dy = k[0] + k[1] * a + k[2] * b + k[3] * a * b + k[4] * a * a + k[5] * b * b
    return gx, (gy + dy).astype(np.float32), int(keep.sum()), float(np.sqrt(np.mean(e[keep] ** 2)))


# ---------------------------------------------------------------- table
def bev_xy(u, v, win=(X0, X1, Y0, Y1), res=RES):
    """bev pixel (col u, row v) -> (x, y) in P"""
    return win[1] - np.asarray(v, float) * res, win[3] - np.asarray(u, float) * res


def xy_bev(x, y, win=(X0, X1, Y0, Y1), res=RES):
    return (win[3] - np.asarray(y, float)) / res, (win[1] - np.asarray(x, float)) / res


def find_table(bev, valid, prior=None):
    """table top in the bev picture = the large compact region of one colour. Returns dict(mask, lab (table colour),
    hull (N,2) bev px, fill) or None.
    prior = the table outline known from the lidar map, (N,2) xy in P: only what lies inside it (6 cm wider) is
    looked at. MEASURED 2026-11-20 at the test site (station at a table corner, arms down, lift 620, window glare on
    the top): without it the dark floor beside the table was taken for the table."""
    lab = cv2.cvtColor(cv2.GaussianBlur(bev, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    ok = valid & (bev.sum(2) > 30)
    if prior is not None:
        pm = np.zeros(valid.shape, np.uint8)
        u, v = xy_bev(np.asarray(prior, float)[:, 0], np.asarray(prior, float)[:, 1])
        cv2.fillPoly(pm, [np.round(np.c_[u, v]).astype(np.int32)], 1)
        pm = cv2.dilate(pm, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * int(0.06 / RES) + 1,) * 2))
        # ... and a blown-out patch (the window mirrored in the top) is not a colour to look for
        sel = ok & (pm > 0) & (lab[..., 0] < 225)
        if sel.sum() > 4000:
            ok = sel
    q = (lab[ok] / np.array([16.0, 8.0, 8.0])).astype(np.int32)
    key = q[:, 0] * 10000 + q[:, 1] * 100 + q[:, 2]
    u, cnt = np.unique(key, return_counts=True)
    best = None
    for k in u[np.argsort(-cnt)[:4]]:
        c = np.array([k // 10000, (k // 100) % 100, k % 100], np.float32) * np.array([16.0, 8.0, 8.0]) + np.array([8.0, 4.0, 4.0])
        m0 = ok & (np.abs(lab[..., 0] - c[0]) < 40) & (np.hypot(lab[..., 1] - c[1], lab[..., 2] - c[2]) < 9)
        if m0.sum() < 2000:
            continue
        c = np.median(lab[m0], axis=0)
        m = ok & (np.abs(lab[..., 0] - c[0]) < 45) & (np.hypot(lab[..., 1] - c[1], lab[..., 2] - c[2]) < 8)
        m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        n, lb, st, _ = cv2.connectedComponentsWithStats(m, connectivity=4)
        if n < 2:
            continue
        i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        comp = (lb == i)
        # score: big and compact (a table top fills its convex hull; a floor seen around a table does not)
        cnts, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        hull = cv2.convexHull(max(cnts, key=cv2.contourArea))
        fill = st[i, cv2.CC_STAT_AREA] / max(1.0, cv2.contourArea(hull))
        score = st[i, cv2.CC_STAT_AREA] * fill ** 2
        if best is None or score > best[0]:
            best = (score, comp, c, hull, fill)
    if best is None:
        return None
    _, comp, c, hull, fill = best
    return {"mask": comp, "lab": c, "hull": hull.reshape(-1, 2), "fill": float(fill)}


def table_edges(tab, valid, win=(X0, X1, Y0, Y1), res=RES):
    """straight edges of the table hull that are really seen (not cut by the picture border / lens edge):
    list of dict(p0, p1 (P xy), length, normal (unit, pointing out of the table), dist (of the line from the P origin))."""
    hull = tab["hull"].astype(np.float32)
    poly = cv2.approxPolyDP(hull.reshape(-1, 1, 2), 0.012 / res, True).reshape(-1, 2)
    c = poly.mean(0)
    out = []
    H, W = valid.shape
    inval = cv2.dilate((~valid).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        L = float(np.linalg.norm(b - a)) * res
        if L < 0.25:
            continue
        s = np.linspace(0.05, 0.95, 25)[:, None]
        pp = a + (b - a) * s
        px = np.clip(pp.astype(int), [0, 0], [W - 1, H - 1])
        bad = inval[px[:, 1], px[:, 0]] | (px[:, 0] < 4) | (px[:, 0] > W - 5) | (px[:, 1] < 4) | (px[:, 1] > H - 5)
        if bad.mean() > 0.3:
            continue
        xa, ya = bev_xy(a[0], a[1], win, res); xb, yb = bev_xy(b[0], b[1], win, res)
        xc, yc = bev_xy(c[0], c[1], win, res)
        d = np.array([xb - xa, yb - ya]); d /= np.linalg.norm(d)
        n = np.array([d[1], -d[0]])
        if n @ (np.array([xc, yc]) - np.array([xa, ya])) > 0:
            n = -n
        out.append({"p0": [float(xa), float(ya)], "p1": [float(xb), float(yb)], "length": L, "normal": n.tolist(),
                    "dist": float(-(n @ np.array([xa, ya])))})
    return out


# ---------------------------------------------------------------- objects
def tall_things(V, tz, m, hmin=0.03, hmax=0.60, cell=0.006, win=(X0, X1, Y0, Y1), res=RES):
    """upright things: the not-table pixels m of the top view, each looked up in the dense stereo -> 3D point -> the
    ones standing hmin .. hmax above the table, clustered in the true top view (no smear). Only not-table pixels are
    asked: block matching on the bare table top gives random depths (MEASURED 2026-11-19: 20 false clusters).
    Returns a list of dict(xy, size, h, top, n, pts (N,3) in P, uv (N,2) rectified-left pixels, rect)."""
    disp = V.disparity()
    ys, xs = np.nonzero(m)
    if len(xs) < 20:
        return []
    px, py = bev_xy(xs, ys, win, res)
    uvr, _ = V.rect_px(np.c_[px, py, np.full(len(px), tz)])
    ui, vi = np.round(uvr[:, 0]).astype(int), np.round(uvr[:, 1]).astype(int)
    ok = (ui >= 0) & (ui < disp.shape[1]) & (vi >= 0) & (vi < disp.shape[0])
    ui, vi = ui[ok], vi[ok]
    key = np.unique(vi.astype(np.int64) * 100000 + ui)                 # several top-view pixels share one camera pixel
    vv, uu = (key // 100000).astype(int), (key % 100000).astype(int)
    d = disp[vv, uu]
    g = d > 4.5
    uu, vv, d = uu[g], vv[g], d[g]
    if len(uu) < 20:
        return []
    P3 = V.rect_to_P(uu.astype(float), vv.astype(float), d)
    hz = P3[:, 2] - tz
    k = (hz > hmin) & (hz < hmax) & (P3[:, 0] > X0) & (P3[:, 0] < X1) & (P3[:, 1] > Y0) & (P3[:, 1] < Y1)
    P3, hz, uu, vv = P3[k], hz[k], uu[k], vv[k]
    if len(P3) < 20:
        return []
    nx, ny = int((X1 - X0) / cell) + 1, int((Y1 - Y0) / cell) + 1
    ix = np.clip(((P3[:, 0] - X0) / cell).astype(int), 0, nx - 1); iy = np.clip(((P3[:, 1] - Y0) / cell).astype(int), 0, ny - 1)
    occ = np.zeros((nx, ny), np.float32)
    np.add.at(occ, (ix, iy), 1.0)
    mm = (occ >= 2).astype(np.uint8)
    mm = cv2.dilate(mm, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    n, lb = cv2.connectedComponents(mm, connectivity=8)
    lab = lb[ix, iy]
    out = []
    for i in range(1, n):
        sel = lab == i
        if sel.sum() < 50:
            continue
        p, h_ = P3[sel], hz[sel]
        h = float(np.percentile(h_, 95))
        if h < hmin + 0.01:
            continue
        upper = h_ > max(0.5 * h, h - 0.06)
        cx, cy = np.median(p[upper, :2], axis=0)
        top = np.median(p[h_ > h - 0.02], axis=0)
        (rx, ry), (w, l), ang = cv2.minAreaRect(p[:, :2].astype(np.float32))
        out.append({"xy": [float(cx), float(cy)], "size": sorted([float(w), float(l)], reverse=True), "h": h,
                    "top": [float(v) for v in top], "n": int(sel.sum()), "pts": p, "uv": np.c_[uu[sel], vv[sel]],
                    "rect": ((float(rx), float(ry)), (float(w), float(l)), float(ang))})
    return out


def _shadow(V, t, tz, shape, win=(X0, X1, Y0, Y1), res=RES, pad=0.02):
    """bev mask of where an upright thing t shows in the left eye's table-plane picture (its smear): the fan from its
    footprint away from the camera, as long as its height makes it."""
    cam = V.T["left"][:3, 3]
    Hc = cam[2] - tz
    c = np.array(t["xy"]); rad = min(0.5 * min(t["size"]) + pad, 0.12)
    d = c - cam[:2]; r0 = float(np.linalg.norm(d)); d /= r0
    nrm = np.array([-d[1], d[0]])
    s = Hc / max(0.05, Hc - (t["h"] + 0.03))
    near = max(0.05, r0 - rad); far = (r0 + rad) * s
    pts = [cam[:2] + d * near + nrm * rad, cam[:2] + d * near - nrm * rad,
           cam[:2] + d * far - nrm * rad * s, cam[:2] + d * far + nrm * rad * s]
    u, v = xy_bev([q[0] for q in pts], [q[1] for q in pts], win, res)
    m = np.zeros(shape, np.uint8)
    cv2.fillConvexPoly(m, np.c_[u, v].astype(np.int32), 1)
    return m > 0


def nontable(bev, valid, tab):
    """pixels inside the table outline that do not look like the table top -> (mask, inside-the-outline mask).
    The table top is described by what it actually looks like in this picture: the spread of its colour and of its
    local contrast are measured on the table region itself, so a plain white top and a wood-grain top both work
    (thresholds = the table's own 97th percentile with a margin, never below the values used on the white table)."""
    H, W = valid.shape
    hullm = np.zeros((H, W), np.uint8)
    cv2.fillConvexPoly(hullm, tab["hull"].astype(np.int32), 1)
    inner = cv2.erode(hullm, np.ones((7, 7), np.uint8)) > 0
    lab = cv2.cvtColor(cv2.GaussianBlur(bev, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    c = tab["lab"]
    # the table brightness varies smoothly (light falloff, soft shadows): compare L against a large-scale background
    Lbg = cv2.medianBlur(np.clip(lab[..., 0], 0, 255).astype(np.uint8), 61).astype(np.float32)
    dL = lab[..., 0] - Lbg
    dab = np.hypot(lab[..., 1] - c[1], lab[..., 2] - c[2])
    g = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY).astype(np.float32)
    grad = cv2.GaussianBlur(np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)), (0, 0), 2.0)
    t = tab["mask"] & valid
    if t.sum() > 5000:
        k_ab = max(9.0, 1.5 * float(np.percentile(dab[t], 97)))
        k_L = max(28.0, 1.6 * float(np.percentile(np.abs(dL[t]), 97)))
        k_g = max(38.0, 1.6 * float(np.percentile(grad[t], 97)))
    else:
        k_ab, k_L, k_g = 9.0, 28.0, 38.0
    tab["thr"] = [k_ab, k_L, k_g]
    return inner & valid & ((dab > k_ab) | (np.abs(dL) > k_L) | (grad > k_g)), inner


def find_objects(V, bev, valid, tab, tz, res=RES, min_area_cm2=2.0):
    """things on the table. Upright ones come from stereo (true position, height); flat ones are the pixels inside the
    table outline that do not look like the table (colour or local contrast) and are not the smear of an upright one."""
    H, W = valid.shape
    m, inner = nontable(bev, valid, tab)
    talls = tall_things(V, tz, cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0)
    # a thing standing on the table stands inside the table outline. MEASURED 2026-11-19 at the test site: a clear
    # bottle near the table corner came out of the stereo at x 0.20 m (half a metre BEFORE the edge, in the air in front
    # of the robot), 368 mm tall, and `dock` then kept the robot 0.82 m from the edge because of it.
    hull_px = tab["hull"].astype(np.float32).reshape(-1, 1, 2)
    keep = []
    for t in talls:
        u, v = xy_bev(t["xy"][0], t["xy"][1])
        if cv2.pointPolygonTest(hull_px, (float(u), float(v)), True) > -0.03 / res:
            keep.append(t)
    talls = keep
    smear = np.zeros((H, W), bool)
    for t in talls:
        smear |= _shadow(V, t, tz, (H, W))
    flat = (m & ~smear).astype(np.uint8)
    flat = cv2.morphologyEx(flat, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    flat = cv2.morphologyEx(flat, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    n, lb, st, cen = cv2.connectedComponentsWithStats(flat, connectivity=8)
    out = []
    big = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25))            # 5 cm
    for i in range(1, n):
        a_cm2 = st[i, cv2.CC_STAT_AREA] * res * res * 1e4
        if a_cm2 < min_area_cm2:
            continue
        x, y, w, h = st[i, cv2.CC_STAT_LEFT], st[i, cv2.CC_STAT_TOP], st[i, cv2.CC_STAT_WIDTH], st[i, cv2.CC_STAT_HEIGHT]
        blob = (lb[y:y + h, x:x + w] == i).astype(np.uint8)
        parts = [blob]
        if a_cm2 > 250:
            # things lying against each other or joined by something thin (a ruler, a cable): the wide cores are the
            # separate things, what is left over is the thin stuff
            pad = cv2.copyMakeBorder(blob, 30, 30, 30, 30, cv2.BORDER_CONSTANT, value=0)
            core = cv2.morphologyEx(pad, cv2.MORPH_OPEN, big)
            nc, lc = cv2.connectedComponents(core, connectivity=8)
            if nc > 2 or (nc == 2 and core.sum() < 0.8 * blob.sum()):
                parts, used = [], np.zeros_like(pad)
                for k in range(1, nc):
                    part = pad & cv2.dilate((lc == k).astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))) & (1 - used)
                    used |= part
                    parts.append(part[30:-30, 30:-30])
                rest = cv2.morphologyEx(pad & (1 - used), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
                nr, lr = cv2.connectedComponents(rest, connectivity=8)
                parts += [(lr == k).astype(np.uint8)[30:-30, 30:-30] for k in range(1, nr)]
        for part in parts:
            a2 = float(part.sum()) * res * res * 1e4
            if a2 < min_area_cm2:
                continue
            mk = np.zeros((H, W), bool)
            mk[y:y + h, x:x + w] = part > 0
            out.append({"label": i, "area_cm2": a2, "mask": mk})
    return out, talls, (m | smear), smear


def _narrow(pts, c, yaw, L):
    """which end of a long footprint is the narrow one (the neck of a bottle lying down): +1 = the end along
    (cos yaw, sin yaw), -1 = the other end, 0 = no clear difference."""
    if L < 0.10:
        return 0
    u = np.array([math.cos(yaw), math.sin(yaw)]); n = np.array([-u[1], u[0]])
    d = np.asarray(pts, float)[:, :2] - np.asarray(c, float)
    s, w = d @ u, d @ n
    a, b = (s > 0.22 * L) & (s < 0.46 * L), (s < -0.22 * L) & (s > -0.46 * L)
    if a.sum() < 8 or b.sum() < 8:
        return 0
    wa = float(np.percentile(w[a], 95) - np.percentile(w[a], 5)); wb = float(np.percentile(w[b], 95) - np.percentile(w[b], 5))
    if wa < 0.8 * wb:
        return 1
    if wb < 0.8 * wa:
        return -1
    return 0


def far_table(V, table_h, win=(0.3, 4.5, -2.2, 2.2), res=0.008):
    """is there a table top somewhere ahead (in the View's frame), up to 4.5 m? A coarse look for finding the table in
    a room, not for working on it. The large even area of the top view at table height is accepted only when the
    stereo points on it really lie at that height (+-10 cm; depth is coarse at this range).
    -> None, or dict(near (x, y) = its nearest point, dist, bearing, centre, size (along, across), n, frac)."""
    tz = V.table_z(table_h)
    bev, valid = V.bev(tz, win=win, res=res)
    if valid.sum() < 2000:
        return None
    tab = find_table(bev, valid)
    if tab is None:
        return None
    ys, xs = np.nonzero(tab["mask"] & valid)
    if len(xs) < 800:                                        # less than ~0.05 m2
        return None
    step = max(1, len(xs) // 5000)
    px, py = bev_xy(xs[::step], ys[::step], win, res)
    uvr, _ = V.rect_px(np.c_[px, py, np.full(len(px), tz)])
    disp = V.disparity()
    ui, vi = np.round(uvr[:, 0]).astype(int), np.round(uvr[:, 1]).astype(int)
    ok = (ui >= 0) & (ui < disp.shape[1]) & (vi >= 0) & (vi < disp.shape[0])
    d = np.full(len(ui), -1.0); d[ok] = disp[vi[ok], ui[ok]]
    g = d > 4.5
    if g.sum() < 120:
        return None
    P3 = V.rect_to_P(uvr[g, 0], uvr[g, 1], d[g])
    z = P3[:, 2]
    at = np.abs(z - tz) < 0.10
    frac = float(at.mean())
    if at.sum() < 100 or frac < 0.6:
        return None
    # a table top is an AREA at that height. A wall or a floor seen through bad stereo gives points at that height only
    # along a line or in scattered spots (MEASURED 2026-11-19: a white wall 0.4 m ahead passed with 55 %): the points
    # at table height must spread at least 25 cm in their narrow direction and lie where the picture says they lie.
    xy = P3[at, :2]
    ev = np.linalg.eigvalsh(np.cov(xy.T))
    if math.sqrt(max(ev[0], 0.0)) < 0.12:
        return None
    exp = np.c_[px, py][g][at]
    if float(np.median(np.linalg.norm(xy - exp, axis=1))) > 0.35 + 0.08 * float(np.median(np.linalg.norm(exp, axis=1))):
        return None
    hx, hy = bev_xy(tab["hull"][:, 0], tab["hull"][:, 1], win, res)
    hull = np.c_[hx, hy]
    # nearest point of the outline to the waist axis: densify the outline
    P = []
    for i in range(len(hull)):
        a, b = hull[i], hull[(i + 1) % len(hull)]
        P += [a + (b - a) * t for t in np.linspace(0, 1, 12, endpoint=False)]
    P = np.array(P)
    k = int(np.argmin(np.linalg.norm(P, axis=1)))
    (cx, cy), (w, l), ang = cv2.minAreaRect(hull.astype(np.float32))
    return {"near": P[k].tolist(), "dist": float(np.linalg.norm(P[k])), "bearing": float(math.atan2(P[k][1], P[k][0])),
            "centre": [float(cx), float(cy)], "size": sorted([float(w), float(l)], reverse=True), "n": int(at.sum()), "frac": frac,
            "height": float(table_h + np.median(z[at]) - tz)}


def table_height(V, guess, span=0.15):
    """table height above the floor from stereo: 3D points on the table outline and on everything on the table that
    has texture; the height most of them share is the table top (flat printed things, the edges). Returns (h, n)."""
    tz = V.table_z(guess)
    bev, valid = V.bev(tz)
    tab = find_table(bev, valid)
    if tab is None:
        return None, 0
    H, W = valid.shape
    ring = np.zeros((H, W), np.uint8)
    cv2.polylines(ring, [tab["hull"].astype(np.int32)], True, 1, 5)
    blobs, talls, mask, smear = find_objects(V, bev, valid, tab, tz)
    ys, xs = np.nonzero(((ring > 0) | mask) & valid)
    if len(xs) < 200:
        return None, len(xs)
    px, py = bev_xy(xs, ys)
    uvr, _ = V.rect_px(np.c_[px, py, np.full(len(px), tz)])
    disp = V.disparity()
    ui, vi = np.round(uvr[:, 0]).astype(int), np.round(uvr[:, 1]).astype(int)
    ok = (ui >= 0) & (ui < disp.shape[1]) & (vi >= 0) & (vi < disp.shape[0])
    key = np.unique(vi[ok].astype(np.int64) * 100000 + ui[ok])
    vv, uu = (key // 100000).astype(int), (key % 100000).astype(int)
    d = disp[vv, uu]
    g = d > 4.5
    if g.sum() < 200:
        return None, int(g.sum())
    z = V.rect_to_P(uu[g].astype(float), vv[g].astype(float), d[g])[:, 2]
    z = z[np.abs(z - tz) < span]
    if len(z) < 200:
        return None, len(z)
    hist, e = np.histogram(z, bins=np.arange(tz - span, tz + span + 1e-9, 0.004))
    hist = np.convolve(hist, [1, 2, 1], "same")
    k = int(np.argmax(hist))
    z0 = 0.5 * (e[k] + e[k + 1])
    zz = z[np.abs(z - z0) < 0.008]
    return float(guess + (np.median(zz) - tz)), int(len(zz))


def _axis(w, l, ang):
    """cv2.minAreaRect (w, l, angle in degrees) -> ([long, short], yaw of the long axis in (-90, 90] deg, as rad)"""
    if w >= l:
        size, yaw = [float(w), float(l)], math.radians(ang)
    else:
        size, yaw = [float(l), float(w)], math.radians(ang + 90.0)
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    if yaw > math.pi / 2:
        yaw -= math.pi
    if yaw <= -math.pi / 2:
        yaw += math.pi
    return size, yaw


def describe_flat(V, o, bev, tz, table_lab, win=(X0, X1, Y0, Y1), res=RES):
    """metric description of a flat / low blob: footprint box from the top view, height from stereo over its pixels."""
    ys, xs = np.nonzero(o["mask"])
    px, py = bev_xy(xs, ys, win, res)
    pts_tab = np.c_[px, py, np.full(len(px), tz)]
    disp = V.disparity()
    step = max(1, len(pts_tab) // 6000)
    uvr, depth = V.rect_px(pts_tab[::step])
    ui, vi = np.round(uvr[:, 0]).astype(int), np.round(uvr[:, 1]).astype(int)
    ok = (ui >= 0) & (ui < disp.shape[1]) & (vi >= 0) & (vi < disp.shape[0])
    d = np.full(len(ui), -1.0); d[ok] = disp[vi[ok], ui[ok]]
    good = d > 4.5
    h, n3 = 0.0, int(good.sum())
    if n3 >= 12:
        hz = V.rect_to_P(uvr[good, 0], uvr[good, 1], d[good])[:, 2] - tz
        hz = hz[(hz > -0.03) & (hz < 0.15)]
        if len(hz) >= 12:
            h = float(np.percentile(hz, 75))
    if h < 0.010:
        h = 0.0
    cam = V.T["left"][:3, 3]
    Hc = cam[2] - tz
    pts2 = np.c_[px, py].astype(np.float32)
    s = Hc / max(1e-6, Hc - h)                                  # the top face at height h shows enlarged by s about the camera foot
    pts_true = cam[:2] + (pts2 - cam[:2]) / s
    (cx, cy), (w, l), ang = cv2.minAreaRect(pts_true.astype(np.float32))
    size, yaw = _axis(w, l, ang)
    col = bev[o["mask"]].reshape(-1, 3)
    return _common({"xy": [float(cx), float(cy)], "size": [round(size[0], 4), round(size[1], 4)], "yaw": float(yaw), "h": float(h),
                    "narrow": _narrow(pts_true, (cx, cy), yaw, size[0]),
                    "tall": False, "top": [float(cx), float(cy), float(tz + h)], "n3": n3, "area_cm2": o["area_cm2"]}, col, table_lab)


def describe_tall(V, t, tz, table_lab):
    r = V.rectify()
    uv = t["uv"]
    col = r["rl"][uv[:, 1], uv[:, 0]].reshape(-1, 3)
    (rx, ry), (w, l), ang = t["rect"]
    size, yaw = _axis(w, l, ang)
    nar = _narrow(t["pts"][:, :2], (rx, ry), yaw, size[0])
    if size[0] < 1.5 * size[1] or size[0] < 0.10:              # roundish: no meaningful direction
        yaw, nar = 0.0, 0
    return _common({"xy": t["xy"], "size": [round(size[0], 4), round(size[1], 4)], "yaw": float(yaw), "h": float(t["h"]),
                    "narrow": nar, "tall": True, "top": t["top"], "n3": t["n"], "area_cm2": float(size[0] * size[1] * 1e4)}, col, table_lab)


def _common(d, col, table_lab):
    lab = cv2.cvtColor(np.ascontiguousarray(col.reshape(-1, 1, 3)), cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float32)
    d.update(bgr=[int(v) for v in np.median(col, axis=0)],
             chroma=float(np.median(np.hypot(lab[:, 1] - table_lab[1], lab[:, 2] - table_lab[2]))),
             dark=float(np.median(lab[:, 0]) - table_lab[0]),
             dist=float(math.hypot(*d["xy"])), bearing=float(math.atan2(d["xy"][1], d["xy"][0])))
    return d


def guess(o):
    """rule-of-thumb name from the measurements; the agent corrects it from the picture. (sizes in m)"""
    L, W, h = o["size"][0], o["size"][1], o["h"]
    if 0.035 < h < 0.095 and 0.14 < L < 0.30 and 0.035 < W < 0.09 and L / max(W, 1e-6) > 2.2:
        return "bottle_lying"
    if o["tall"]:
        if h > 0.13 and max(L, W) < 0.11:
            return "bottle"
        if 0.07 < h <= 0.13 and max(L, W) < 0.13:
            return "pen_holder"
        if 0.04 < h < 0.13 and 0.10 < max(L, W) < 0.30:
            return "tissue_box"
        return "tall_thing"
    if L > 0.17 and W > 0.11 and h < 0.03:
        return "paper_flat"
    if 0.14 < L < 0.30 and 0.08 < W < 0.16 and h >= 0.03:
        return "tissue_box"
    if 0.12 < L < 0.26 and 0.03 < W < 0.07 and L / W > 2.6:
        return "remote"
    if 0.09 < L < 0.17 and W < 0.03:
        return "marker"
    if L < 0.12 and W > 0.03 and L / max(W, 1e-6) < 1.8:
        return "small_thing"
    if L > 0.5 and W < 0.05:
        return "strip"
    return "thing"


def scan(V, table_h, min_area_cm2=4.0, check=True, prior=None):
    tz = V.table_z(table_h)
    bev, valid = V.bev(tz)
    tab = find_table(bev, valid, prior)
    if tab is None:
        return {"ok": False, "why": "no table seen", "bev": bev, "valid": valid}
    # is that big even area really a table top at this height? MEASURED 2026-11-19 at the test site: facing an empty
    # room corner, the dark floor was taken for the table and the skirting board for 21 objects. The stereo points on
    # the area's outline and on what lies on it must sit at the table height.
    if check:
        hh, n = table_height(V, table_h)
        if hh is None or n < 300 or abs(hh - table_h) > 0.05:
            return {"ok": False, "bev": bev, "valid": valid,
                    "why": "no table top at %.2f m in view (the large even area ahead is %s)" % (
                        table_h, "not measurable by stereo" if hh is None or n < 300 else "at %.2f m" % hh)}
    edges = table_edges(tab, valid)
    blobs, talls, mask, smear = find_objects(V, bev, valid, tab, tz, min_area_cm2=min_area_cm2)
    objs = []
    for t in talls:
        d = describe_tall(V, t, tz, tab["lab"])
        d["guess"] = guess(d)
        objs.append(d)
    for b in blobs:
        d = describe_flat(V, b, bev, tz, tab["lab"])
        d["guess"] = guess(d)
        d["_mask"] = b["mask"]
        objs.append(d)
    objs.sort(key=lambda o: (-o["xy"][1], o["xy"][0]))          # left to right
    for i, o in enumerate(objs):
        o["id"] = i + 1
    hx, hy = bev_xy(tab["hull"][:, 0], tab["hull"][:, 1])
    r = V.rectify()
    return {"ok": True, "table_h": table_h, "table_z": tz, "lift": V.lift, "head": list(V.head), "waist": V.waist,
            "stereo": {"align_n": r["align_n"], "align_rms": r["align_rms"]},
            "table": {"hull": np.c_[hx, hy].round(3).tolist(), "edges": edges, "fill": tab["fill"],
                      "lab": [float(v) for v in tab["lab"]]},
            "objects": objs, "bev": bev, "valid": valid, "mask": mask, "smear": smear}


def _label(img, p, text):
    cv2.putText(img, text, (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4)
    cv2.putText(img, text, (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)


def draw(V, sc, sel=None):
    """(camera picture, top-down picture) with the table outline, the numbered objects and a 10 cm grid (red = 50 cm)."""
    bev = sc["bev"].copy()
    for x in np.arange(0.2, X1, 0.1):
        u0, v0 = xy_bev(x, Y1); u1, v1 = xy_bev(x, Y0)
        cv2.line(bev, (int(u0), int(v0)), (int(u1), int(v1)), (110, 110, 110) if round(x * 10) % 5 else (40, 40, 160), 1)
    for y in np.arange(-1.0, 1.01, 0.1):
        u0, v0 = xy_bev(X0, y); u1, v1 = xy_bev(X1, y)
        cv2.line(bev, (int(u0), int(v0)), (int(u1), int(v1)), (110, 110, 110) if round(y * 10) % 5 else (40, 40, 160), 1)
    cam = V.L.copy()
    if sc.get("ok"):
        hull = np.array(sc["table"]["hull"])
        u, v = xy_bev(hull[:, 0], hull[:, 1])
        cv2.polylines(bev, [np.c_[u, v].astype(np.int32)], True, (0, 200, 0), 2)
        for e in sc["table"]["edges"]:
            (ua, va), (ub, vb) = xy_bev(*e["p0"]), xy_bev(*e["p1"])
            cv2.line(bev, (int(ua), int(va)), (int(ub), int(vb)), (0, 255, 255), 3)
        tz = sc["table_z"]
        for o in sc["objects"]:
            if sel is not None and o["id"] not in sel:
                continue
            if "_mask" in o:
                cs, _ = cv2.findContours(o["_mask"].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(bev, cs, -1, (255, 0, 255), 1)
            L, W = o["size"]; c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
            cx, cy = o["xy"]
            cor = [(cx + a * L / 2 * c - b * W / 2 * s, cy + a * L / 2 * s + b * W / 2 * c) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            uu, vv = xy_bev([p[0] for p in cor], [p[1] for p in cor])
            cv2.polylines(bev, [np.c_[uu, vv].astype(np.int32)], True, (0, 0, 255), 2)
            u, v = xy_bev(cx, cy)
            cv2.circle(bev, (int(u), int(v)), 4, (0, 0, 255), -1)
            _label(bev, (int(u), int(v)), str(o["id"]))
            zc = tz + (o["h"] if not o["tall"] else 0.0)
            uv, ok = V.project(np.array([[p[0], p[1], zc] for p in cor] + [[cx, cy, tz + o["h"]]]), "left")
            if ok.all():
                cv2.polylines(cam, [uv[:4].astype(np.int32)], True, (0, 0, 255), 2)
                if o["tall"]:
                    cv2.line(cam, tuple(int(a) for a in uv[:4].mean(0)), tuple(int(a) for a in uv[4]), (0, 0, 255), 2)
                p = tuple(int(a) for a in uv[4])
                cv2.circle(cam, p, 4, (0, 255, 255), -1)
                _label(cam, p, str(o["id"]))
    return cam, bev


def axes(bev, win=(X0, X1, Y0, Y1), res=RES):
    """write the coordinates on the 50 cm grid lines of a top-down picture (x = metres ahead of the waist axis, y =
    metres to the left)"""
    out = bev.copy()
    for x in np.arange(0.5, win[1], 0.5):
        for y in np.arange(-1.0, 1.01, 0.5):
            u, v = xy_bev(x, y, win, res)
            t = "x%.1f y%+.1f" % (x, y)
            cv2.putText(out, t, (int(u) + 3, int(v) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 3)
            cv2.putText(out, t, (int(u) + 3, int(v) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (40, 40, 200), 1)
    return out


def ticks(img, step=100):
    """pixel coordinates written along the border every `step` px, with a faint grid (for `point U V`)"""
    out = img.copy()
    h, w = out.shape[:2]
    for u in range(step, w, step):
        cv2.line(out, (u, 0), (u, h - 1), (255, 255, 255), 1, lineType=cv2.LINE_4) if u % (2 * step) == 0 else None
        cv2.putText(out, str(u), (u - 16, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3); cv2.putText(out, str(u), (u - 16, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    for v in range(step, h, step):
        cv2.line(out, (0, v), (w - 1, v), (255, 255, 255), 1, lineType=cv2.LINE_4) if v % (2 * step) == 0 else None
        cv2.putText(out, str(v), (2, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3); cv2.putText(out, str(v), (2, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    return cv2.addWeighted(out, 0.75, img, 0.25, 0)


def public(sc):
    """the scan without the pictures / masks (JSON-able)"""
    out = {k: v for k, v in sc.items() if k not in ("bev", "valid", "mask", "smear")}
    out["objects"] = [{k: v for k, v in o.items() if not k.startswith("_")} for o in sc.get("objects", [])]
    return out
