"""edge_cam - front edge of a table/counter straight from the head image + camera model (works while a held plate
hides the middle of the view; see.py's edge finder does not). The dark gap line under the countertop lip is the
strongest "brighter above" step in the side columns; it is LIP below the top, so correct the plane intersection.
  edge(desk_h, e_pred, win=(-0.20, 0.15)) -> (x_edge median, per-column list)
Inputs: the perception service's latest.json (camera K / extrinsics, lift) and the dashboard's /overlay.jpg.
  python -m r1d_plates.edge_cam DESK_H E_PRED"""
import json
import sys
import urllib.request

import cv2
import numpy as np

from . import paths
from .perception import see as S

LIP = 0.04
COLS = (50, 80, 110, 140, 170, 410, 440, 470, 500)


def edge(desk_h, e_pred, win=(-0.20, 0.15), lip=LIP):
    d = json.load(open(paths.SEE_LATEST))
    K, T = np.array(d["camera"]["K"]), np.array(d["camera"]["T_cam_to_manip_gl"])
    zt = desk_h + 0.245 - d["lift"]["height_state"] / 1000.0
    zc = float(T[2, 3]) if abs(T[2, 3]) > 0.3 else 0.881  # noqa: F841  (kept from the original; unused)
    img = cv2.imdecode(np.frombuffer(urllib.request.urlopen(f"{paths.POV_URL}/overlay.jpg", timeout=3).read(), np.uint8), 1)
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    H = g.shape[0]; rows = np.arange(40, H - 6, dtype=float)
    out = []
    for u in COLS:
        P = S.ray_plane(np.full(len(rows), float(u)), rows, K, T, np.array([zt - lip, 0.0, 0.0]), 0.0)   # on the lip-bottom plane
        ok = np.isfinite(P[:, 0]) & (P[:, 0] > e_pred + win[0]) & (P[:, 0] < e_pred + win[1])
        if ok.sum() < 5:
            continue
        col = cv2.GaussianBlur(g[:, u - 3:u + 4], (1, 5), 0).mean(1)
        r = rows[ok].astype(int)
        dv = col[r - 2] - col[r + 2]
        k = int(np.argmax(dv))
        if dv[k] > 35:
            out.append((u, int(r[k]), round(float(P[ok][k, 0]), 3), round(float(P[ok][k, 1]), 2), int(dv[k])))
    xs = np.array([o[2] for o in out])
    return (float(np.median(xs)) if len(xs) >= 3 else None), out


if __name__ == "__main__":
    e, out = edge(float(sys.argv[1]), float(sys.argv[2]))
    for o in out:
        print("u %3d row %3d -> x %.3f y %+.2f step %d" % o)
    print("EDGE", e)
