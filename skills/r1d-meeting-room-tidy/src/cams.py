"""cams - full-resolution frames for selfcal, without disturbing anything else.

Head: the RAW stereo eyes, 1280 x 1088, RTP/JPEG from PC1 on UDP 5004 (left, 30 fps) and 5005 (right, 60 fps), as
described in the Unitree guide "[R1-双目] NX 扩展坞端视频流获取指南" section 4.2 / 4.3. Nothing else listens on these ports.
Factory intrinsics: the robot's own http://<robot-main-board>:9080/cam_param.txt (saved as data/cam_param.txt) - pinhole + rational
8-coefficient distortion (k1 k2 p1 p2 k3 k4 k5 k6), valid for the full 1280 x 1088 frame.
Wrists: /snap/wrist_<side>_raw.jpg of the dashboard = the untouched 1280 x 720 camera JPEG.

  head_frames(side, n=3)   -> list of BGR frames (newest last), taken AFTER the call
  head_mean(side, n=5)     -> float32 mean of n consecutive frames (noise / JPEG artefacts averaged; scene must be still)
  wrist(side)              -> (BGR frame, jpeg bytes), a frame newer than the call
"""
import glob
import os
import shutil
import subprocess
import time

import cv2
import numpy as np

import sc

PORT = {"left": 5004, "right": 5005}
PKT_PER_FRAME = {"left": 62, "right": 60}
FPS = {"left": 30, "right": 60}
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
# factory stereo extrinsics (cam_param.txt r_t_info / intin_info): rotation between the eyes and the 59.799 mm baseline.
# Direction convention is checked by selfcal (stereo_check), not assumed.
HEAD_R_LR = np.array([[0.999994, -0.00127306, 0.00336369], [0.00127678, 0.999999, -0.00110177], [-0.00336228, 0.00110606, 0.999994]])
HEAD_BASELINE = 0.059799


def head_frames(side, n=3, tries=4):
    d = f"/dev/shm/sc_head_{side}_{os.getpid()}"
    got = []
    for k in range(tries):
        shutil.rmtree(d, ignore_errors=True); os.makedirs(d)
        nbuf = int(PKT_PER_FRAME[side] * (n * (2 if side == "right" else 1) + 5) * 1.4)
        # big socket buffer: a 60 fps JPEG stream arrives in bursts, a lost packet drops the whole frame
        cmd = ["gst-launch-1.0", "-q", "udpsrc", f"port={PORT[side]}", f"num-buffers={nbuf}", "buffer-size=8388608",
               "caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=JPEG,payload=26",
               "!", "rtpjpegdepay", "!", "jpegparse", "!", "multifilesink", f"location={d}/f_%04d.jpg"]
        try:
            subprocess.run(cmd, timeout=8 + n / 5.0, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except subprocess.TimeoutExpired:
            pass
        fs = sorted(glob.glob(d + "/f_*.jpg"))
        out = []
        for f in fs[1:]:
            im = cv2.imread(f)
            if im is not None and im.shape[:2] == (1088, 1280):
                out.append(im)
        if side == "right" and len(out) >= 2 * n:        # the 60 fps stream repeats every frame twice
            out = out[::2]
        if len(out) >= n:
            shutil.rmtree(d, ignore_errors=True)
            return out[-n:]
        if len(out) > len(got):
            got = out
        time.sleep(0.3)
    shutil.rmtree(d, ignore_errors=True)
    if got:                                              # fewer frames than asked for is still a valid picture
        return got[-n:]
    raise RuntimeError(f"head {side}: no raw frames on UDP {PORT[side]}")


def head_mean(side, n=5):
    fr = head_frames(side, n)
    return np.mean(np.stack(fr).astype(np.float32), 0)


def wrist(side):
    return sc.fresh_snap(f"wrist_{side}_raw", min_age_change=2, wait=0.08, timeout=3.0)


if __name__ == "__main__":
    import sys
    t0 = time.time()
    for s in ("left", "right"):
        m = head_mean(s, 5)
        cv2.imwrite(f"{sc.DATA}/{sys.argv[1] if len(sys.argv) > 1 else 'cams'}_head_{s}.png", np.clip(m + 0.5, 0, 255).astype(np.uint8))
        print(s, m.shape, round(time.time() - t0, 2), flush=True)
    for s in ("left", "right"):
        im, b = wrist(s); print("wrist", s, im.shape, len(b), round(time.time() - t0, 2), flush=True)
