"""sc - common robot-side helpers for selfcal (runs on the NX in the r1d venv; controller = r1ctl on 127.0.0.1:7777).

Run every moving script as:   cd ~/r1ctl && python d4run.py ~/selfcal/<script>.py ...
(d4run.py makes every motion command check for an operator stop.)
"""
import json
import os
import sys
import time
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r1c  # noqa: E402

DATA = os.environ.get("R1D_SELF_DATA") or os.path.expanduser("~/selfcal/data")
POV = os.environ.get("R1D_POV_URL") or "http://127.0.0.1:8099"       # camera snapshot service, as the robot sees it
# /snap/head.jpg = pov.py view "wide43": 832 x 624 pinhole, HFOV 91.5 deg, no distortion, cut from the RIGHT eye and
# turned by pan -5.5 deg. Its optical frame is what selfcal calls the HEAD VIEW camera "hv".
HV_W, HV_H = 832, 624
HV_F = (HV_W / 2) / np.tan(np.radians(91.5) / 2)
HV_K = np.array([[HV_F, 0, (HV_W - 1) / 2], [0, HV_F, (HV_H - 1) / 2], [0, 0, 1]])


def note(title, detail="", level="ok"):
    print("NOTE:", title, "|", detail, flush=True)


def rec_status():
    return json.loads(urllib.request.urlopen(POV + "/rec/status", timeout=4).read())


def snap_bytes(name, tries=3):
    """JPEG bytes of /snap/<name>.jpg (head, head_raw, wrist_left_raw, wrist_right_raw, ...)"""
    err = None
    for _ in range(tries):
        try:
            return urllib.request.urlopen(f"{POV}/snap/{name}.jpg", timeout=4).read()
        except Exception as e:  # noqa: BLE001
            err = e; time.sleep(0.3)
    raise RuntimeError(f"snap {name}: {err}")


def snap(name):
    import cv2
    b = snap_bytes(name)
    return cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR), b


def fresh_snap(name, min_age_change=2, wait=0.25, timeout=6.0):
    """a frame that is NEW after the call (the head view refreshes ~1 fps when nobody watches): poll until the JPEG
    bytes changed min_age_change times."""
    b0 = snap_bytes(name); n = 0; t0 = time.time()
    while time.time() - t0 < timeout:
        time.sleep(wait)
        b = snap_bytes(name)
        if b != b0:
            n += 1; b0 = b
            if n >= min_age_change:
                break
    import cv2
    return cv2.imdecode(np.frombuffer(b0, np.uint8), cv2.IMREAD_COLOR), b0


def qstate(c):
    """compact measured state for the data files"""
    s = c.state()
    return {"t": s["t"], "left": s["q_raw"]["left"], "right": s["q_raw"]["right"], "head": s["q_raw"]["head"],
            "waist": s["q_raw"]["waist"][0], "grip_left": s["q_raw"]["grip_left"][0], "grip_right": s["q_raw"]["grip_right"][0],
            "height": s["height"], "odom": s["odom"], "yaw": s["yaw"], "active": s["active"],
            "set": s.get("set_raw"), "tau": s["tau_est"], "ioff": s.get("ioff")}


def settle(c, t=0.8, tol=0.004, timeout=4.0):
    """wait until the arm / head / waist joints stopped moving"""
    t0 = time.time(); time.sleep(t)
    while time.time() - t0 < timeout:
        s = c.state()
        v = max(abs(x) for g in ("left", "right", "head", "waist") for x in s["dq"][g])
        if v < tol * 10:
            return True
        time.sleep(0.1)
    return False


def temps_ok(limit=75):
    return True


def engage_hanging(c):
    s = c.state()
    if s["active"]:
        return s
    if not (s["q"]["left"][3] > 1.2 and s["q"]["right"][3] > 1.2):
        raise SystemExit("arms are not hanging - not engaging blind")
    c.engage(); time.sleep(0.5)
    return c.state()


def jdump(obj, path):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else float(o))
    os.replace(tmp, path)


def settle_strict(c, groups, tol=0.0004, dt=0.35, timeout=7.0, first=0.5):
    """wait until the measured joints of `groups` change by less than tol rad over dt (the sag integrator of r1ctl keeps
    creeping for seconds after a move). Returns (settled, last change)."""
    time.sleep(first)
    t0 = time.time()
    s = c.state(); a = np.concatenate([np.atleast_1d(s["q_raw"][g]) for g in groups])
    while True:
        time.sleep(dt)
        s = c.state(); b = np.concatenate([np.atleast_1d(s["q_raw"][g]) for g in groups])
        d = float(np.abs(b - a).max())
        if d < tol:
            return True, d
        if time.time() - t0 > timeout:
            return False, d
        a = b


class Imu:
    """read-only torso IMU (rt/secondary_imu, rides above the waist): mean roll / pitch / accelerometer over a window."""

    def __init__(self):
        import collections
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import IMUState_
        self.buf = collections.deque(maxlen=4000)
        try:
            ChannelFactoryInitialize(0, "eth10")
        except Exception:  # noqa: BLE001 - already initialised in this process
            pass
        self.sub = ChannelSubscriber("rt/secondary_imu", IMUState_)
        self.sub.Init(self._cb, 10)

    def _cb(self, m):
        self.buf.append((time.time(), m.rpy[0], m.rpy[1], m.rpy[2], m.accelerometer[0], m.accelerometer[1], m.accelerometer[2]))

    def mean(self, sec=0.4):
        time.sleep(sec)
        t1 = time.time()
        v = np.array([r for r in list(self.buf) if r[0] > t1 - sec])
        if len(v) < 5:
            return None
        return {"n": len(v), "roll": float(v[:, 1].mean()), "pitch": float(v[:, 2].mean()), "yaw": float(v[:, 3].mean()),
                "acc": v[:, 4:7].mean(0).tolist(), "roll_std": float(v[:, 1].std()), "pitch_std": float(v[:, 2].std())}


def assert_reached(c, targets, tol=0.04, wait=3.0):
    """after a move: every commanded arm / waist / head joint must be at its target and no motor may report a fault.
    Otherwise stop (setpoints = measured, so nothing keeps pushing) and end the script. Added after 2026-11-18 18:33:
    the waist stalled at 0.63 rad on the way to 0.85, was pushed for 5 s and tripped its own protection."""
    t0 = time.time()
    while True:
        s = c.state()
        bad = {g: v for g, v in s["motorstate"].items() if any(int(x) != 0 for x in v)}
        if bad:
            c.call("stop")
            raise SystemExit(f"MOTOR FAULT {bad} - stopped")
        err = {g: float(np.abs(np.atleast_1d(s["q_raw"][g]) - np.atleast_1d(targets[g])).max())
               for g in targets if g in ("left", "right", "waist", "head")}
        if not err or max(err.values()) < tol:
            return
        if time.time() - t0 > wait:
            c.call("stop")
            raise SystemExit(f"NOT REACHED (stopped): {dict((k, round(v, 3)) for k, v in err.items())}")
        time.sleep(0.1)


def head_to(c, p, y, back=0.15, T=1.5):
    """head to (pitch, yaw) ALWAYS arriving with the yaw increasing. The head yaw joint has ~50 mrad of play that the
    encoder does not see (MEASURED 2026-11-18: same target from the two sides -> 24.7 px = 49.9 mrad image shift with
    a 4.8 mrad reading difference; from the same side it repeats to ~1 mrad). Pitch has no such play (1 mrad)."""
    c.move(T=T, head=[p, y - back]); assert_reached(c, {"head": [p, y - back]}, tol=0.03, wait=5.0)
    time.sleep(0.3)
    c.move(T=1.2, head=[p, y]); assert_reached(c, {"head": [p, y]}, tol=0.03, wait=5.0)
