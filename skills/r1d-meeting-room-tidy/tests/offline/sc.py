"""offline stand-in for src/sc.py (selfcal helpers): a dry run reads pictures from the captured set tests/cap0 and
never opens a socket.

The real module asks the camera snapshot service over HTTP for /rec/status and /snap/<name>.jpg. Here rec_status()
says that a recording is running, snap_bytes / snap / fresh_snap answer from a file of the captured set that has the
name asked for and refuse otherwise, and every helper that would move the robot or wait for it refuses too. The names
and the call shapes are the ones of src/sc.py, which tests/check_package.py imports separately."""
import os

import numpy as np

CAP = os.environ.get("MR_CAP", "")          # the captured set (tests/cap0)
DATA = os.environ.get("R1D_SELF_DATA") or os.path.expanduser("~/selfcal/data")
POV = os.environ.get("R1D_POV_URL") or "http://127.0.0.1:8099"       # never asked: kept for the same shape
HV_W, HV_H = 832, 624
HV_F = (HV_W / 2) / np.tan(np.radians(91.5) / 2)
HV_K = np.array([[HV_F, 0, (HV_W - 1) / 2], [0, HV_F, (HV_H - 1) / 2], [0, 0, 1]])


def _offline(what):
    return RuntimeError("offline run: %s" % what)


def note(title, detail="", level="ok"):
    print("NOTE:", title, "|", detail, flush=True)


def rec_status():
    """the real one asks the dashboard; a dry run must not, so it is answered from here"""
    return {"recording": True}


def snap_bytes(name, tries=3):
    """the bytes of tests/cap0/<name>.png (or .jpg / <name>) when the captured set has that picture"""
    for f in ("%s/%s.png" % (CAP, name), "%s/%s.jpg" % (CAP, name), "%s/%s" % (CAP, name)):
        if os.path.isfile(f):
            return open(f, "rb").read()
    raise _offline("no captured picture for snap %r in %s" % (name, CAP or "the captured set (MR_CAP is not set)"))


def snap(name):
    import cv2
    b = snap_bytes(name)
    return cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR), b


def fresh_snap(name, min_age_change=2, wait=0.25, timeout=6.0):
    """the captured picture is the only one there is: no polling, no waiting"""
    return snap(name)


def qstate(c):
    """compact measured state (a read of the stand-in controller client, nothing else)"""
    s = c.state()
    return {"t": s["t"], "left": s["q_raw"]["left"], "right": s["q_raw"]["right"], "head": s["q_raw"]["head"],
            "waist": s["q_raw"]["waist"][0], "grip_left": s["q_raw"]["grip_left"][0], "grip_right": s["q_raw"]["grip_right"][0],
            "height": s["height"], "odom": s["odom"], "yaw": s["yaw"], "active": s["active"],
            "set": s.get("set_raw"), "tau": s["tau_est"], "ioff": s.get("ioff")}


def settle(c, t=0.8, tol=0.004, timeout=4.0):
    return True            # nothing moves in a dry run


def settle_strict(c, groups, tol=0.0004, dt=0.35, timeout=7.0, first=0.5):
    # 2026-12-21: the real one returns (settled, last change); a bare True made `ok, d = sc.settle_strict(...)` a
    # TypeError in the dry run and `if sc.settle_strict(...)` always true. No caller in src/ uses it today.
    return True, 0.0


def temps_ok(limit=75):
    return True


def head_to(c, p, y, back=0.15, T=1.5):
    raise _offline("sc.head_to would move the head")


def engage_hanging(c):
    raise _offline("sc.engage_hanging would move the arms")


def assert_reached(c, targets, tol=0.04, wait=3.0):
    raise _offline("sc.assert_reached waits for the robot")


def jdump(obj, path):
    raise _offline("sc.jdump would write %s" % path)


class Imu:
    """the real one subscribes to the torso IMU; there is none here"""

    def __init__(self, *a, **k):
        raise _offline("sc.Imu reads the robot's IMU")


class _OfflineAttr(AttributeError, RuntimeError):
    """2026-12-21: an unknown name must be an AttributeError (hasattr / getattr with a default / `from sc import x`
    behave as on the robot) and still carry the offline message for a caller that catches RuntimeError."""


def __getattr__(name):
    raise _OfflineAttr("offline run: this stand-in has no %r (src/sc.py is not loaded in a dry run)" % name)
