"""offline stand-in for src/livox_cap.py: there is no lidar in a dry run.

The real module binds two UDP sockets (points :56301, IMU :56401) and records what arrives. A dry run must not open a
socket at all - tests/offline/run.py makes every socket call fail - so capture() refuses with a plain RuntimeError
that src/mrmap.py turns into the FAILED line of the verb."""
import numpy as np      # noqa: F401  (the real module's arrays: kept imported so that the shape of this file matches)

HDR = 36


def capture(seconds=2.0, want_imu=True):
    raise RuntimeError("offline run: there is no lidar (livox_cap.capture would open a UDP socket)")


class _OfflineAttr(AttributeError, RuntimeError):
    """2026-12-21: an unknown name must be an AttributeError (hasattr / getattr with a default behave as on the robot)
    and still carry the offline message for a caller that catches RuntimeError."""


def __getattr__(name):
    raise _OfflineAttr("offline run: this stand-in has no %r (src/livox_cap.py is not loaded in a dry run)" % name)
