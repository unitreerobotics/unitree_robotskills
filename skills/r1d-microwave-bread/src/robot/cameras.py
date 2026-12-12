"""Switch the R1-D's camera services (video_hub off, stereo_patch_pc1 on) so the head camera streams to UDP 5002.

Uses RobotStateClient on the backend's DDS; failures are returned, never raised.
"""
from __future__ import annotations

import time

# (service, on), switched in this order
CAMERA_SWITCHES = (("video_hub", False), ("stereo_patch_pc1", True))
STATUS_RUNNING, STATUS_STOPPED = 0, 1   # ServiceList status


def _default_client(timeout_s: float):
    from unitree_sdk2py.go2.robot_state.robot_state_client import RobotStateClient
    client = RobotStateClient()
    client.SetTimeout(float(timeout_s))
    client.Init()
    return client


def _reached_target(client, name: str, enabled: bool, confirm_s: float, sleep_fn) -> bool:
    """Poll until the service reaches its target state: the SDK reports one still starting as error 5201."""
    target = STATUS_RUNNING if enabled else STATUS_STOPPED
    deadline = time.monotonic() + confirm_s
    while True:
        try:
            code, services = client.ServiceList()
        except Exception:
            return False
        if code == 0 and any(getattr(s, "name", None) == name and getattr(s, "status", None) == target
                             for s in services or []):
            return True
        if time.monotonic() >= deadline:
            return False
        sleep_fn(0.5)


def switch_camera_services(timeout_s: float = 20.0, *, client_factory=None, log=None,
                           confirm_s: float = 5.0, sleep_fn=time.sleep) -> dict:
    """Switch the camera services; returns {"ok": bool, "switched": [...], "error": str | None}.

    A ServiceSwitch takes about 10 s on the robot, so timeout_s must be well above that."""
    log = log or (lambda *a, **k: None)
    try:
        client = (client_factory or _default_client)(timeout_s)
    except ImportError as exc:
        return {"ok": False, "switched": [], "error": f"the SDK has no RobotStateClient: {exc}"}
    except Exception as exc:
        return {"ok": False, "switched": [], "error": f"RobotStateClient did not start: {type(exc).__name__}: {exc}"}
    try:
        code, services = client.ServiceList()
    except Exception as exc:
        return {"ok": False, "switched": [], "error": f"ServiceList failed: {type(exc).__name__}: {exc}"}
    if code != 0:
        return {"ok": False, "switched": [], "error": f"ServiceList code={code}"}
    states = {getattr(s, "name", None): s for s in services or []}
    for name, _ in CAMERA_SWITCHES:
        if name not in states:
            return {"ok": False, "switched": [], "error": f"the robot has no {name} service (camera patch not installed?)"}
        if getattr(states[name], "protect", False):
            return {"ok": False, "switched": [], "error": f"service {name} is protected; not switched"}
    switched, errors = [], []
    for name, enabled in CAMERA_SWITCHES:
        # Off counts as done when not running: some robots report -1
        status = getattr(states[name], "status", None)
        if (status == STATUS_RUNNING) if enabled else (status != STATUS_RUNNING):
            log(f"camera service {name} is already {'on' if enabled else 'off'} (status={status})", "camera")
            continue
        log(f"camera service {name} -> {'on' if enabled else 'off'} (status={status})", "camera")
        try:
            rc = client.ServiceSwitch(name, enabled)
        except Exception as exc:
            errors.append(f"{name}: {type(exc).__name__}: {exc}")
            continue
        if rc == 0 or _reached_target(client, name, enabled, confirm_s, sleep_fn):
            switched.append(name)
        else:
            errors.append(f"{name}: code={rc}")
    return {"ok": not errors, "switched": switched, "error": "; ".join(errors) or None}
