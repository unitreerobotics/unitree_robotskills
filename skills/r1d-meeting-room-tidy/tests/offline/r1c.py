"""offline stand-in for the r1ctl client: answers `state` from a captured set (tests/cap0/state.json) so that
the verbs of mr.py can be walked through on the laptop with MR_DRY=1. Nothing here can move anything."""
import json
import os

# 2026-12-21: the `import cams` that used to be here is gone. Its comment said it kept the stand-in ahead of
# "selfcal's sc.py" on sys.path, but the launcher puts this stand-in into sys.modules before anything is imported
# (the real sc.py is never loaded), and nothing in this file uses cams - it only forced cv2 to be imported.

CAP = os.environ["MR_CAP"]          # the captured set (tests/cap0)


class BaseStall(RuntimeError):
    pass


class R1C:
    def __init__(self, *a, **k):
        j = json.load(open(CAP + "/state.json"))
        q = {"left": j["left"], "right": j["right"], "head": j["head"], "waist": [j["waist"]],
             "grip_left": [j["grip_left"]], "grip_right": [j["grip_right"]]}
        self._s = {"ok": True, "active": False, "q": q, "q_raw": json.loads(json.dumps(q)), "set_raw": None, "set": None,
                   "height": j["height"], "odom": j["odom"], "yaw": j["yaw"], "ls_age": 0.0, "events": [],
                   "tau_est": j.get("tau") or {"left": [0.0] * 7, "right": [0.0] * 7},
                   "motorstate": {"left": [0] * 7, "right": [0] * 7, "head": [0, 0], "waist": [0], "grip_left": [0], "grip_right": [0]}}

    def state(self):
        return json.loads(json.dumps(self._s))

    def call(self, cmd, **kw):
        if cmd == "state":
            return self.state()
        if cmd == "busy":
            return {"arm": False, "base": False, "lift": False}
        raise RuntimeError(f"offline stand-in: '{cmd}' would move the robot")

    def __getattr__(self, name):
        def no(*a, **k):
            raise RuntimeError(f"offline stand-in: '{name}' would move the robot")
        return no
