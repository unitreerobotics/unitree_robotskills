"""Offline transport for exercising the same CLI without hardware."""
import fcntl
import json
from pathlib import Path
import secrets
import time

from .action import require
from .transport import PROTOCOL


def fixture(path, request, image):
    require(path.is_absolute(), "fixture_path_must_be_absolute")
    path.mkdir(parents=True, exist_ok=True, mode=0o700)
    with (path / "lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        state_path = path / "state.json"
        state = (json.loads(state_path.read_text()) if state_path.is_file() else
                 {"observation": None, "captured": 0, "preview": None, "stopped": False, "grippers": {}})
        reply = apply(state, request, image)
        temporary = path / "state.tmp"
        temporary.write_text(json.dumps(state, allow_nan=False))
        temporary.replace(state_path)
        with (path / "events.jsonl").open("a") as stream:
            stream.write(json.dumps({"request": request, "reply": reply}, ensure_ascii=False) + "\n")
        return {"protocol": PROTOCOL, "mode": "fixture", **reply}


def apply(state, request, image):
    operation = request["operation"]
    if operation == "check":
        return {"status": "ready", "robot_ready": False, "visual_evidence": "demo_still"}
    if operation == "observe":
        state["preview"] = None
        state["observation"] = secrets.token_hex(16)
        state["captured"] = time.monotonic()
        return {"status": "observed", "observation_id": state["observation"],
                "images": {"overview": str(image)}, "visual_evidence": "demo_still",
                "grippers": state["grippers"]}
    if operation == "stop":
        state["stopped"] = True
        state["preview"] = None
        return {"status": "stopped"}
    require(not state["stopped"], "stop_latched")
    require(state["observation"] and request["observation_id"] == state["observation"]
            and 0 <= time.monotonic() - state["captured"] < 90, "stale_observation")
    if operation == "project":
        return {"status": "unavailable", "reason": "demo_still_has_no_depth"}
    if operation == "preview":
        token = secrets.token_hex(16)
        state["preview"] = {"token": token, "motion": request["motion"],
                            "tool": request["tool"], "skill": request["skill"]}
        return {"status": "previewed", "preview_id": token, "motion": request["motion"]}
    preview = state["preview"]
    require(preview and request["preview_id"] == preview["token"] and
            all(request[key] == preview[key] for key in ("skill", "tool", "motion")), "preview_mismatch")
    state["preview"] = None
    state["observation"] = None
    motion = request["motion"]
    if motion["primitive"] == "gripper":
        state["grippers"].update(motion["targets"])
    return {"status": "simulated", "grippers": state["grippers"]}
