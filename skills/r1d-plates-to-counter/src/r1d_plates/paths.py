"""paths - every robot-side path, URL and config file of the skill in one place.

All defaults are the values the 2026-11-14 run used on the NX (the login's home, ``~``).
Each one can be moved with an environment variable; the task modules (startpark, grasp, stages, counter, guard,
kinematics, events, client, perception) take every robot-side path and URL from here.
Known exceptions: the controller ``controller/r1ctl_ff.py`` is the 2026-11-14 file and still hard-codes
``~/r1d_v1/assets/r1d.urdf`` (falls back to the packaged model when it is missing), ``~/r1ctl/rest_pose.json`` and
``~/r1ctl/log`` (it does not read R1CTL_HOME; ``R1CTL_REST_FILE`` moves the first); ``scripts/deploy.sh`` creates
``~/r1ctl/log ~/r1_survey/peek ~/r1see``. Events: r1.sh exports ``R1D_POV_EVENTS=$R1D_POV_URL/events`` for the task
side (events.py reads it; .env may override it), while the controller posts its motor-fault event to the fixed
``http://127.0.0.1:8099/events``.

  R1CTL_HOME    ~/r1ctl                 runtime state: desk.json, sidepick_state.json, kitchen_state.json, runlog.jsonl,
                                        skill.json, run2_ref.json, handcal.json (also the controller's log/ and rest_pose.json)
  R1SEE_DIR     ~/r1see                 perception output (latest.json, desk_prior.json, out/)
  R1_PEEK_DIR   ~/r1_survey/peek        head / wrist snapshots that r1.sh copies to the laptop
  R1D_POV_URL   http://127.0.0.1:8099   recording dashboard (snapshots, overlay, rec/status); events: R1D_POV_EVENTS (events.py)
  R1D_CONFIG    <skill root>/config     poses.json, plans/, site(.example).json, robot(.example).json
  R1D_URDF      <package>/models/r1d.urdf   robot model for the kinematics (the official r1d.urdf, sha256 39ad1a20...809c)

Config files: ``config/<name>.json`` overrides ``config/<name>.example.json`` key by key. Each entry is
``{"value": ..., "comment": "source + date"}``; keys starting with ``_`` are comments.
"""
import json
import os
from pathlib import Path

PKG_DIR = Path(__file__).resolve().parent              # .../src/r1d_plates
ROOT = PKG_DIR.parents[1]                              # skill root: config/, scripts/, src/
BIN_DIR = str(PKG_DIR / "bin")                         # launchers that keep the original script names (stop button)
MODELS_DIR = PKG_DIR / "models"


def _dir(env, default):
    return os.path.expanduser(os.environ.get(env) or default).rstrip("/") or "/"


# ---- runtime state on the NX (same files as 2026-11-14) ----
R1CTL_HOME = _dir("R1CTL_HOME", "~/r1ctl")
DESK_FILE = f"{R1CTL_HOME}/desk.json"                  # guard: table model (edge, height, space behind)
SIDEPICK_STATE = f"{R1CTL_HOME}/sidepick_state.json"   # grasp session (plan, waypoint index, nudges, holding)
KITCHEN_STATE = f"{R1CTL_HOME}/kitchen_state.json"     # carry plan + place phase
RUNLOG = f"{R1CTL_HOME}/runlog.jsonl"                  # one line per stage (stages.py)
SKILL_FILE = f"{R1CTL_HOME}/skill.json"                # learned per-colour start nudges (set aside by `r1.sh start`)
REF_FILE = f"{R1CTL_HOME}/run2_ref.json"               # dog-leg reference odometry (set aside by `r1.sh start`)
HANDCAL_FILE = f"{R1CTL_HOME}/handcal.json"            # per-hand height calibration (read only by the removed `sidepick load` of 2026-11-14; nothing in this package reads it)

# ---- perception and dashboard ----
R1SEE_DIR = _dir("R1SEE_DIR", "~/r1see")
SEE_LATEST = f"{R1SEE_DIR}/latest.json"
PEEK_DIR = _dir("R1_PEEK_DIR", "~/r1_survey/peek")
POV_URL = (os.environ.get("R1D_POV_URL") or "http://127.0.0.1:8099").rstrip("/")

# ---- config shipped with the package ----
CONFIG_DIR = Path(os.environ.get("R1D_CONFIG") or (ROOT / "config"))
POSES_FILE = str(CONFIG_DIR / "poses.json")            # taught INIT arm posture (operator, 2026-11-11)
PLAN_FILE = str(CONFIG_DIR / "plans" / "side_blue.json")   # the one grasp plan used for every plate on 2026-11-14


def urdf_path():
    """robot model for kinematics.py: $R1D_URDF (what the NX env.sh sets) or the packaged official r1d.urdf."""
    return Path(os.environ.get("R1D_URDF") or (MODELS_DIR / "r1d.urdf"))


def _flatten(d):
    return {k: (v["value"] if isinstance(v, dict) and "value" in v else v) for k, v in d.items() if not k.startswith("_")}


def load_config(name):
    """values of config/<name>.example.json, overridden key by key by config/<name>.json (if present)."""
    out = {}
    for fn in (f"{name}.example.json", f"{name}.json"):
        p = CONFIG_DIR / fn
        if p.exists():
            with open(p, encoding="utf-8") as f:
                out.update(_flatten(json.load(f)))
    if not out:
        raise SystemExit(f"config: neither {CONFIG_DIR}/{name}.json nor {name}.example.json found")
    return out


SITE = load_config("site")
ROBOT = load_config("robot")
