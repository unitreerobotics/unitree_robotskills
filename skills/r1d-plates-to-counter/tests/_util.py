"""Shared helpers for the offline tests (no robot, no network: everything talks to 127.0.0.1 stubs at most).

ORIG = the byte copies of what ran on 2026-11-14 ($R1D_ORIG_SRC, else looked for at `../../_src_1114`, two
directories above this one). Tests that compare against the original code are skipped when it is not there (e.g.
in the published repository).
"""
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))          # skill root
SRC = os.path.join(ROOT, "src")
PKG = os.path.join(SRC, "r1d_plates")


def _find_orig():
    """the 2026-11-14 snapshot: $R1D_ORIG_SRC, else `<skill>/../../_src_1114` (two directories above the skill
    directory). 2026-12-22: a second candidate that named this package's review folder was removed - the snapshot
    is not part of the repository, and a checkout that keeps it somewhere else says so with $R1D_ORIG_SRC."""
    env = os.environ.get("R1D_ORIG_SRC")
    if env:
        return os.path.normpath(env)
    return os.path.normpath(os.path.join(ROOT, "..", "..", "_src_1114"))


ORIG = _find_orig()
HAVE_ORIG = os.path.isdir(os.path.join(ORIG, "task")) and os.path.isdir(os.path.join(ORIG, "hexashell", "isaac"))
ORIG_URDF = os.path.join(ORIG, "controller", "models", "r1d.urdf")
# Home directory of the robot login as the 2026-11-14 sources spell it (they hard-code absolute paths). Every rewrite of
# that prefix goes through this one value; $R1D_ORIG_HOME moves it for originals taken from a robot with another login.
ROBOT_HOME = os.environ.get("R1D_ORIG_HOME", "/home/unitree").rstrip("/")
DEAD_URL = "http://127.0.0.1:9"          # discard port: nothing listens, connections are refused at once

if SRC not in sys.path:
    sys.path.insert(0, SRC)


class Skip(Exception):
    """raised by a test that cannot run here (the plain-script runner reports it as SKIP)."""


def need_orig():
    if not HAVE_ORIG:
        try:
            import pytest  # noqa: PLC0415
            pytest.skip(f"original sources not found at {ORIG}")
        except ImportError:
            raise Skip(f"original sources not found at {ORIG}") from None


def tmpdir(tag):
    d = tempfile.mkdtemp(prefix=f"r1d_{tag}_")
    return d


def orig_tree(dst, port=None, pov_url=DEAD_URL):
    """the 2026-11-14 robot layout under dst (r1ctl/, r1d_pov/, r1_survey/peek, r1see/) with every path under the robot
    login's home (ROBOT_HOME) and the dashboard URL rewritten to dst / DEAD_URL, and (optionally) the controller port
    -> port. Returns dst."""
    T = os.path.join(ORIG, "task")
    lay = {"r1ctl": [f for f in os.listdir(T) if f.endswith((".py", ".json")) and f not in ("ev.py", "edge_cam.py")],
           "r1d_pov": ["ev.py"], "r1_survey": ["edge_cam.py"]}
    for sub, files in lay.items():
        os.makedirs(os.path.join(dst, sub), exist_ok=True)
        for f in files:
            txt = open(os.path.join(T, f), encoding="utf-8").read()
            txt = txt.replace(ROBOT_HOME + "/", dst.rstrip("/") + "/").replace("http://127.0.0.1:8099", pov_url)
            if f == "r1c.py" and port is not None:
                txt = txt.replace('port=7777', f'port={int(port)}')
            open(os.path.join(dst, sub, f), "w", encoding="utf-8").write(txt)
    for sub in ("r1_survey/peek", "r1see", "r1ctl/log"):
        os.makedirs(os.path.join(dst, sub), exist_ok=True)
    see = open(os.path.join(ORIG, "perception", "see.py"), encoding="utf-8").read()       # edge_cam imports ~/r1see/see.py
    open(os.path.join(dst, "r1see", "see.py"), "w", encoding="utf-8").write(see)
    return dst


def orig_env(extra=None):
    env = dict(os.environ, R1D_HEX_TREE=os.path.join(ORIG, "hexashell"), R1D_URDF=ORIG_URDF, R1D_POV_EVENTS=DEAD_URL + "/events",
               PYTHONDONTWRITEBYTECODE="1")
    env.pop("PYTHONPATH", None)
    env.update(extra or {})
    return env


def new_env(home, port=None, extra=None):
    """environment of the packaged code with its runtime state in `home` (R1CTL_HOME etc.)."""
    env = dict(os.environ, R1CTL_HOME=os.path.join(home, "r1ctl"), R1SEE_DIR=os.path.join(home, "r1see"),
               R1_PEEK_DIR=os.path.join(home, "r1_survey", "peek"), R1D_POV_URL=DEAD_URL, R1D_POV_EVENTS=DEAD_URL + "/events",
               PYTHONPATH=SRC, PYTHONDONTWRITEBYTECODE="1")
    for sub in ("r1ctl/log", "r1see", "r1_survey/peek"):
        os.makedirs(os.path.join(home, sub), exist_ok=True)
    env.pop("R1D_URDF", None)
    if port is not None:
        env["R1CTL_PORT"] = str(port)
    env.update(extra or {})
    return env


def run(cmd, env, cwd=None, timeout=300):
    r = subprocess.run(cmd, env=env, cwd=cwd, capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout, r.stderr


def rmtree(d):
    shutil.rmtree(d, ignore_errors=True)
