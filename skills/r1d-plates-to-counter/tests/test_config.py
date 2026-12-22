"""config/*.example.json + paths.py: every number pulled out of the code has the value the 2026-11-14 code had.

The expected values are written here AND (when the original sources are present) read from the original files with
`ast`, so a typo in the config, in this test or in the extraction would show."""
import ast
import json
import math
import os
import re
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402
from r1d_plates import counter, grasp, guard, kinematics, stages, startpark  # noqa: E402

EXPECTED = {   # module attribute -> value in the 2026-11-14 code (file: name)
    (stages, "PICK_H"): 0.755, (stages, "COUNTER_H"): 0.855, (stages, "GAP"): 1.60, (stages, "K_TRUE"): 1.00,
    (stages, "TRAVEL_H"): 530.0, (stages, "RIM2EDGE"): 0.08, (stages, "AISLE"): 1.0, (stages, "BASE_HALF"): 0.25,
    (stages, "WIDE"): 0.035, (stages, "Y_TGT"): 0.0, (stages, "Y_OK"): (-0.07, 0.07), (stages, "TURN_TOL"): 0.30,
    (stages, "SPOT_ARG"): "0.15,0.0",
    (stages, "SKILL0"): {"nudge": {"left": [0.005, -0.008, 0.030], "right": [0.005, -0.015, 0.037]},
                         "hold_grip": {"left": 0.651, "right": 0.604}, "src": "z 30 / 37 mm: what held on 2026-11-14 (blue, pink)"},
    (counter, "PICK_H"): 0.755, (counter, "COUNTER_H"): 0.855, (counter, "TABLE_GAP"): 1.60, (counter, "PICK_EDGE_TAPE"): 0.567,
    (counter, "RIM_H"): 0.15, (counter, "BASKET_DEPTH"): 0.12, (counter, "BASKET_IN"): (0.18, 0.38), (counter, "SINK"): (0.28, 0.0),
    (counter, "SPOT"): (0.15, 0.30), (counter, "GRIP_OPEN"): 1.817, (counter, "GRIP_REST"): 0.5, (counter, "LEG_SHORT"): 0.12,
    (counter, "RETREAT"): 0.15, (counter, "SIDE_MIN"): 0.02, (counter, "DH_TOL"): 0.03, (counter, "SPLIT"): math.radians(85.0),
    (counter, "CLEAR_MIN"): 0.08, (counter, "STEP_DZ"): 0.005, (counter, "DESCENT_MAX"): 0.045, (counter, "APPROACH_DZ"): 0.03,
    (grasp, "DESK_H"): 0.755, (grasp, "GRIP_EMPTY"): 0.08, (grasp, "CLOSE_CMD"): 0.54, (grasp, "HOLD_OPEN"): 0.02,
    (grasp, "GRIP_CLOSED"): 0.5, (grasp, "GRIP_OPEN_ABORT"): 2.04,
    (grasp, "R_SPEC"): {"pink": 0.100, "purple": 0.0975, "blue": 0.100}, (grasp, "RIM"): {"pink": 0.0275, "purple": 0.025, "blue": 0.0275},
    (grasp, "BASE_R"): {"pink": 0.090, "purple": 0.080, "blue": 0.090},
    (guard, "K_REAL"): 1.00, (guard, "K_ODO"): 1.00, (kinematics, "WP_LIM"): 0.72,
    (startpark, "DESK_H"): 0.755, (startpark, "GAP"): 1.60, (startpark, "R2E"): 0.07, (startpark, "TRAVEL_H"): 530.0,
}

# where each value lived in the original code, one of three forms:
#   (file, NAME)          a top-level `NAME = literal` / `A, B = l1, l2` of the original file
#   (file, NAME, "expr")  NAME's right-hand side is not a literal (math.radians(...), os.environ.get(...)): the ORIGINAL
#                         source text of that right-hand side is evaluated (R1_* variables removed from the environment)
#   (file, re.compile(r"regex"))  the value is a literal inside a line of the original file: the regex must match
#                                 exactly once and its first group is the original value
ORIGINAL = {
    (stages, "PICK_H"): ("run2.py", "PICK_H"), (stages, "COUNTER_H"): ("run2.py", "COUNTER_H"), (stages, "GAP"): ("run2.py", "GAP"),
    (stages, "K_TRUE"): ("run2.py", "K_TRUE"), (stages, "TRAVEL_H"): ("run2.py", "TRAVEL_H"), (stages, "RIM2EDGE"): ("run2.py", "RIM2EDGE"),
    (stages, "AISLE"): ("run2.py", "AISLE"), (stages, "SKILL0"): ("run2.py", "SKILL0"),
    (stages, "BASE_HALF"): ("run2.py", "BASE_HALF"), (stages, "WIDE"): ("run2.py", "WIDE"), (stages, "Y_TGT"): ("run2.py", "Y_TGT"),
    (stages, "Y_OK"): ("run2.py", "Y_OK"), (stages, "TURN_TOL"): ("run2.py", "TURN_TOL"),
    (stages, "SPOT_ARG"): ("run2.py", re.compile(r'"--spot", "([0-9.,-]+)"')),    # the fixed --spot argument of run2.py grasp
    (counter, "PICK_H"): ("kitchen.py", "PICK_H"), (counter, "COUNTER_H"): ("kitchen.py", "COUNTER_H"),
    (counter, "TABLE_GAP"): ("kitchen.py", "TABLE_GAP"), (counter, "PICK_EDGE_TAPE"): ("kitchen.py", "PICK_EDGE_TAPE"),
    (counter, "RIM_H"): ("kitchen.py", "RIM_H"), (counter, "BASKET_DEPTH"): ("kitchen.py", "BASKET_DEPTH"),
    (counter, "BASKET_IN"): ("kitchen.py", "BASKET_IN"), (counter, "SINK"): ("kitchen.py", "SINK"), (counter, "SPOT"): ("kitchen.py", "SPOT"),
    (counter, "GRIP_OPEN"): ("kitchen.py", "GRIP_OPEN"), (counter, "GRIP_REST"): ("kitchen.py", "GRIP_REST"),
    (counter, "LEG_SHORT"): ("kitchen.py", "LEG_SHORT"), (counter, "RETREAT"): ("kitchen.py", "RETREAT"),
    (counter, "SIDE_MIN"): ("kitchen.py", "SIDE_MIN"), (counter, "DH_TOL"): ("kitchen.py", "DH_TOL"),
    (counter, "SPLIT"): ("kitchen.py", "SPLIT", "math.radians(85.0)"),
    (counter, "CLEAR_MIN"): ("kitchen.py", "CLEAR_MIN"), (counter, "STEP_DZ"): ("kitchen.py", "STEP_DZ"),
    (counter, "DESCENT_MAX"): ("kitchen.py", "DESCENT_MAX"), (counter, "APPROACH_DZ"): ("kitchen.py", "APPROACH_DZ"),
    (grasp, "GRIP_EMPTY"): ("sidepick.py", "GRIP_EMPTY"), (grasp, "CLOSE_CMD"): ("sidepick.py", "CLOSE_CMD"),
    (grasp, "HOLD_OPEN"): ("sidepick.py", "HOLD_OPEN"), (grasp, "R_SPEC"): ("sidepick.py", "R_SPEC"),
    (grasp, "RIM"): ("sidepick.py", "RIM"), (grasp, "BASE_R"): ("sidepick.py", "BASE_R"),
    (grasp, "DESK_H"): ("sidepick.py", "DESK_H", 'float(os.environ.get("R1_DESK_H", "0.755"))'),
    (grasp, "GRIP_CLOSED"): ("sidepick.py", re.compile(r"abs\(g - (0\.\d+)\) < GRIP_EMPTY")),          # the literal of the empty-grasp check
    (grasp, "GRIP_OPEN_ABORT"): ("sidepick.py", re.compile(r"grip_left=(2\.04), grip_right=2\.04")),     # the literal of abort
    (guard, "K_REAL"): ("guard.py", "K_REAL"), (guard, "K_ODO"): ("guard.py", "K_ODO"), (kinematics, "WP_LIM"): ("nik.py", "WP_LIM"),
    (startpark, "DESK_H"): ("d4step.py", "DESK_H"),
    (startpark, "GAP"): ("d4step.py", re.compile(r"min\(float\(a\[0\]\) if a else 0\.60, (1\.60) - 0\.50 -")),   # engage: rear space
    (startpark, "R2E"): ("d4step.py", re.compile(r"def plate_edge\(c, r2e=(0\.\d+)\)")),
    (startpark, "TRAVEL_H"): ("d4step.py", re.compile(r"S\.lift\(float\(a\[0\]\) if a else (530\.0)\)")),
}
assert set(ORIGINAL) == set(EXPECTED), sorted(k[1] for k in set(EXPECTED) ^ set(ORIGINAL))    # every value is guarded


def _orig_constants(fn):
    """NAME -> literal value of every top-level `NAME = literal` / `A, B = l1, l2` in an original task file."""
    tree = ast.parse(open(os.path.join(U.ORIG, "task", fn), encoding="utf-8").read())
    out = {}
    for node in tree.body:
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        t, v = node.targets[0], node.value
        pairs = list(zip(t.elts, v.elts)) if isinstance(t, ast.Tuple) and isinstance(v, ast.Tuple) else [(t, v)]
        for tt, vv in pairs:
            if isinstance(tt, ast.Name):
                try:
                    out[tt.id] = ast.literal_eval(vv)
                except ValueError:
                    pass
    return out


def _orig_rhs_source(fn, name):
    """the original source text of NAME's top-level right-hand side (None if NAME is not assigned at top level)."""
    src = open(os.path.join(U.ORIG, "task", fn), encoding="utf-8").read()
    for node in ast.parse(src).body:
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        t, v = node.targets[0], node.value
        pairs = list(zip(t.elts, v.elts)) if isinstance(t, ast.Tuple) and isinstance(v, ast.Tuple) else [(t, v)]
        for tt, vv in pairs:
            if isinstance(tt, ast.Name) and tt.id == name:
                return ast.get_source_segment(src, vv)
    return None


def _orig_value(where):
    """the value the original code used, see ORIGINAL for the three forms."""
    fn, name = where[0], where[1]
    if len(where) == 3:                                   # expression: evaluated from the ORIGINAL source text
        rhs = _orig_rhs_source(fn, name)
        if rhs != where[2]:
            return None, f"the original has {rhs!r} for {name}, not {where[2]!r}"
        env = {k: v for k, v in os.environ.items() if not k.startswith(("R1_", "R1D_", "R1CTL_"))}
        return eval(rhs, {"math": math, "os": types.SimpleNamespace(environ=env), "float": float, "str": str}), ""   # noqa: S307
    src = open(os.path.join(U.ORIG, "task", fn), encoding="utf-8").read()
    if isinstance(name, re.Pattern):                       # regex: one match, first group is the value
        found = name.findall(src)
        if len(found) != 1:
            return None, f"{len(found)} matches of {name.pattern} in {fn}"
        g = found[0]
        try:
            lit = ast.literal_eval(g)                     # a number in the source stays a number; anything else (0.15,0.0) is text
        except (ValueError, SyntaxError):
            lit = g
        return (lit if isinstance(lit, (int, float)) and not isinstance(lit, bool) else g), ""
    c = _orig_constants(fn)
    if name not in c:
        return None, f"{name} is not a literal in {fn}"
    return c[name], ""


def _same(a, b):
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_same(a[k], b[k]) for k in a)
    return a == b and type(a) in (type(b), int, float) and type(b) in (type(a), int, float)


def test_values_equal_2026_11_14():
    bad = [(m.__name__, k, getattr(m, k), v) for (m, k), v in EXPECTED.items() if not _same(getattr(m, k), v)]
    assert not bad, bad


def test_values_equal_original_source():
    U.need_orig()
    bad = []
    for (m, k), where in ORIGINAL.items():
        want, why = _orig_value(where)
        if why:
            bad.append((where[0], where[1], why))
        elif not _same(getattr(m, k), want):
            bad.append((m.__name__, k, getattr(m, k), where[0], want))
    assert not bad, bad


def test_paths_defaults():
    """the defaults hold when the caller sets nothing: the four variables are REMOVED for this check (they may be set
    in the environment of a developer machine, which used to turn every assertion below into a no-op)."""
    import subprocess
    code = ("import os; from r1d_plates import paths; print(paths.R1CTL_HOME, paths.DESK_FILE, paths.SEE_LATEST, "
            "paths.PEEK_DIR, paths.POV_URL, os.path.exists(paths.POSES_FILE), os.path.exists(paths.PLAN_FILE))")
    env = {k: v for k, v in os.environ.items() if k not in ("R1CTL_HOME", "R1SEE_DIR", "R1_PEEK_DIR", "R1D_POV_URL")}
    env["PYTHONPATH"] = U.SRC
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    r = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    home = os.path.expanduser("~")
    assert r.stdout.split("\n")[0].split(" ") == [home + "/r1ctl", home + "/r1ctl/desk.json", home + "/r1see/latest.json",
                                                  home + "/r1_survey/peek", "http://127.0.0.1:8099", "True", "True"], r.stdout


def test_config_files_well_formed():
    for fn in ("site.example.json", "robot.example.json"):
        d = json.load(open(os.path.join(U.ROOT, "config", fn), encoding="utf-8"))
        for k, v in d.items():
            if k.startswith("_"):
                continue
            assert isinstance(v, dict) and "value" in v and v.get("comment"), (fn, k)


def test_override_key_by_key():
    import subprocess
    d = U.tmpdir("cfg")
    try:
        cfg = os.path.join(d, "config")
        os.makedirs(os.path.join(cfg, "plans"))
        for fn in ("site.example.json", "robot.example.json", "poses.json"):
            open(os.path.join(cfg, fn), "w").write(open(os.path.join(U.ROOT, "config", fn), encoding="utf-8").read())
        json.dump({"counter_h": {"value": 0.9, "comment": "test"}}, open(os.path.join(cfg, "site.json"), "w"))
        code = "from r1d_plates import paths; print(paths.SITE['counter_h'], paths.SITE['pick_table_h'], paths.ROBOT['odom_k_odo'])"
        r = subprocess.run([sys.executable, "-c", code], env=dict(os.environ, PYTHONPATH=U.SRC, R1D_CONFIG=cfg,
                                                                  PYTHONDONTWRITEBYTECODE="1"),
                           capture_output=True, text=True, timeout=60)
        assert r.stdout.split() == ["0.9", "0.755", "1.0"], (r.stdout, r.stderr)
    finally:
        U.rmtree(d)


def test_shipped_data_files_are_the_originals():
    U.need_orig()
    for a, b in (("config/poses.json", "task/poses.json"), ("config/plans/side_blue.json", "task/side_blue.json")):
        assert open(os.path.join(U.ROOT, a), "rb").read() == open(os.path.join(U.ORIG, b), "rb").read(), a


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
