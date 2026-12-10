"""config/*.example.json + paths.py: every number pulled out of the code has the value the 2026-11-14 code had.

The expected values are written here AND (when the original sources are present) read from the original files with
`ast`, so a typo in the config, in this test or in the extraction would show."""
import ast
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402
from r1d_plates import counter, grasp, guard, kinematics, paths, stages, startpark  # noqa: E402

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

# where each value lived in the original code: (file, NAME or (NAME, index) for tuple assignments)
ORIGINAL = {
    (stages, "PICK_H"): ("run2.py", "PICK_H"), (stages, "COUNTER_H"): ("run2.py", "COUNTER_H"), (stages, "GAP"): ("run2.py", "GAP"),
    (stages, "K_TRUE"): ("run2.py", "K_TRUE"), (stages, "TRAVEL_H"): ("run2.py", "TRAVEL_H"), (stages, "RIM2EDGE"): ("run2.py", "RIM2EDGE"),
    (stages, "AISLE"): ("run2.py", "AISLE"), (stages, "SKILL0"): ("run2.py", "SKILL0"),
    (counter, "PICK_H"): ("kitchen.py", "PICK_H"), (counter, "COUNTER_H"): ("kitchen.py", "COUNTER_H"),
    (counter, "TABLE_GAP"): ("kitchen.py", "TABLE_GAP"), (counter, "PICK_EDGE_TAPE"): ("kitchen.py", "PICK_EDGE_TAPE"),
    (counter, "RIM_H"): ("kitchen.py", "RIM_H"), (counter, "BASKET_DEPTH"): ("kitchen.py", "BASKET_DEPTH"),
    (counter, "BASKET_IN"): ("kitchen.py", "BASKET_IN"), (counter, "SINK"): ("kitchen.py", "SINK"), (counter, "SPOT"): ("kitchen.py", "SPOT"),
    (counter, "GRIP_OPEN"): ("kitchen.py", "GRIP_OPEN"), (counter, "GRIP_REST"): ("kitchen.py", "GRIP_REST"),
    (grasp, "GRIP_EMPTY"): ("sidepick.py", "GRIP_EMPTY"), (grasp, "CLOSE_CMD"): ("sidepick.py", "CLOSE_CMD"),
    (grasp, "HOLD_OPEN"): ("sidepick.py", "HOLD_OPEN"), (grasp, "R_SPEC"): ("sidepick.py", "R_SPEC"),
    (grasp, "RIM"): ("sidepick.py", "RIM"), (grasp, "BASE_R"): ("sidepick.py", "BASE_R"),
    (guard, "K_REAL"): ("guard.py", "K_REAL"), (guard, "K_ODO"): ("guard.py", "K_ODO"), (kinematics, "WP_LIM"): ("nik.py", "WP_LIM"),
    (startpark, "DESK_H"): ("d4step.py", "DESK_H"),
}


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
    cache, bad = {}, []
    for (m, k), (fn, name) in ORIGINAL.items():
        c = cache.setdefault(fn, _orig_constants(fn))
        if name not in c:
            bad.append((fn, name, "not a literal in the original"))
        elif not _same(getattr(m, k), c[name]):
            bad.append((m.__name__, k, getattr(m, k), fn, c[name]))
    assert not bad, bad


def test_paths_defaults():
    home = os.path.expanduser("~")
    if not os.environ.get("R1CTL_HOME"):
        assert paths.R1CTL_HOME == home + "/r1ctl" and paths.DESK_FILE == home + "/r1ctl/desk.json"
    if not os.environ.get("R1SEE_DIR"):
        assert paths.SEE_LATEST == home + "/r1see/latest.json"
    if not os.environ.get("R1_PEEK_DIR"):
        assert paths.PEEK_DIR == home + "/r1_survey/peek"
    if not os.environ.get("R1D_POV_URL"):
        assert paths.POV_URL == "http://127.0.0.1:8099"
    assert os.path.exists(paths.POSES_FILE) and os.path.exists(paths.PLAN_FILE)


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
        r = subprocess.run([sys.executable, "-c", code], env=dict(os.environ, PYTHONPATH=U.SRC, R1D_CONFIG=cfg),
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
