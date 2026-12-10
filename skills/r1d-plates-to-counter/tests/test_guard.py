"""guard.py: the collision model (arm spheres, desk, violations) is the original one, number for number."""
import importlib.util
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402
from r1d_plates import guard as GD  # noqa: E402
from r1d_plates import kinematics as K  # noqa: E402


def _orig_guard():
    U.need_orig()
    if "orig_guard" in sys.modules:
        return sys.modules["orig_guard"]
    task = os.path.join(U.ORIG, "task")
    os.environ["R1D_HEX_TREE"] = os.path.join(U.ORIG, "hexashell")
    os.environ["R1D_URDF"] = U.ORIG_URDF
    sys.path.insert(0, task)                    # the original guard imports nik / r1c as top-level modules
    try:
        spec = importlib.util.spec_from_file_location("orig_guard", os.path.join(task, "guard.py"))
        m = importlib.util.module_from_spec(spec)
        sys.modules["orig_guard"] = m
        spec.loader.exec_module(m)
    finally:
        sys.path.remove(task)
        os.environ.pop("R1D_URDF", None)
    return m


def test_constants():
    assert (GD.BASE_FRONT, GD.BASE_GAP_MIN, GD.MARGIN_XY, GD.CLEAR_HAND, GD.CLEAR_ARM) == (0.227, 0.03, 0.03, 0.03, 0.03)
    assert (GD.CONTACT_TOL, GD.COAST, GD.K_REAL, GD.K_ODO) == (0.07, 0.015, 1.00, 1.00)
    assert GD.DESK_FILE.endswith("/desk.json")


def test_desk_model():
    d = GD.Desk(0.755, 0.40, 0.05, 0.02)
    m = d.moved(dx=0.1, dyaw=0.3, extra=0.01)
    assert abs(m.margin - 0.03) < 1e-12 and m.e > 0
    assert abs(GD.Desk(0.755, 0.40).base_gap() - (0.40 - 0.227)) < 1e-12


def test_equal_to_original_guard():
    O = _orig_guard()
    for k in ("BASE_FRONT", "BASE_GAP_MIN", "MARGIN_XY", "CLEAR_HAND", "CLEAR_ARM", "CONTACT_TOL", "COAST", "K_REAL", "K_ODO"):
        assert getattr(O, k) == getattr(GD, k), k
    assert np.array_equal(O.WAIST_O, GD.WAIST_O)
    rng = np.random.default_rng(4)
    desks = [(0.755, 0.30, 0.0, 0.02), (0.855, 0.45, 0.08, 0.03), (0.755, 0.26, -0.05, 0.0)]
    for sd in ("left", "right"):
        lo, hi = K.bounds(sd)
        for _ in range(40):
            q = rng.uniform(lo, hi)
            a, ia = O.arm_points(sd, q)
            b, ib = GD.arm_points(sd, q)
            assert ia == ib and np.array_equal(a, b)
    hits = 0
    for _ in range(60):
        qL, qR = rng.uniform(*K.bounds("left")), rng.uniform(*K.bounds("right"))
        w, h = float(rng.uniform(-0.6, 0.6)), float(rng.uniform(300, 800))
        for dk in desks:
            dO, dN = O.Desk(*dk).moved(dx=0.05, dyaw=0.1, extra=0.01), GD.Desk(*dk).moved(dx=0.05, dyaw=0.1, extra=0.01)
            assert (dO.e, dO.yaw, dO.margin, dO.base_gap()) == (dN.e, dN.yaw, dN.margin, dN.base_gap())
            for cl in (0.03, 0.0, -0.035):
                v = GD.violations(qL, qR, w, h, dN, cl)
                assert O.violations(qL, qR, w, h, dO, cl) == v
                hits += bool(v)
    assert hits > 50, hits             # the comparison covered real refusals, not only empty lists


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
