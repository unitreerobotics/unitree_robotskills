"""kinematics.py: FK / IK round trip, and equality with the original nik.py (which used the hexashell Isaac FK)."""
import importlib.util
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402
from r1d_plates import kinematics as K  # noqa: E402


def _orig_nik():
    """the original task/nik.py, importing isaac.r1_grasp from the original hexashell copy (no Isaac Sim needed)."""
    U.need_orig()
    if "orig_nik" in sys.modules:
        return sys.modules["orig_nik"]
    os.environ["R1D_HEX_TREE"] = os.path.join(U.ORIG, "hexashell")
    os.environ["R1D_URDF"] = U.ORIG_URDF
    try:
        spec = importlib.util.spec_from_file_location("orig_nik", os.path.join(U.ORIG, "task", "nik.py"))
        m = importlib.util.module_from_spec(spec)
        sys.modules["orig_nik"] = m
        spec.loader.exec_module(m)
    finally:
        os.environ.pop("R1D_URDF", None)
    return m


def _rand_q(rng, side, n):
    lo, hi = K.bounds(side)
    return [rng.uniform(lo, hi) for _ in range(n)]


def test_packaged_urdf_is_the_official_one():
    import hashlib
    h = hashlib.sha256(open(os.path.join(U.PKG, "models", "r1d.urdf"), "rb").read()).hexdigest()
    assert h == "39ad1a206c34c3deecd33745ccda0c0c94ece4195f674dfbaf950f567f08809c"
    assert str(K.URDF).endswith("r1d.urdf")


def test_bounds_and_constants():
    assert K.WP_LIM == 0.72 and K.LIFT == 0.20 and K.PAD_X == 0.140
    for sd in ("left", "right"):
        lo, hi = K.bounds(sd)
        assert lo[5] == -0.72 and hi[5] == 0.72
        assert np.all(lo < hi)


def test_ik_round_trip():
    rng = np.random.default_rng(1)
    for sd in ("left", "right"):
        for q in _rand_q(rng, sd, 6):
            p, R = K.tcp(sd, q)
            r = K.solve(sd, p, R, seeds=[q])
            assert r["ok"], r
            p2, R2 = K.tcp(sd, r["q"])
            assert np.linalg.norm(p2 - p) < 0.004 and K.rot_err(R, R2) < 2.0


def test_mirror_symmetry():
    rng = np.random.default_rng(2)
    for q in _rand_q(rng, "right", 5):
        pr, _ = K.tcp("right", q)
        pl, _ = K.tcp("left", K.mirror(q))
        assert abs(pl[0] - pr[0]) < 1e-6 and abs(pl[1] + pr[1]) < 1e-6 and abs(pl[2] - pr[2]) < 1e-6


def test_equal_to_original_nik():
    N = _orig_nik()
    rng = np.random.default_rng(3)
    for sd in ("left", "right"):
        lo0, hi0 = N.bounds(sd)
        lo1, hi1 = K.bounds(sd)
        assert np.array_equal(lo0, lo1) and np.array_equal(hi0, hi1)
        for q in _rand_q(rng, sd, 50):
            p0, R0 = N.tcp(sd, q)
            p1, R1 = K.tcp(sd, q)
            assert np.array_equal(p0, p1) and np.array_equal(R0, R1)          # bit for bit: same arithmetic
        for q in _rand_q(rng, sd, 4):
            p, R = N.tcp(sd, q)
            a, b = N.solve(sd, p, R, seeds=[q]), K.solve(sd, p, R, seeds=[q])
            assert np.array_equal(a["q"], b["q"]) and a["ok"] == b["ok"]
    for x in (0.45, 0.50):
        a, b = N.grasp("right", [x, -0.12, 0.55]), K.grasp("right", [x, -0.12, 0.55])
        assert np.array_equal(a["q"], b["q"]) and a["tilt"] == b["tilt"] and a["jaw_yaw"] == b["jaw_yaw"]
    # the FK model guard.py uses through kinematics.G
    for j, v in N.G.fk.joints.items():
        w = K.G.fk.joints[j]
        assert (v["lower"], v["upper"], v["type"], v["parent"], v["child"]) == (w["lower"], w["upper"], w["type"], w["parent"], w["child"])
        assert np.array_equal(v["T"], w["T"])
    assert N.G.ARM == K.G.ARM and N.G.LIFT == K.G.LIFT and N.G.PAD_X == K.G.PAD_X


if __name__ == "__main__":
    import run_all
    run_all.main([__file__])
