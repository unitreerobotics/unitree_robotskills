"""counter.py (was kitchen.py) in its offline mode (--dry --offline: no controller, joints from the plan): the carry
plan table and the printed action sequences of plan / place / shift / waist are the original ones, character for
character, for several lifts / pick edges / spots."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402

CASES = [
    ["plan", "--target", "counter", "--spot", "0.15,0.0"],
    ["plan", "--target", "counter", "--spot", "0.15,0.0", "--pick-edge", "0.3470", "--lift", "550"],
    ["plan", "--target", "counter", "--spot", "0.15,0.0", "--pick-edge", "0.2900", "--lift", "600"],
    ["plan", "--target", "basket"],
    ["place", "--target", "counter", "--pick-edge", "0.3470", "--lift", "550"],
    ["place", "--target", "counter", "--stack", "--pick-edge", "0.3470"],
    ["shift", "--by=0,0.02"],
    ["shift", "--by=0.07,0"],
    ["waist", "--to=0.2"],
    ["waist", "--to=1.5"],
    ["status"],
]


def test_dry_offline_same_output():
    U.need_orig()
    d = U.tmpdir("counter")
    try:
        A, B = os.path.join(d, "orig"), os.path.join(d, "new")
        U.orig_tree(A)
        envA, envB = U.orig_env(), U.new_env(B)
        planA = os.path.join(A, "r1ctl", "side_blue.json")
        planB = os.path.join(U.ROOT, "config", "plans", "side_blue.json")
        bad = []
        for c in CASES:
            extra = [] if c[0] == "status" else ["--dry", "--offline"]
            ra = U.run([sys.executable, os.path.join(A, "r1ctl", "kitchen.py")] + c + extra + ["--pick-plan", planA], envA, cwd=d)
            rb = U.run([sys.executable, os.path.join(U.PKG, "bin", "kitchen.py")] + c + extra + ["--pick-plan", planB], envB, cwd=d)
            if c[0] == "status":
                ra = (ra[0], ra[1], "")          # status needs no controller; stderr irrelevant
                rb = (rb[0], rb[1], "")
            # tracebacks / argparse errors carry the script path; compare their last line only
            ea, eb = (ra[2].strip().splitlines() or [""])[-1], (rb[2].strip().splitlines() or [""])[-1]
            if (ra[0], ra[1], ea) != (rb[0], rb[1], eb):
                bad.append((c, ra[0], rb[0], ea, eb, ra[1][-1500:], rb[1][-1500:]))
        assert not bad, "\n\n".join(map(str, bad))
    finally:
        U.rmtree(d)


def test_removed_verbs_are_refused():
    d = U.tmpdir("counter2")
    try:
        env = U.new_env(d)
        for verb in ("survey", "carry", "back"):
            rc, out, err = U.run([sys.executable, os.path.join(U.PKG, "bin", "kitchen.py"), verb, "--dry", "--offline"], env, cwd=d)
            assert rc == 2 and "invalid choice" in err, (verb, rc, err)
    finally:
        U.rmtree(d)


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
