"""check_package.py - offline self-check of the skill package (no robot, no network).

    python scripts/check_package.py            layout + secrets scan + all tests except the slow chain comparison
    python scripts/check_package.py --all      also the full verb chain against a fake controller (~5 min)
    python scripts/check_package.py --layout   layout + secrets scan only
Tests that compare with the 2026-11-14 originals need them at ../../_src_1114 (or $R1D_ORIG_SRC) and are skipped
otherwise. Exit code 0 = everything that could run passed.
"""
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REQUIRED = [
    "README.md", "README.zh.md", "SKILL.md", "SKILL.zh.md", "safety.md", "safety.zh.md",
    "scripts/r1.sh", "scripts/_nx_common.sh", "scripts/nxs.sh", "scripts/nx.py", "scripts/nx_peek.py", "scripts/nx_put.py",
    "scripts/nx_preflight.sh", "scripts/start_controller.sh", "scripts/deploy.sh",
    "config/site.example.json", "config/robot.example.json", "config/poses.json", "config/plans/side_blue.json",
    "src/r1d_plates/__init__.py", "src/r1d_plates/paths.py", "src/r1d_plates/client.py", "src/r1d_plates/kinematics.py",
    "src/r1d_plates/guard.py", "src/r1d_plates/grasp.py", "src/r1d_plates/stages.py", "src/r1d_plates/counter.py",
    "src/r1d_plates/startpark.py", "src/r1d_plates/edge_cam.py", "src/r1d_plates/events.py", "src/r1d_plates/recover.py",
    "src/r1d_plates/bin/sidepick.py", "src/r1d_plates/bin/run2.py", "src/r1d_plates/bin/kitchen.py",
    "src/r1d_plates/bin/d4step.py", "src/r1d_plates/bin/stop_recover.py",
    "src/r1d_plates/controller/r1ctl_ff.py", "src/r1d_plates/controller/armff.py",
    "src/r1d_plates/models/r1d.urdf", "src/r1d_plates/models/r1d_calibrated.urdf",
    "src/r1d_plates/perception/see.py", "src/r1d_plates/perception/r1d-see.service",
    "src/r1d_plates/planning/side_pick.py", "src/r1d_plates/planning/grasp_plan.py", "src/r1d_plates/planning/lip_nik.py",
    "tests/run_all.py", ".env.example", ".gitignore", "requirements.txt",
]
SECRET = re.compile(r"/c/code/R1-D|/mnt/c/code|172\.16\.\d|192\.168\.\d|4c:bb:47|password=\"?123\b|R1_SSH_PW:-1")


def layout():
    missing = [f for f in REQUIRED if not os.path.exists(os.path.join(ROOT, f))]
    for f in missing:
        print("MISSING", f)
    hits = []
    for base in ("src", "scripts", "config", "tests"):
        for dp, _, fs in os.walk(os.path.join(ROOT, base)):
            if "__pycache__" in dp:
                continue
            for f in fs:
                p = os.path.join(dp, f)
                if f.endswith((".py", ".sh", ".json", ".service", ".txt")) and p != os.path.abspath(__file__):
                    for i, ln in enumerate(open(p, encoding="utf-8", errors="replace"), 1):
                        if SECRET.search(ln) and "SECRET" not in ln and "pat = re.compile" not in ln:
                            hits.append(f"{os.path.relpath(p, ROOT)}:{i}: {ln.strip()[:100]}")
    for h in hits:
        print("SECRET / SITE PATH", h)
    if os.path.exists(os.path.join(ROOT, ".env")):
        print("note: .env exists (local login data) - it is in .gitignore; never commit it")
    print("layout:", "OK" if not missing else f"{len(missing)} missing", "| secrets scan:", "OK" if not hits else f"{len(hits)} hits")
    return not missing and not hits


def main():
    ok = layout()
    if "--layout" in sys.argv:
        sys.exit(0 if ok else 1)
    tests = sorted(f for f in os.listdir(os.path.join(ROOT, "tests")) if f.startswith("test_") and f.endswith(".py"))
    if "--all" not in sys.argv:
        tests = [t for t in tests if t != "test_chain_equivalence.py"]
    r = subprocess.run([sys.executable, os.path.join(ROOT, "tests", "run_all.py")] + [os.path.join(ROOT, "tests", t) for t in tests])
    sys.exit(0 if (ok and r.returncode == 0) else 1)


if __name__ == "__main__":
    main()
