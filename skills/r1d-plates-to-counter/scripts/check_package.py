"""check_package.py - offline self-check of the skill package (no robot, no network).

    python scripts/check_package.py            layout + secrets scan + all tests except the slow chain comparison
    python scripts/check_package.py --all      also the full verb chain against a fake controller (about 9 min with
                                               the 11-14 originals present)
    python scripts/check_package.py --layout   layout + secrets scan only
Tests that compare with the 2026-11-14 originals need that snapshot at $R1D_ORIG_SRC, or at ../../_src_1114 (two
directories above the skill); without it they are skipped. Exit code 0 = everything that could run passed.
Layout: every file in REQUIRED must be there, and every file found in the package must be in REQUIRED or OPTIONAL
(a local .env is a failure, not a note).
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
    "src/r1d_plates/controller/__init__.py", "src/r1d_plates/perception/__init__.py",
    "src/r1d_plates/planning/__init__.py",
    "tests/run_all.py", "tests/_util.py", "tests/fake_ctl.py", "tests/test_chain_equivalence.py", "tests/test_config.py",
    "tests/test_counter_dry.py", "tests/test_guard.py", "tests/test_imports.py", "tests/test_kinematics.py",
    "tests/test_r1sh_dry.py", "tests/test_r1sh_status.py", "tests/test_transport.py",
    ".env.example", ".gitignore", "requirements.txt", "ruff.toml",
    "THIRD_PARTY_NOTICES.md", "THIRD_PARTY_NOTICES.zh.md",
    "docs/architecture.md", "docs/architecture.zh.md", "docs/experience.md", "docs/experience.zh.md",
    "docs/operation_manual.md", "docs/operation_manual.zh.md", "docs/script_inventory.md", "docs/script_inventory.zh.md",
    "docs/validation.md", "docs/validation.zh.md",
    "assets/wrist_ok_held.jpg", "assets/wrist_bad_squirt.jpg",
    "scripts/" + os.path.basename(__file__),              # this script (it holds the scan patterns themselves)
]
# Files an operator legitimately creates from the shipped examples (both in .gitignore): allowed, not required. Any other
# file found in the package is reported as UNEXPECTED and fails the layout check - that is how a local .env, a stray
# script or build output is caught.
OPTIONAL = ["config/site.json", "config/robot.json"]
# Directories of local state / build output that are never part of the package (.gitignore); not walked at all.
SKIP_DIRS = ("__pycache__", ".git", ".ruff_cache", "peek", "plans_out", os.path.join("tests", "_out"))
# 2026-12-22: the author's laptop path is no longer spelled out - any WSL drive mount (/mnt/<letter>/) and any
# single-letter absolute directory (/c/...) count, like any Windows path (WINDOWS_PATH below).
SECRET = re.compile(r"/mnt/[a-z]/|(?<![A-Za-z0-9_./-])/[a-z]/[A-Za-z0-9_~\-]|172\.16\.\d|192\.168\.\d|R1_\d{5}|"
                    r"(?:R1_SSH_PW|password|passwd) *[:=] *[\"']?(?![-<{}$])(?!os\.environ)[^\s\"'#<>{}$]{3,}")
# 2026-12-11: the old scan knew the author's laptop path, two site prefixes and one MAC prefix only. These patterns are
# site-independent: any private / site address, any MAC, any robot serial, the robot's home, any Windows path, a
# password default baked into a script, a short numeric literal quoted as the value of something named like a credential.
# 2026-12-21: the vendor MAC prefix of the robot this package was built on was dropped from SECRET - any MAC is found by
# MAC below (colon form). PW_DEFAULT now also catches the unquoted form `R1_SSH_PW=${R1_SSH_PW:-...}` (the original r1.sh of
# 2026-11-14 wrote the default that way, and SECRET refuses a `$` right after `=`). MAC now also catches the
# dash-separated form `aa-bb-cc-dd-ee-ff`, which .env.example used to show as an example.
PRIVATE_IP = re.compile(r"(?<![\w.])(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})(?![\w.])")
MAC = re.compile(r"(?<![<\w:-])[0-9a-fA-F]{2}([:-][0-9a-fA-F]{2}){5}(?![>\w:-])")
ROBOT_HOME = re.compile(r"/home/unitree")
WINDOWS_PATH = re.compile(r"(?<![\w])[A-Za-z]:[\\/][A-Za-z0-9_.]")
PW_DEFAULT = re.compile(r'R1_SSH_PW=["\']?\$\{R1_SSH_PW:-[^}\s]')     # a non-empty default after ":-", quoted or not
# 2026-12-22: the old rule spelled out the digits of one historical password - in the pattern and in the name of the
# variable. It is the general form now: a short all-digit literal quoted as the value or the default of something
# named like a credential (same shape as the meeting-room package's "numeric credential" rule).
NUMERIC_CRED = re.compile(r"(?i)(?:pass(?:word|wd)?|pw|secret|token|login)[A-Za-z0-9_]*\s*[:=]\s*[\"']\d{2,8}[\"']"
                          r"|\$\{[A-Za-z_]*(?:PW|PASSWORD|PASSWD)[A-Za-z_]*:-[\"']?\d{2,8}")
# The scan covers EVERY text file of the package (docs, README, requirements.txt, ruff.toml ... included), not only
# src / scripts / config / tests. Skipped:
#   - images / binaries (they are not text; a byte 0 marks them) and the SKIP_DIRS of local state / build output
#   - this file (it holds the patterns themselves)
# Exempt files - and ONLY these - are the files that must spell out the patterns they compare against or look for:
#   - tests/_util.py and tests/test_r1sh_dry.py: they quote the 2026-11-14 original r1.sh / task sources verbatim,
#     including that robot's home path (/home/unitree/...), to compare the package with them line by line
#   - tests/test_transport.py and tests/test_r1sh_status.py: they use the documentation address 192.0.2.1, a
#     locally administered test MAC (02:00:00:00:00:0x) and the password "pw-test" on purpose (synthetic values,
#     nothing of a real robot)
#   - tests/test_r1sh_dry.py also holds the pattern list of its own test_no_secrets_or_site_paths_in_scripts
# .env is NOT exempt: a present .env is a layout failure (see layout()), so it is never scanned.
# 2026-12-21: the names are full paths relative to the package root (they were compared with the file name alone, so
# any other file called `_util.py`, `test_r1sh_dry.py` or `test_transport.py` anywhere in the package was skipped too).
EXEMPT_FILES = {"tests/_util.py", "tests/test_r1sh_dry.py", "tests/test_r1sh_status.py", "tests/test_transport.py"}
BINARY_EXT = (".jpg", ".jpeg", ".png", ".gif", ".webp", ".bmp", ".stl", ".STL", ".pyc", ".tgz", ".gz", ".zip", ".webm",
              ".mp4", ".mkv", ".pdf")


def _private_ip(m):
    """True for an IPv4 address that may name a real machine: everything except loopback and the three documentation
    ranges of RFC 5737 (192.0.2.0/24, 198.51.100.0/24, 203.0.113.0/24)."""
    a, b = int(m.group(1)), int(m.group(2))
    return not (a == 127 or (a, b) in ((192, 0), (198, 51), (203, 0)))


def _secret_hits(ln):
    """names of the patterns that match this line ("" = none)."""
    names = []
    if SECRET.search(ln):
        names.append("secret")
    if any(_private_ip(m) for m in PRIVATE_IP.finditer(ln)):
        names.append("ip")
    if MAC.search(ln):
        names.append("mac")
    if ROBOT_HOME.search(ln):
        names.append("robot-home")
    if WINDOWS_PATH.search(ln):
        names.append("windows-path")
    if PW_DEFAULT.search(ln):
        names.append("pw-default")
    if NUMERIC_CRED.search(ln):
        names.append("numeric-cred")
    return names


def _all_files():
    """every file of the package as a path relative to ROOT (POSIX separators), SKIP_DIRS not walked."""
    for dp, dns, fs in os.walk(ROOT):
        dns[:] = [d for d in dns if os.path.relpath(os.path.join(dp, d), ROOT) not in SKIP_DIRS
                  and d not in ("__pycache__", ".git", ".ruff_cache")]
        for f in fs:
            yield os.path.relpath(os.path.join(dp, f), ROOT).replace(os.sep, "/")


def _text_files():
    for rel in _all_files():
        p = os.path.join(ROOT, rel)
        if rel in EXEMPT_FILES or rel == "scripts/" + os.path.basename(__file__) or rel.endswith(BINARY_EXT):
            continue
        try:
            if b"\0" in open(p, "rb").read():
                continue
        except OSError:
            continue
        yield p


def layout():
    missing = [f for f in REQUIRED if not os.path.exists(os.path.join(ROOT, f))]
    for f in missing:
        print("MISSING", f)
    known = set(REQUIRED) | set(OPTIONAL)
    unexpected = sorted(f for f in _all_files() if f not in known)
    for f in unexpected:
        print("UNEXPECTED", f, "(local login data - never commit it)" if f == ".env" else "(not part of the package)")
    hits = []
    for p in _text_files():
        for i, ln in enumerate(open(p, encoding="utf-8", errors="replace"), 1):
            names = _secret_hits(ln)
            # 2026-12-21: every hit is reported. Until now a line was dropped when it happened to contain the word
            # "SECRET" anywhere or the text "pat = re.compile" - a real password written next to such a comment passed
            # the scan. The two files that spell out patterns (this one and tests/test_r1sh_dry.py) are not scanned at
            # all, so the rule protected nothing and only left a hole.
            if names:
                hits.append(f"{os.path.relpath(p, ROOT)}:{i}: [{','.join(names)}] {ln.strip()[:100]}")
    for h in hits:
        print("SECRET / SITE PATH", h)
    ok = not missing and not unexpected and not hits
    print("layout:", "OK" if not (missing or unexpected) else
          f"{len(missing)} missing, {len(unexpected)} unexpected", "| secrets scan:", "OK" if not hits else f"{len(hits)} hits")
    return ok


def main():
    ok = layout()
    if "--layout" in sys.argv:
        sys.exit(0 if ok else 1)
    tests = sorted(f for f in os.listdir(os.path.join(ROOT, "tests")) if f.startswith("test_") and f.endswith(".py"))
    if "--all" not in sys.argv:
        tests = [t for t in tests if t != "test_chain_equivalence.py"]
    # running the offline checks must not leave anything in the package: the test modules import r1d_plates and each
    # other, which would write __pycache__ into src/ and tests/ and make the next layout / audit "clean" check fail
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    r = subprocess.run([sys.executable, "-B", os.path.join(ROOT, "tests", "run_all.py")]
                       + [os.path.join(ROOT, "tests", t) for t in tests], env=env)
    sys.exit(0 if (ok and r.returncode == 0) else 1)


if __name__ == "__main__":
    main()
