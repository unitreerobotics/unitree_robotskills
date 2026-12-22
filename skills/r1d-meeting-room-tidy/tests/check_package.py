"""check_package.py - offline self-check of this skill package (no robot, no network, no camera).

    python tests/check_package.py              everything below (about a minute)
    python tests/check_package.py --layout     layout + secrets scan only
    python tests/check_package.py --quick      skip the dry walk-throughs and the route planning

What it checks
  layout      every file of the package is listed in REQUIRED or OPTIONAL and is there; nothing unlisted; no .env, no
              site under config/, no .ruff_cache, no .lock file (runtime directories are ignored)
  secrets     every text file of the package: no private address, MAC, robot serial, robot home, laptop path or password
  frontmatter SKILL.md / SKILL.zh.md follow the Agent Skills specification (an unknown key is a failure)
  manual      the verb tables in docs/operation_manual*.md are the docstrings of src/mr.py and src/mrdoor.py
  links       every package path named in the documents exists
  syntax      every Python file compiles (in memory); every shell script parses
  arity       no call of a module-level function of this package passes more positional arguments than it takes
              (ruff does not see this: `python tests/check_package.py --arity [DIR]` checks DIR alone)
  imports     the robot-side modules import; the controller client, the head camera, the snapshot helpers and the lidar
              recorder are the offline stand-ins; the controller, launcher and temperature reader are only parsed
  site        no site is shipped with the package: skipped (build your own with room new + survey)
  dry         the verbs that need no map walk through against the captured set tests/cap0 (real planning, nothing sent):
              one result line each, the expected one, no traceback, exit code 0 / 1, and no socket - the launcher blocks
              every socket call, and a dry run writes no file of the site
  routes      no map is shipped with the package: skipped (cannot plan without a site)
  quoting     the three places that write a robot-side setting into a shell command (r1_quote in _nx_common.sh,
              _q in mrf.py, nq in start_controller.sh) quote it the same way: a leading "~/" stays expandable,
              and nothing else the shell could expand ($VAR, `cmd`, ;, spaces) is expanded; and the COMPLETE header
              each of the three generates keeps every setting when a shell evaluates it; and the robot-side picture
              listing of the fast path (mrf.py) lists a directory whose name has a blank
  watcher     scripts/watch_job.sh reads a result line and says what it says
Exit code 0 = everything that could run passed. Passing this does not replace a run on the real robot.
"""
import ast
import atexit
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "src")
REQUIRED = [
    "SKILL.md", "SKILL.zh.md", "README.md", "README.zh.md", "safety.md", "safety.zh.md",
    "docs/operation_manual.md", "docs/operation_manual.zh.md", "docs/validation.md", "docs/validation.zh.md",
    "docs/architecture.md", "docs/architecture.zh.md",
    "references/base_rules.md", "references/base_rules.zh.md", "references/patrol.md", "references/patrol.zh.md",
    "references/subagent_rules.md", "references/subagent_rules.zh.md", "references/mapping.md", "references/mapping.zh.md",
    "references/whole_run.md", "references/whole_run.zh.md", "references/side_grasp.md", "references/side_grasp.zh.md",
    "references/job_template.md", "references/job_template.zh.md",
    "references/jobs/bottle.md", "references/jobs/brochure.md", "references/jobs/door_close.md", "references/jobs/door_open.md",
    "references/jobs/light.md", "references/jobs/pen.md", "references/jobs/remote.md", "references/jobs/water.md",
    "references/briefs/bottle.md", "references/briefs/brochure.md", "references/briefs/door_close.md", "references/briefs/door_open.md",
    "references/briefs/light.md", "references/briefs/pen.md", "references/briefs/remote.md", "references/briefs/water.md",
    "scripts/mr.sh", "scripts/_nx_common.sh", "scripts/nxs.sh", "scripts/nx.py", "scripts/nx_get.py", "scripts/nx_put.py",
    "scripts/deploy.sh", "scripts/room.sh", "scripts/start_controller.sh", "scripts/mrd.py", "scripts/mrd_start.sh",
    "scripts/mrf.py", "scripts/mrf_start.sh", "scripts/watch_job.sh",
    "src/mr.py", "src/mrdoor.py", "src/mrlib.py", "src/mrarm.py", "src/mrsee.py", "src/mrmap.py", "src/mrnav.py", "src/reach.py",
    "src/mrcharge.py", "src/ev.py",
    "src/r1c.py", "src/d4run.py", "src/r1ctl_ff.py", "src/armff.py", "src/sc.py", "src/r1model.py", "src/cams.py", "src/kin.py",
    "src/lidar_reg.py", "src/livox_cap.py", "src/temps.py", "src/model.json", "src/r1d.urdf",
    "src/models/r1d_calibrated.urdf",
    "tests/cap0/state.json", "tests/cap0/head_left.png", "tests/cap0/head_right.png", "tests/dry.sh",
    "tests/offline/run.py", "tests/offline/r1c.py", "tests/offline/cams.py", "tests/offline/ev.py", "tests/offline/sc.py",
    "tests/offline/livox_cap.py", "tests/run_all.py",
    ".env.example", ".gitignore", "requirements.txt", "ruff.toml",
]
# Files that are part of the package but that nothing needs in order to run it: pictures, the notices, the inventory,
# the Chinese twins of the briefs and job pages, the checker itself. They are listed, not derived: a file that is in
# neither list is a failure, so a stray file (a snapshot of another build, a scratch script) cannot slip in unnoticed.
OPTIONAL = [
    "THIRD_PARTY_NOTICES.md", "THIRD_PARTY_NOTICES.zh.md",
    "assets/1124_water_placed_by_operator.jpg", "assets/1124_water_placed_by_robot.jpg", "assets/1127_door_try4_shut.jpg",
    "config/.gitkeep",
    "docs/script_inventory.md", "docs/script_inventory.zh.md",
    "references/briefs/bottle.zh.md", "references/briefs/brochure.zh.md", "references/briefs/door_close.zh.md",
    "references/briefs/door_open.zh.md", "references/briefs/light.zh.md", "references/briefs/pen.zh.md",
    "references/briefs/remote.zh.md", "references/briefs/water.zh.md",
    "references/jobs/bottle.zh.md", "references/jobs/brochure.zh.md", "references/jobs/door_close.zh.md",
    "references/jobs/door_open.zh.md", "references/jobs/light.zh.md", "references/jobs/pen.zh.md",
    "references/jobs/remote.zh.md", "references/jobs/water.zh.md",
    "tests/check_package.py",
]
# Runtime artefacts: written by a run of the package (mr.sh on the laptop, a dry walk-through, ruff), never by a
# checkout. The file walk of layout() / the secrets scan passes over them; they are not files of the package.
ARTEFACT_DIRS = ("__pycache__", ".ruff_cache", "tests/.home", "tests/_out", "plans_out", "peek", "runs", "pics")
ARTEFACT_GLOBS = ("*.pyc", "*.tgz", "cmd_seen_*", "cmd_busy_*", ".deploy_*.tgz", "tests/.lock")     # tests/.lock: the lock this run holds itself


def package_files():
    """every file of the package (paths relative to ROOT, forward slashes) that is not a runtime artefact"""
    import fnmatch
    out = []
    for dp, dn, fs in os.walk(ROOT):
        rel = os.path.relpath(dp, ROOT).replace(os.sep, "/")
        dn[:] = [d for d in dn if d not in ARTEFACT_DIRS and not (rel == "tests" and d == ".home")]
        for f in fs:
            r = f if rel == "." else rel + "/" + f
            if any(fnmatch.fnmatch(f, g) or fnmatch.fnmatch(r, g) for g in ARTEFACT_GLOBS) or f == ".env":
                continue
            out.append(r)
    return sorted(out)


def leftovers():
    """runtime artefacts that must not be there when a run ends: a .ruff_cache or a .lock file is made by nothing in a
    clean checkout, so one that is still there means the tree is dirty. Reported, never deleted. The lock file this
    run holds itself (tests/.lock, taken by _take_lock() and removed again at the end of main()) is not a leftover."""
    bad = []
    mine = os.path.join(ROOT, "tests", ".lock") if _LOCK is not None else None
    for dp, dn, fs in os.walk(ROOT):
        for d in dn:
            if d == ".ruff_cache":
                bad.append(os.path.relpath(os.path.join(dp, d), ROOT).replace(os.sep, "/") + "/")
        for f in fs:
            if f.endswith(".lock") and os.path.join(dp, f) != mine:
                bad.append(os.path.relpath(os.path.join(dp, f), ROOT).replace(os.sep, "/"))
    check("layout: no .ruff_cache and no .lock left in the package", not bad, "found: " + ", ".join(bad))


# What must never be written down in a file of this package. Kept as one list of (name, regex) so that the same rules
# can be copied into a checker outside the package (the review folder's `audit.py`). 2026-12-18: widened - the old
# list named one robot's address prefix, one MAC prefix and the digits of one historical password; the rules are now
# the general ones. Any example in the package uses a synthetic value (192.0.2.x / <NX_IP> / <aa:bb:cc:dd:ee:ff>).
SECRET_RULES = [
    # a private address of a real network: 10/8, 172.16/12, 192.168/16. Loopback and the three documentation ranges
    # (192.0.2.0/24, 198.51.100.0/24, 203.0.113.0/24) are allowed: they cannot be anybody's machine.
    ("private address", re.compile(r"(?<![\w.])(?:10|192\.168|172\.(?:1[6-9]|2\d|3[01]))(?:\.\d{1,3}){2,3}(?![\w.])")),
    # a MAC address written out; the package's placeholder is the literal text <aa:bb:cc:dd:ee:ff>, so that one string
    # is skipped and every other address is matched (2026-12-21: the old form exempted ANY address between angle
    # brackets - `<02:00:00:00:00:02>` was let through)
    ("MAC address", re.compile(r"(?<![<\w:-])(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}(?![>\w:-])|"
                               r"<(?!(?:aa:bb:cc:dd:ee:ff)>)[0-9a-fA-F]{2}(?::[0-9a-fA-F]{2}){5}>")),
    ("robot serial", re.compile(r"R1_\d{5}")),
    ("robot home", re.compile(r"/home/unitree|~/\.codex")),
    # a Windows path (C:\... or C:/...) and the WSL spelling of the laptop's drive. After a BACKSLASH the next character
    # must not be an escape letter or a dot, so that `print("... in W:\n", x)` and a comment that says `C:\...` are not
    # taken for a path (2026-12-18, Main: both tripped the first form of this rule in the package itself). After a
    # FORWARD slash there is no escape: `D:/robot/logs` is a path (2026-12-21: the old form applied the escape rule to
    # both separators, so every path whose first directory letter was in nrtbfva0 was let through).
    ("laptop path", re.compile(r"(?<![A-Za-z0-9])[A-Za-z]:(?:[\\/](?![nrtbfva0\\.\"'])[A-Za-z0-9_~\-]|/(?![/.\"'])[A-Za-z0-9_~\-])"
                               r"|(?<![A-Za-z0-9])[A-Za-z]:\\[A-Za-z0-9_~\-]+\\[A-Za-z0-9_~\-]"      # 2026-12-22: two components after a backslash
                               r"|/mnt/[a-z]/|(?<![A-Za-z0-9_./-])/[a-z]/[A-Za-z0-9_~\-]")),   # 2026-12-22: any drive mount, any single-letter directory
    # a password written as a literal: PASSWORD=..., passwd: "..." (a placeholder <...>, an empty value, $VAR or
    # os.environ are not literals)
    ("password literal", re.compile(r"(?:R1_SSH_PW|password|passwd) *[:=] *[\"']?(?![-<{}$])(?!os\.environ)[^\s\"'#<>{}$]{3,}")),
    # the login as the default of the variable (R1_SSH_PW="${R1_SSH_PW:-...}"); an empty default is fine
    ("password default", re.compile(r"R1_SSH_PW *= *\"?\$\{R1_SSH_PW:?-(?![<{}$\s}])[^}]*\}")),
    # a short numeric literal quoted, used as the value or the default of a variable that is named like a credential
    # (2026-12-18: this replaces the pattern that hard-coded the digits of one historical password)
    ("numeric credential", re.compile(r"(?i)(?:pass(?:word|wd)?|pw|secret|token|login)[A-Za-z0-9_]*\s*[:=]\s*[\"']\d{2,8}[\"']"
                                      r"|\$\{[A-Za-z_]*(?:PW|PASSWORD|PASSWD)[A-Za-z_]*:-[\"']?\d{2,8}[\"']?\}")),
]
# Files the secrets scan does not read, and why:
#   binary pictures / captures (SKIP_EXT) - an image may show an address or a login on a screen, text rules cannot see it
#   tests/check_package.py - this file, which spells out the patterns it looks for
SKIP_EXT = (".npz", ".png", ".jpg", ".jpeg", ".mp4", ".webp", ".pyc", ".tgz", ".gz", ".zip", ".pdf")
DRY_VERBS = [["status"], ["site"], ["view", "0.5", "0"], ["inspect"], ["todo"], ["search"], ["approach"], ["goto"],
             ["back"], ["press"], ["check", "left"], ["align", "pp"], ["stow", "right"], ["stand", "1"], ["charge"],
             ["scan"], ["down"], ["start"], ["front"], ["mark"], ["nogo"],
             ["floor"], ["point", "640", "360"], ["drive", "0.1"], ["turn", "10"], ["home"], ["park"], ["stops"], ["go", "s1_r"],
             ["door", "cpull"], ["help"],
             # 2026-12-18: the two verbs that go round the lidar stand-in: they must end in a clean FAILED line
             ["wall", "0", "1"], ["door", "look"],
             # 2026-12-21: the 17 verbs mr.sh can send that were never walked through - the manipulation ones (pick, drop,
             # place, into, gather, grip, handover) are the largest code in src/. Each is called without arguments, so
             # what is checked is that it refuses cleanly (one FAILED line, exit 1, no traceback, no socket) instead of
             # crashing; measured in the order of this list, after the commands above.
             ["patrol"], ["shift"], ["around"], ["bin"], ["pick"], ["drop"], ["place"], ["into"], ["survey"], ["squeeze"],
             ["here"], ["hover"], ["thing"], ["near"], ["grip"], ["gather"], ["handover"]]
# verbs that must REFUSE (not crash) against the captured set: no map, no measured point, nothing in a hand, no usage word
DRY_EXPECT = {"stops": "FAILED", "go": "FAILED",         # no map in the captured set: these must refuse, not crash
              "approach": "FAILED", "goto": "FAILED", "back": "FAILED", "press": "FAILED",     # nothing measured / no station yet
              "check": "FAILED", "stow": "FAILED",         # the hands hold nothing
              "align": "FAILED", "stand": "FAILED",        # no points / no table edge in the last scan
              "charge": "FAILED",                          # no sub-verb: the usage line
              "door": "FAILED",                            # no hand holds the lever: door cpre / cgrip were not run
              "wall": "FAILED",                            # the wall is measured with the lidar: no lidar in a dry run
              # 2026-12-18: a dry run must not write a file of the site either, so the two verbs that keep a scan refuse
              "scan": "FAILED", "search": "FAILED",
              # 2026-12-21: the verbs added above, each called without arguments
              "patrol": "FAILED", "survey": "FAILED", "here": "FAILED",      # their first step would write a file of the site
              "shift": "FAILED", "around": "FAILED", "bin": "FAILED", "pick": "FAILED", "place": "FAILED",   # no usage line for a
              "into": "FAILED", "squeeze": "FAILED", "thing": "FAILED",                                       # missing argument: the
              "drop": "FAILED", "hover": "FAILED", "near": "FAILED", "grip": "FAILED", "gather": "FAILED",    # dispatcher's TypeError
              "handover": "FAILED"}                                                                            # line / the usage line /
                                                                                                              # nothing in a hand
# the exit code of a walk-through that ends in a result line: src/mrlib.py run() returns 0 for DONE and 1 for FAILED
# (read there, not assumed: a refusal is a normal end, not a crash, and the launcher documents 0 / 1)
DRY_RC = {"DONE": 0, "FAILED": 1}
# every expected refusal must SAY why, in words that belong to the verb: one of these must be in its FAILED line
DRY_REASON = {"stops": ("no map",), "go": ("no map",), "approach": ("no table", "search first"),
              "goto": ("no point",), "back": ("no patrol station",), "press": ("no point",),
              "check": ("holds nothing",), "stow": ("need the remote", "holds nothing"),
              "align": ("needs two points", "no points"), "stand": ("no table edge",),
              "charge": ("charge over",), "door": ("no hand holds", "no lidar", "offline run"),
              "wall": ("no lidar", "offline run"), "scan": ("dry run",), "search": ("dry run",),
              # 2026-12-21: the words of the lines measured on 2026-12-21. A verb that gains a usage line for a missing
              # argument must be added here with its new words (the TypeError ones say so today).
              "patrol": ("dry run",), "survey": ("dry run",), "here": ("dry run",),
              "shift": ("positional argument",), "around": ("positional argument",), "bin": ("positional argument",),
              "pick": ("positional argument",), "place": ("positional argument",), "into": ("positional argument",),
              "squeeze": ("positional argument",), "thing": ("positional argument",),
              "drop": ("neither hand",), "handover": ("does not hold a bottle",),
              "hover": ("hover p",), "gather": ("gather pp",),
              "near": ("no table edge",), "grip": ("released",)}
ALLOWED_FM_KEYS = {"name", "description", "license", "compatibility", "metadata", "allowed-tools"}

fails = []
_LOCK = None          # the open lock file of this run (tests/.lock), set by _take_lock()


def _take_lock():
    """One run of these checks at a time on this package: the dry walk-throughs share one tests/.home, and two copies
    delete each other's directory, so the dry verbs fail with FileNotFoundError. The lock is an OS file lock on
    tests/.lock: it is released when the process ends, also when it is killed, so nothing can be left behind that
    blocks the next run (the file itself is deleted at the end of main(), and a file that is still there is harmless:
    the next run simply locks it again). The file sits in the package (not in a temp directory) so that one package
    directory seen under two path spellings (Windows and WSL) is one and the same lock."""
    global _LOCK
    if _LOCK is not None:                 # dry_env() is called by several checks: take the lock once per run
        return
    fh = open(os.path.join(ROOT, "tests", ".lock"), "a+b")
    try:
        if os.name == "nt":
            import msvcrt
            fh.seek(0, os.SEEK_END)
            if fh.tell() == 0:            # locking needs a byte to lock
                fh.write(b"0"); fh.flush()
            fh.seek(0)
            msvcrt.locking(fh.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        fh.close()
        sys.exit("another copy of these checks is running on this package (it holds the lock file tests/.lock) - wait for it to end, or stop it")
    _LOCK = fh
    atexit.register(_unlock)


def _unlock():
    if _LOCK is not None:
        try:
            _LOCK.close()                 # closing the file releases the lock
        except OSError:
            pass


def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name + ((" - " + detail) if detail and not ok else ""))
    if not ok:
        fails.append(name)


def skip(msg):
    """a check that cannot run here: printed, never counted (exit code stays 0)"""
    print("SKIP " + msg)


def secret_rules_self_test():
    """the rules are tried on lines that must match and lines that must not, so that a rule cannot silently start
    failing the package (2026-12-18: the first form of the laptop-path rule matched `W:\\n` in a print of src/kin.py and
    `C:\\...` in a comment of tests/dry.sh) nor silently stop catching what it is for. The values are synthetic."""
    cases = {
        "private address": (True, ["NX at 10.25.3.4", "host = 192.168.0.232", "172.16.5.1", "172.31.0.1"],
                            False, ["http://127.0.0.1:8099/events", "192.0.2.10", "198.51.100.7", "203.0.113.9", "port 8099", "v1.10.2"]),
        "MAC address": (True, ["02:00:00:00:00:01", "MAC AA:BB:CC:DD:EE:FF", "x <02:00:00:00:00:02> y"],   # 2026-12-21: between angle brackets too
                        False, ["R1_NX_MAC='<aa:bb:cc:dd:ee:ff>'", "aa:bb:cc:dd:ee", "12:34:56"]),
        "robot serial": (True, ["robot R1_01234"], False, ["R1_D", "R1_0117"]),
        "robot home": (True, ["cd /home/unitree/r1ctl"], False, ["/home/user/x", "~/r1ctl"]),
        "laptop path": (True, ["C:/robot/logs", "C:\\work\\logs", "C:\\robot\\logs", "D:\\x", "/mnt/c/robot", "/mnt/d/work",
                               "/c/robot/logs", "/d/work", "D:/robot/logs", "C:/Users/example"],   # 2026-12-21: a forward slash is never an escape; 2026-12-22: any drive mount / single-letter directory
                        False, ['print("left INIT dex in W:\\n", np.round(M.dex("left", q), 4))',      # src/kin.py
                                "pwd | tr '\\\\' /)     # forward slashes: this shell prints C:\\... paths",  # tests/dry.sh
                                "http://127.0.0.1:8099", "a:b/c", "12:30/45", "<C:>", "http://127.0.0.1:8099/x", "s3://b/k"]),
        "password literal": (True, ['R1_SSH_PW="s3cr3t"', "passwd: hunter2"],
                             False, ["R1_SSH_PW='<NX_PASSWORD>'", 'R1_SSH_PW="${R1_SSH_PW:-}"', "password = os.environ.get('PW')"]),
        "password default": (True, ['R1_SSH_PW="${R1_SSH_PW:-s3cr3t}"'], False, ['R1_SSH_PW="${R1_SSH_PW:-}"', 'R1_SSH_PW="${R1_SSH_PW}"']),
        "numeric credential": (True, ['PASSWORD="847261"', 'export PW="${PW:-847261}"'],
                               False, ["token = 'abc123'", "login = 'root'", "timeout = '300'"]),
    }
    bad = []
    for name, rx in SECRET_RULES:
        if name not in cases:
            bad.append(name + ": no case"); continue
        yes, hit, no, miss = cases[name]
        for l in hit:
            if not rx.search(l):
                bad.append("%s must match %r" % (name, l))
        for l in miss:
            if rx.search(l):
                bad.append("%s must NOT match %r" % (name, l))
    check("secrets: the %d rules match what they are for and not the package's own lines (%d cases)"
          % (len(SECRET_RULES), sum(len(c[1]) + len(c[3]) for c in cases.values())), not bad, "; ".join(bad[:4]))


def layout():
    """every file of the package is listed in REQUIRED or in OPTIONAL, every REQUIRED file is there, and nothing that
    must not be shipped is: no .env, no site under config/, no .ruff_cache, no .lock file"""
    missing = [f for f in REQUIRED if not os.path.exists(os.path.join(ROOT, f))]
    check("layout: %d required files" % len(REQUIRED), not missing, "missing: " + ", ".join(missing))
    have = package_files()
    known = set(REQUIRED) | set(OPTIONAL)
    unlisted = [f for f in have if f not in known]
    gone = [f for f in known if f not in have]
    check("layout: %d files in the package, %d required + %d optional, nothing unlisted" % (len(have), len(REQUIRED), len(OPTIONAL)),
          not unlisted and not gone, "unlisted: " + ", ".join(unlisted[:12]) + (" | listed but not there: " + ", ".join(gone[:12]) if gone else ""))
    # runtime directories and build output (runs/ peek/ pics/ tests/.home __pycache__ *.pyc .ruff_cache .deploy_*.tgz,
    # cmd_seen_* / cmd_busy_*) are listed in .gitignore: they are created by every mr.sh call and are not shipped by a
    # checkout, so they do not fail this check. A .env does: it holds the NX login.
    envs = [os.path.relpath(os.path.join(dp, f), ROOT) for dp, dn, fs in os.walk(ROOT) for f in fs if f == ".env"]
    check("layout: no .env (the NX login must not be shipped)", not envs, "found: " + ", ".join(envs))
    cfg = os.path.join(ROOT, "config")
    sites = sorted(e.name for e in os.scandir(cfg) if e.is_dir() and not e.name.startswith(".")
                   and (os.path.exists(os.path.join(e.path, "map.npz")) or os.path.exists(os.path.join(e.path, "state.json")))) \
        if os.path.isdir(cfg) else []
    check("layout: config/ holds no site (real site data must not be shipped)", not sites, "found: " + ", ".join(sites))
    leftovers()
    hits, n = [], 0
    for f in have:                                   # every text file of the package, not only a few directories
        p = os.path.join(ROOT, f)
        if f.endswith(SKIP_EXT) or os.path.basename(f) == "check_package.py":      # the checker names the patterns it looks for
            continue
        n += 1
        for i, line in enumerate(open(p, encoding="utf-8", errors="replace"), 1):
            for name, rx in SECRET_RULES:
                if rx.search(line):
                    hits.append("%s:%d [%s]: %s" % (f, i, name, line.strip()[:100]))
    check("secrets: no private addresses, MACs, serial number, robot home, laptop paths or passwords in %d text files" % n,
          not hits, " | ".join(hits[:6]))
    secret_rules_self_test()
    ex = open(os.path.join(ROOT, ".env.example"), encoding="utf-8").read() if os.path.exists(os.path.join(ROOT, ".env.example")) else ""
    # 2026-12-21: the placeholder must be the VALUE of the assignment, not a substring somewhere in the file (a comment
    # holding <NX_IP> next to R1_NX_HOST=10.0.0.5 used to pass)
    vals = dict(re.findall(r"^\s*(R1_NX_HOST|R1_SSH_PW|R1_NX_MAC)\s*=\s*(.*?)\s*(?:#.*)?$", ex, re.M))
    vals = {k: v.strip("\"'") for k, v in vals.items()}      # .env.example quotes its placeholders
    check("secrets: .env.example holds placeholders only",
          vals.get("R1_NX_HOST") == "<NX_IP>" and vals.get("R1_SSH_PW") == "<NX_PASSWORD>"
          and vals.get("R1_NX_MAC") == "<aa:bb:cc:dd:ee:ff>", "values: %r" % vals)


def syntax():
    """every Python file compiles (in memory: nothing is written to a temp directory), every shell script parses"""
    bad = []
    n = 0
    for base in ("src", "scripts", "tests"):
        for dp, dn, fs in os.walk(os.path.join(ROOT, base)):
            dn[:] = [d for d in dn if d not in ("__pycache__", ".home", "cap0")]
            for f in fs:
                p = os.path.join(dp, f)
                if f.endswith(".py"):
                    n += 1
                    try:
                        compile(open(p, encoding="utf-8").read(), p, "exec")
                    except Exception as e:  # noqa: BLE001
                        bad.append("%s (%s)" % (os.path.relpath(p, ROOT), str(e)[:80]))
                elif f.endswith(".sh"):
                    n += 1
                    r = subprocess.run(["bash", "-n", p], capture_output=True, text=True)
                    if r.returncode != 0:
                        bad.append("%s (%s)" % (os.path.relpath(p, ROOT), r.stderr.strip()[:80]))
    check("syntax: %d files compile / parse" % n, not bad, "; ".join(bad))


def dry_env():
    import shutil
    _take_lock()
    shutil.rmtree(os.path.join(ROOT, "tests", ".home"), ignore_errors=True)      # every check starts from the captured state
    env = dict(os.environ)
    env.update(HOME=os.path.join(ROOT, "tests", ".home"), MR_CAP=os.path.join(ROOT, "tests", "cap0"), MR_DRY="1",
               PYTHONDONTWRITEBYTECODE="1")
    # 2026-12-21: every robot-side setting src/ reads is dropped, as in tests/dry.sh - only R1D_MR_HOME used to be
    # removed, so a caller that had exported R1D_MODEL / R1D_URDF / R1D_SELF_DATA / R1D_FLOOR_CACHE / R1CTL_REST_FILE /
    # R1D_POV_URL ... made the dry walk-through read files outside the captured set. R1D_MR_HOME is then SET to the
    # sandbox: src/mrlib.py otherwise falls back to `~/mr`, and a native Windows Python takes `~` from USERPROFILE
    # rather than HOME, so the files would land in the user's real profile.
    for v in ("R1D_MR_HOME", "R1D_CTL_HOME", "R1D_SELF_DATA", "R1D_FLOOR_CACHE", "R1CTL_REST_FILE", "R1D_MODEL", "R1D_URDF",
              "R1D_POV_URL", "R1D_POV_EVENTS", "R1CTL_IFACE", "R1CTL_PORT", "R1_NX_ENV_SH"):
        env.pop(v, None)
    env["R1D_MR_HOME"] = os.path.join(env["HOME"], "mr")
    os.makedirs(os.path.join(env["HOME"], "mr", "data"), exist_ok=True)
    os.makedirs(os.path.join(env["HOME"], "mr", "peek"), exist_ok=True)
    return env


def imports():
    """what really gets imported, what is a stand-in and what is only parsed. First run: the robot-side modules that
    need no vendor library are imported for real (mrlib, mrarm, mrsee, mrmap, mrnav, mrdoor, mrcharge, ev, r1model,
    kin, lidar_reg), while cams, r1c, sc and livox_cap come from tests/offline (the head camera, the controller client,
    the snapshot helpers and the lidar recorder are stand-ins there, as in a dry run). Second run: the controller
    (r1ctl_ff.py, armff.py), the launcher (d4run.py) and the temperature reader (temps.py) need the vendor DDS stack,
    so they are only parsed."""
    env = dry_env()
    real = ('mrlib', 'mrarm', 'mrsee', 'mrmap', 'mrnav', 'mrdoor', 'mrcharge', 'ev', 'r1model', 'kin', 'lidar_reg')
    standins = ('cams', 'r1c', 'sc', 'livox_cap')
    code = ("import sys, importlib\n"
            "sys.path.insert(0, %r)\n"
            "import ev\n"                                   # the real src/ev.py first, while src/ is the only entry on the path
            "assert ev.__file__.startswith(%r), ev.__file__\n"
            "sys.path.insert(0, %r)\n"                      # from here on the stand-ins (cams, r1c, sc, livox_cap) are in front of src/
            "import cams, r1c, sc, livox_cap\n"
            "for m in %r:\n"
            "    importlib.import_module(m)\n"
            "print('imports ok')\n" % (SRC, SRC, os.path.join(ROOT, "tests", "offline"), real + standins))
    r = subprocess.run([sys.executable, "-I", "-B", "-c", code], capture_output=True, text=True, env=env)
    check("imports: %d robot-side modules import for real; %d are the offline stand-ins (cams, r1c, sc, livox_cap)" % (len(real), len(standins)),
          r.returncode == 0 and "imports ok" in r.stdout, ((r.stdout + r.stderr).strip().splitlines() or ["no output"])[-1][:160])
    parsed = ('r1ctl_ff.py', 'armff.py', 'd4run.py', 'temps.py')
    code = "import ast, sys\nfor f in %r:\n    ast.parse(open(%r + '/' + f, encoding='utf-8').read())\nprint('ok')\n" % (parsed, SRC)
    r = subprocess.run([sys.executable, "-I", "-B", "-c", code], capture_output=True, text=True, env=env)
    check("imports: controller, launcher and temperature reader are only parsed, not imported (they need the vendor DDS stack to run)",
          r.returncode == 0)


def frontmatter():
    """SKILL.md / SKILL.zh.md: name = directory name, description and compatibility within the limits, no other keys"""
    import re
    bad = []
    for f in ("SKILL.md", "SKILL.zh.md"):
        p = os.path.join(ROOT, f)
        if not os.path.exists(p):
            bad.append(f + " missing"); continue
        s = open(p, encoding="utf-8").read()
        if not s.startswith("---\n") or "\n---\n" not in s[4:]:
            bad.append(f + ": no frontmatter"); continue
        fm = s[4:s.index("\n---\n", 4)]
        keys, cur = {}, None
        for ln in fm.split("\n"):
            m = re.match(r"^([a-z-]+): *(.*)$", ln)
            # a key that does not match the pattern above (my_key2:, Name:, ...) must not be folded into the value before it
            if not m and ln.strip() and not ln.startswith((" ", "\t", "#")) and re.match(r"^[A-Za-z0-9_.-]+:", ln):
                bad.append("%s: unknown field %r" % (f, ln.split(":", 1)[0]))
                cur = None
                continue
            if m:
                cur = m.group(1); keys[cur] = [m.group(2)] if m.group(2) else []
            elif cur is not None and ln.strip():
                keys[cur].append(ln.strip())
        vals = {k: " ".join(v).strip() for k, v in keys.items()}
        if vals.get("name") != os.path.basename(ROOT):
            bad.append("%s: name %r != directory %r" % (f, vals.get("name"), os.path.basename(ROOT)))
        if not re.fullmatch(r"[a-z0-9]+(-[a-z0-9]+)*", vals.get("name") or ""):
            bad.append(f + ": name is not lowercase letters, digits and single hyphens")
        if not 1 <= len(vals.get("description", "")) <= 1024:
            bad.append("%s: description is %d characters (1..1024)" % (f, len(vals.get("description", ""))))
        if "compatibility" in vals and not 1 <= len(vals["compatibility"]) <= 500:
            bad.append("%s: compatibility is %d characters (1..500)" % (f, len(vals["compatibility"])))
        extra = sorted(set(vals) - ALLOWED_FM_KEYS)
        if extra:
            bad.append("%s: fields not in the specification: %s" % (f, ", ".join(extra)))
        if "metadata" in vals and not all(re.match(r"^[A-Za-z0-9_.-]+: *\S", l) for l in keys.get("metadata", []) if l.strip()):
            bad.append(f + ": metadata must be a map of string keys to string values")
    check("frontmatter: SKILL.md and SKILL.zh.md follow the Agent Skills specification", not bad, "; ".join(bad))


def _py_files(base):
    for dp, dn, fs in os.walk(base):
        dn[:] = [d for d in dn if d not in ("__pycache__", ".home", "cap0")]
        for f in sorted(fs):
            if f.endswith(".py"):
                yield os.path.join(dp, f)


def arity(root=ROOT):
    """no call of a module-level function of this package passes more positional arguments than the function takes.
    ruff does not see this (it was a real failure: `door cpull` raised TypeError at run time, not at import).
    Only names that are not bound to anything else in the same file are resolved, so nothing is reported by guess."""
    mods, trees = {}, {}
    for sub in ("src", "scripts"):
        for p in _py_files(os.path.join(root, sub)):
            try:
                t = ast.parse(open(p, encoding="utf-8").read())
            except (SyntaxError, OSError):
                continue
            key = os.path.relpath(p, root).replace(os.sep, "/")
            trees[key] = t
            mods[key] = {n.name: (None if n.args.vararg else len(n.args.posonlyargs) + len(n.args.args))
                         for n in t.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}

    def mod_of(name):
        return next((k for k in mods if k.endswith("/%s.py" % name)), None)

    bad, resolved = [], 0
    for key, t in trees.items():
        names, funcs, bound = set(), {}, set()        # module names; from-imported functions; names bound to other things
        for n in ast.walk(t):
            if isinstance(n, ast.Import):
                for a in n.names:
                    if mod_of(a.name.split(".")[0]):
                        names.add(a.asname or a.name.split(".")[0])
            elif isinstance(n, ast.ImportFrom) and n.module and not n.level and mod_of(n.module.split(".")[0]):
                for a in n.names:
                    funcs[a.asname or a.name] = (n.module.split(".")[0], a.name)
            elif isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store):
                bound.add(n.id)
            elif isinstance(n, ast.arg):
                bound.add(n.arg)
        for n in ast.walk(t):
            if not isinstance(n, ast.Call) or any(isinstance(a, ast.Starred) for a in n.args):
                continue
            f = n.func
            if isinstance(f, ast.Name):
                if f.id in bound:
                    continue
                if f.id in funcs:
                    k, nm = mod_of(funcs[f.id][0]), funcs[f.id][1]
                else:
                    k, nm = key, f.id
            elif isinstance(f, ast.Attribute) and isinstance(f.value, ast.Name) and f.value.id in names and f.value.id not in bound:
                k, nm = mod_of(f.value.id), f.attr
            else:
                continue
            most = mods.get(k, {}).get(nm)
            if most is None:
                continue
            resolved += 1                  # a call whose function definition was found in this package
            if len(n.args) > most:
                bad.append("%s:%d: %s() takes at most %d positional argument%s but %d were given" % (
                    key, n.lineno, nm, most, "" if most == 1 else "s", len(n.args)))
    # Both numbers are printed: the first is how many module-level functions were found, the second how many calls were
    # actually checked against one of them (the rest are calls of other things and are not looked at).
    check("arity: %d module-level function definitions, %d calls resolved against them, none passes too many positional arguments"
          % (sum(len(v) for v in mods.values()), resolved), not bad, "; ".join(bad[:8]))


TICK = re.compile(r"`((?:references|docs|scripts|src|tests|config|assets)/[^`\s]*)`")
MDLINK = re.compile(r"\]\(([^)\s]+)\)")


def manual():
    bad = []
    for mod, k in (("src/mr.py", 0), ("src/mrdoor.py", 1)):
        doc = (ast.get_docstring(ast.parse(open(os.path.join(ROOT, mod), encoding="utf-8").read())) or "").splitlines()
        for name in ("operation_manual.md", "operation_manual.zh.md"):
            lines = open(os.path.join(ROOT, "docs", name), encoding="utf-8").read().splitlines()
            fences = [i for i, l in enumerate(lines) if l.strip() == "```"]
            if len(fences) < 4 or lines[fences[2 * k] + 1:fences[2 * k + 1]] != doc:
                bad.append("%s vs %s" % (name, mod))
    check("manual: verb tables match src/mr.py and src/mrdoor.py docstrings", not bad, "; ".join(bad))


def links():
    """every backticked package path and every relative Markdown link in the documents points at a file that exists"""
    bad, n = [], 0
    for dp, dn, fs in os.walk(ROOT):
        dn[:] = [d for d in dn if d not in ("__pycache__", ".home", "cap0")]
        for f in sorted(fs):
            if not f.endswith(".md"):
                continue
            p = os.path.join(dp, f)
            for i, line in enumerate(open(p, encoding="utf-8", errors="replace"), 1):
                toks = [(t, ROOT) for t in TICK.findall(line)] + [(t, dp) for t in MDLINK.findall(line) if not re.match(r"^[a-z]+:|^#", t)]
                for t, base in toks:
                    t = t.split("#")[0].rstrip("/")
                    if not t or "<" in t or "*" in t or "…" in t or t.startswith("/"):
                        continue
                    full = os.path.normpath(os.path.join(base, t))
                    if os.path.commonpath([full, ROOT]) != ROOT:          # the repository README above the package
                        continue
                    n += 1
                    if not os.path.exists(full):
                        bad.append("%s:%d -> %s" % (os.path.relpath(p, ROOT), i, t))
    check("links: %d file references in the documents resolve" % n, not bad, "; ".join(bad[:8]))


def site():
    skip("site: no site shipped (build your own with room new + survey)")


def _no_socket_probe(env):
    """the launcher must make every way to a socket fail: a copy of tests/offline is run against a throwaway src/mr.py
    that tries socket.socket / create_connection / getaddrinfo, and all three must raise with `offline` in the message"""
    import shutil
    tmp = tempfile.mkdtemp(prefix="r1d_guard_")
    try:
        off = os.path.join(tmp, "tests", "offline")
        os.makedirs(off)
        os.makedirs(os.path.join(tmp, "src"))
        for f in os.listdir(os.path.join(ROOT, "tests", "offline")):
            if f.endswith(".py"):
                shutil.copy(os.path.join(ROOT, "tests", "offline", f), off)
        with open(os.path.join(tmp, "src", "mr.py"), "w", encoding="utf-8") as fh:
            # 2026-12-21: the launcher blocks four ways to a socket; the probe asks for all four, and each must answer
            # with the launcher's own message. Counting BLOCKED lines used to accept any RuntimeError (a guard that
            # raises for an unrelated reason printed three BLOCKED lines too). socket.socket stays a class (a module
            # that imports later can still subclass / isinstance it), so the probe also checks that.
            fh.write("import socket\n"
                     "print('CLASS', isinstance(socket.socket, type))\n"
                     "for n in ('socket', 'create_connection', 'getaddrinfo', 'gethostbyname'):\n"
                     "    try:\n"
                     "        getattr(socket, n)('127.0.0.1', 9)\n"
                     "        print('OPENED', n)\n"
                     "    except RuntimeError as e:\n"
                     "        print('BLOCKED', n, 'offline' in str(e), 'may not open a socket' in str(e))\n")
        r = subprocess.run([sys.executable, "-I", "-B", os.path.join(off, "run.py")], capture_output=True, text=True, env=env, timeout=120)
        out = r.stdout + r.stderr
        want = {"BLOCKED %s True True" % n for n in ("socket", "create_connection", "getaddrinfo", "gethostbyname")}
        ok = r.returncode == 0 and want <= set(out.splitlines()) and "OPENED" not in out and "CLASS True" in out
        return ok, out.strip().replace("\n", " / ")[:200]
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def dry():
    """every walk-through verb, run through tests/offline/run.py against tests/cap0. For each entry:
      - exactly ONE result line `^VERB (DONE|FAILED)`, and it is the expected one;
      - no `Traceback` anywhere in the output;
      - a refusal says why: one of DRY_REASON[verb] is in its result line;
      - the exit code is the real one of src/mrlib.py run(): 0 for DONE, 1 for FAILED (read there and measured here -
        a refusal that ends in a result line is a normal end, not a crash);
      - nothing tried to open a socket: the launcher's blocker message is not in the output"""
    import shutil
    env = dry_env()
    run = os.path.join(ROOT, "tests", "offline", "run.py")
    bad = []
    for argv in DRY_VERBS:
        r = subprocess.run([sys.executable, "-I", "-B", run] + argv, capture_output=True, text=True, env=env, timeout=300)
        out = r.stdout + r.stderr
        verb = argv[0].upper()
        lines = re.findall(r"^%s (DONE|FAILED)\b.*$" % verb, out, re.M)
        why = []
        if verb == "HELP":                      # prints the manual: no result line, exit code 0
            ok = "status" in out and "park" in out and r.returncode == 0
        else:
            want = DRY_EXPECT.get(argv[0], "DONE")
            ok = len(lines) == 1 and lines[0] == want
            if ok and want == "FAILED":
                # 2026-12-21: the reason must be in the FAILED result line itself. It used to be searched for anywhere
                # in the output, so a diagnostic that mentioned it while the FAILED line did not still passed.
                failed = [l for l in out.splitlines() if re.match(r"^%s FAILED\b" % verb, l)]
                why = [w for w in DRY_REASON.get(argv[0], ()) if any(w in l for l in failed)]
                ok = bool(why)
            if ok and r.returncode != DRY_RC[want]:
                ok = False
                why.append("exit code %d, expected %d" % (r.returncode, DRY_RC[want]))
        if "Traceback" in out:
            ok = False
            why.append("traceback printed")
        if "may not open a socket" in out:
            ok = False
            why.append("the socket blocker fired")
        if not ok:
            bad.append("%s -> %s%s" % (" ".join(argv), (out.strip().splitlines() or ["no output"])[-1][:110],
                                       (" [" + "; ".join(why) + "]") if why else ""))
    check("dry: %d verbs walk through against tests/cap0: one result line each, the expected one, no traceback, "
          "exit code 0 / 1, no socket" % len(DRY_VERBS), not bad, " | ".join(bad))
    ok, detail = _no_socket_probe(env)
    check("dry: the launcher blocks socket.socket / create_connection / getaddrinfo / gethostbyname "
          "(each with its own message)", ok, detail)
    shutil.rmtree(env["HOME"], ignore_errors=True)


def dry_writes():
    """a dry run must never change a file of the site. A temporary HOME holds mr/data/nogo.json with one keep-out area;
    `nogo probe 0 0 1 1` (which replaces the area called probe) and `survey new` (which renames nogo.json) are run with
    MR_DRY=1; both must end in a FAILED result line and the file must be byte-identical afterwards, with no other file
    added to the data directory. (2026-12-18: under MR_DRY=1 every verb that would write a robot-side data file refuses.)"""
    import shutil
    _take_lock()
    tmp = tempfile.mkdtemp(prefix="r1d_drywrites_")
    try:
        data = os.path.join(tmp, "mr", "data")
        os.makedirs(data)
        os.makedirs(os.path.join(tmp, "mr", "peek"))
        f = os.path.join(data, "nogo.json")
        before = b'[{"name": "probe", "x0": 0.0, "y0": 0.0, "x1": 1.0, "y1": 1.0, "t": 1.0}]\n'
        with open(f, "wb") as fh:
            fh.write(before)
        env = dict(os.environ)
        env.update(HOME=tmp, MR_CAP=os.path.join(ROOT, "tests", "cap0"), MR_DRY="1", PYTHONDONTWRITEBYTECODE="1")
        for v in ("R1D_MR_HOME", "R1D_CTL_HOME", "R1D_SELF_DATA", "R1D_FLOOR_CACHE", "R1CTL_REST_FILE", "R1D_MODEL", "R1D_URDF",
                  "R1D_POV_URL", "R1D_POV_EVENTS", "R1CTL_IFACE", "R1CTL_PORT", "R1_NX_ENV_SH"):
            env.pop(v, None)
        env["R1D_MR_HOME"] = os.path.join(tmp, "mr")       # the sandbox, not `~/mr` (see dry_env)
        run = os.path.join(ROOT, "tests", "offline", "run.py")
        bad = []
        for argv in (["nogo", "probe", "0", "0", "1", "1"], ["survey", "new"]):
            r = subprocess.run([sys.executable, "-I", "-B", run] + argv, capture_output=True, text=True, env=env, timeout=300)
            out = r.stdout + r.stderr
            verb = argv[0].upper()
            lines = re.findall(r"^%s (DONE|FAILED)\b.*$" % verb, out, re.M)
            if len(lines) != 1 or lines[0] != "FAILED":
                bad.append("%s did not refuse: %s" % (" ".join(argv), (out.strip().splitlines() or ["no output"])[-1][:110]))
            elif not any(w in out for w in ("dry run", "dry walk-through", "no dry")):
                bad.append("%s refused without saying it is a dry run" % " ".join(argv))
            if "Traceback" in out:
                bad.append("%s printed a traceback" % " ".join(argv))
        after = open(f, "rb").read() if os.path.exists(f) else None
        if after != before:
            bad.append("nogo.json changed" if after is not None else "nogo.json was removed")
        extra = sorted(os.listdir(data))
        if extra != ["nogo.json"]:
            bad.append("data directory holds: " + ", ".join(extra))
        check("dry: a dry run writes no file of the site (nogo probe / survey new refuse, nogo.json byte-identical)", not bad, " | ".join(bad))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def routes():
    skip("routes: no map shipped (cannot plan without a site)")


def quoting():
    """The three places that write a robot-side setting into a shell command must quote it the same way: a leading
    "~/" stays expandable by the shell on the robot, nothing else the shell could expand is. Each place is asked for
    its form of the same values, a shell evaluates the form, and the three results must be equal and correct."""
    values = ["~/custom/rest.json", "~/a b/c.json", "~/it's/x", "~/x;echo INJECTED", "~/$(echo bad)", "~/`echo bad`",
              "/abs/p.json", "a b", "http://127.0.0.1:8099/events", "~", "~user/x", "$HOME/x", "a*b", "", "  "]
    # (value -> what a shell must produce from the form): "~/" expands to the home directory of the shell that evaluates it
    def expect(v, home):
        if v.startswith("~/"):
            return home + v[1:]
        return v
    home = subprocess.run(["bash", "-c", 'printf %s "$HOME"'], capture_output=True, text=True).stdout
    forms = {}
    bad = []
    # 1. r1_quote in _nx_common.sh
    script = ('. "$1"; for v in "${@:2}"; do printf \'%s\\n\' "$(r1_quote "$v")"; done')
    r = subprocess.run(["bash", "-c", script, "bash", os.path.join(ROOT, "scripts", "_nx_common.sh")] + values, capture_output=True, text=True)
    forms["r1_quote"] = r.stdout.split("\n")[:-1] if r.returncode == 0 else None
    if forms["r1_quote"] is None:
        bad.append("r1_quote: " + (r.stderr.strip()[:100] or "exit %d" % r.returncode))
    # 2. nq in start_controller.sh: the file runs tmux on the robot, so its function is cut out and run on its own
    text = open(os.path.join(ROOT, "scripts", "start_controller.sh"), encoding="utf-8").read()
    m = re.search(r"^\s*nq\(\) \{.*$", text, re.M)
    if m:
        r = subprocess.run(["bash", "-c", m.group(0) + '; for v in "$@"; do printf \'%s\\n\' "$(nq "$v")"; done', "bash"] + values,
                           capture_output=True, text=True)
        forms["nq"] = r.stdout.split("\n")[:-1] if r.returncode == 0 else None
        if forms["nq"] is None:
            bad.append("nq: " + (r.stderr.strip()[:100] or "exit %d" % r.returncode))
    else:
        forms["nq"] = None
        bad.append("nq: not found in scripts/start_controller.sh")
    # 3. _q in mrf.py: the function is cut out of the file and run on its own (importing mrf.py would need paramiko,
    #    which is the laptop's SSH library and has nothing to do with quoting)
    try:
        import shlex
        src = open(os.path.join(ROOT, "scripts", "mrf.py"), encoding="utf-8").read()
        fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == "_q")
        ns = {"shlex": shlex}
        exec(ast.get_source_segment(src, fn), ns)      # noqa: S102  (this package's own file, read from disk)
        forms["_q"] = [ns["_q"](v) for v in values]
    except Exception as e:  # noqa: BLE001
        forms["_q"] = None
        bad.append("_q: " + str(e)[:100])
    # The three forms are textually different (bash `printf %q` against Python's shlex.quote) and are not compared:
    # what must agree is the value a shell produces from them.
    evaluated = {}
    for name in ("r1_quote", "nq", "_q"):
        got = forms.get(name)
        if got is None or len(got) != len(values):
            continue
        out = []
        for v, f in zip(values, got):
            r = subprocess.run(["bash", "-c", 'eval "export VAR=$1"; printf %s "$VAR"', "bash", f], capture_output=True, text=True)
            if r.returncode != 0 or r.stdout != expect(v, home):
                bad.append("%s(%r) = %r -> %r (want %r)%s" % (name, v, f, r.stdout, expect(v, home),
                                                              (" " + r.stderr.strip()[:60]) if r.returncode else ""))
                out.append(None)
            else:
                out.append(r.stdout)
        evaluated[name] = out
    have = [evaluated.get(n) for n in ("r1_quote", "nq", "_q")]
    same = all(h is not None for h in have) and have[0] == have[1] == have[2]
    check("quoting: r1_quote / nq / _q expand a leading ~/ and nothing else, on %d values" % len(values), same and not bad,
          "; ".join(bad[:4]) or "the three give different values")
    _quoting_headers()


def _quoting_headers():
    """The COMPLETE command header each of the three places generates - r1_hdr (_nx_common.sh), _hdr (mrf.py) and the
    tmux command of start_controller.sh - is evaluated in a shell with hostile values in the package home, the
    controller home, the task home, the environment script, the POV URL and one optional robot-side setting: a space,
    ;, $, a backtick, a quote, a glob, a leading "~/". Every variable the header writes must come out exactly as it
    went in (a leading "~/" expanded to the home of the evaluating shell), and nothing else may be printed: a value
    that breaks out of its word would run `echo INJECTED` and leave a variable half set.
    The glob case is made to bite: a file `aXb` exists in the working directory and in the home, so an unquoted `a*b`
    would really expand."""
    import shlex
    import shutil
    tmp = tempfile.mkdtemp(prefix="r1d_hdr_")
    home, cwd = os.path.join(tmp, "home"), os.path.join(tmp, "cwd")
    os.makedirs(home); os.makedirs(cwd)
    for d in (home, cwd):
        open(os.path.join(d, "aXb"), "w").close()
    run_env = {"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "HOME": home}
    vals = ["~/a b/c", "~/x;echo INJECTED", "~/$(echo bad)", "~/`echo bad`", "~/it's\"x", "a*b", "~/a*b"]
    plain = {"R1_NX_PKG": "~/r1d_tidy", "R1_NX_CTL_HOME": "~/r1ctl", "R1_NX_MR_HOME": "~/mr", "R1_NX_ENV_SH": "",
             "R1_NX_POV_URL": "http://127.0.0.1:8099", "R1D_MODEL": ""}
    bad, n = [], 0
    try:
        # the three generators: (name, variables the header writes, function(value env) -> header text)
        hdr_sh = os.path.join(tmp, "_nx_common.sh")
        shutil.copy(os.path.join(ROOT, "scripts", "_nx_common.sh"), hdr_sh)       # a copy: no .env next to it
        mrf_src = open(os.path.join(ROOT, "scripts", "mrf.py"), encoding="utf-8").read()
        mrf_tree = ast.parse(mrf_src)
        ns = {"os": os, "shlex": shlex}
        for node in mrf_tree.body:
            if isinstance(node, ast.FunctionDef) and node.name in ("_q", "_hdr"):
                exec(ast.get_source_segment(mrf_src, node), ns)      # noqa: S102  (this package's own file, read from disk)
            elif isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "ROBOT_ENV" for t in node.targets):
                ns["ROBOT_ENV"] = ast.literal_eval(node.value)

        def gen_r1_hdr(e):
            r = subprocess.run(["bash", "-c", '. "$1"; r1_hdr', "bash", hdr_sh], capture_output=True, text=True, env=e)
            return r.stdout if r.returncode == 0 else "echo GENERATION FAILED: " + r.stderr.strip()[:60]

        def gen_mrf(e):
            old = dict(os.environ)
            os.environ.clear(); os.environ.update(e)
            try:
                return ns["_hdr"]()
            finally:
                os.environ.clear(); os.environ.update(old)

        def gen_tmux(e):
            # start_controller.sh runs on the NX under the header of r1_hdr: it reads R1D_PKG / R1D_CTL_HOME /
            # R1D_POV_URL / R1_NX_ENV_SH from its environment and writes what the controller needs into the tmux command.
            # Here tmux is a function that prints its arguments (NUL separated), pgrep says "no controller running",
            # sleep is a no-op.
            pre = 'tmux() { for a in "$@"; do printf "%s\\0" "$a"; done; }; pgrep() { return 1; }; sleep() { :; }; '
            e = dict(e, R1D_PKG=e["R1_NX_PKG"], R1D_CTL_HOME=e["R1_NX_CTL_HOME"], R1D_POV_URL=e["R1_NX_POV_URL"],
                     R1_NX_ENV_SH=e["R1_NX_ENV_SH"])
            r = subprocess.run(["bash", "-c", pre + '. "$1"', "bash", os.path.join(ROOT, "scripts", "start_controller.sh")],
                               capture_output=True, text=True, env=e, cwd=cwd)
            cmd = next((c for c in reversed(r.stdout.split("\0")) if "r1ctl_ff.py" in c), None)
            return cmd if cmd else "echo GENERATION FAILED: " + (r.stderr.strip()[:60] or r.stdout[:60])

        # (variable the header writes, key of the value it comes from); R1_NX_ENV_SH is written as a `source` line
        six = (("R1D_PKG", "R1_NX_PKG"), ("R1D_CTL_HOME", "R1_NX_CTL_HOME"), ("R1D_MR_HOME", "R1_NX_MR_HOME"),
               ("R1_NX_ENV_SH", "R1_NX_ENV_SH"), ("R1D_POV_URL", "R1_NX_POV_URL"), ("R1D_MODEL", "R1D_MODEL"))
        # The controller command exports the controller home, the POV URL and the optional settings; the package home is
        # only in the path handed to python, the task home is not in it at all.
        ctl = tuple(p for p in six if p[0] in ("R1D_CTL_HOME", "R1D_POV_URL", "R1D_MODEL"))
        # r1_hdr / _hdr write R1_NX_ENV_SH even when it is empty; every other setting is exported only when it is set.
        places = (("r1_hdr", six, gen_r1_hdr, {"R1_NX_ENV_SH"}), ("_hdr", six, gen_mrf, {"R1_NX_ENV_SH"}),
                  ("start_controller.sh", ctl, gen_tmux, set()))
        # each of the six settings in turn takes one hostile value; then all six at once
        keys = tuple(k for _, k in six)
        cases = [plain]
        for v in vals:
            for k in keys:
                cases.append(dict(plain, **{k: v}))
        cases.append(dict(plain, **{k: vals[i % len(vals)] for i, k in enumerate(keys)}))
        # `python` and `source` say what they were given (the headers send source's output to /dev/null and python's
        # down the pipe into `tee`, which passes it on as the log would), `cd` does nothing: the headers are evaluated
        # for their text, not to run the controller
        pre = ("source() { printf 'SRC=%s\\n' \"$1\" >&2; }; cd() { :; }; python() { printf 'PY=%s\\n' \"$1\"; }; tee() { cat >&2; }\n")
        for case in cases:
            e = dict(run_env); e.update(case)
            for name, pairs, gen, always in places:
                hdr = gen(e)
                if hdr.startswith("echo GENERATION FAILED"):
                    bad.append("%s: %s" % (name, hdr)); continue
                prints = "\n".join('printf "%%s\\n" "%s=${%s-<unset>}"' % (nm, nm) for nm, _ in pairs)
                r = subprocess.run(["bash", "-c", pre + hdr + "\n" + prints], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, env=run_env, cwd=cwd)
                lines = r.stdout.split("\n")[:-1]          # a clean environment: only the header sets these
                n += 1
                srcs = [l for l in lines if l.startswith("SRC=")]
                pys = [l for l in lines if l.startswith("PY=")]
                lines = [l for l in lines if not l.startswith(("SRC=", "PY="))]
                if len(srcs) != (1 if case["R1_NX_ENV_SH"] else 0):
                    bad.append("%s: %d source lines for %r" % (name, len(srcs), case["R1_NX_ENV_SH"])); continue
                if len(pys) != (1 if name == "start_controller.sh" else 0):
                    bad.append("%s: %d python lines" % (name, len(pys))); continue
                if len(lines) != len(pairs) or any(not l.startswith(nm + "=") for l, (nm, _) in zip(lines, pairs)):
                    bad.append("%s %r: printed %r" % (name, case["R1_NX_PKG"], r.stdout.strip()[:110])); continue
                for l, (nm, key) in zip(lines, pairs):
                    got, src = l.split("=", 1)[1], case[key]
                    if src == "":
                        want = "" if nm in always else "<unset>"
                    else:
                        want = home + src[1:] if src.startswith("~/") else src
                    if got != want:
                        bad.append("%s %s=%r -> %r (want %r)" % (name, nm, src, got, want))
                for l in srcs:
                    src = case["R1_NX_ENV_SH"]
                    want = home + src[1:] if src.startswith("~/") else src
                    if l[4:] != want:
                        bad.append("%s source %r -> %r (want %r)" % (name, src, l[4:], want))
                for l in pys:
                    src = case["R1_NX_PKG"]
                    want = (home + src[1:] if src.startswith("~/") else src) + "/src/r1ctl_ff.py"
                    if l[3:] != want:
                        bad.append("%s python %r -> %r (want %r)" % (name, src, l[3:], want))
        check("quoting: the complete headers of r1_hdr / _hdr / start_controller.sh keep their settings through a shell (%d evaluations)"
              % n, not bad, "; ".join(bad[:4]))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    # The fast path lists the robot's pictures with one more robot-side command that uses $R1D_MR_HOME: the directory
    # part must be quoted there too (2026-12-21: it was not - a home with a blank was split, the listing came back empty
    # and the pictures were silently not copied). Run the line mrf.py builds, with a real directory that has a blank.
    mrf_src = open(os.path.join(ROOT, "scripts", "mrf.py"), encoding="utf-8").read()
    line = next((l.strip() for l in mrf_src.splitlines() if "stat -c" in l and "script +=" in l), None)
    bad = [] if line else ["no `stat -c` line in scripts/mrf.py"]
    if line:
        tmp = tempfile.mkdtemp(prefix="r1d_stat_")
        try:
            mr = os.path.join(tmp, "my mr"); os.makedirs(os.path.join(mr, "peek"))
            open(os.path.join(mr, "peek", "a.jpg"), "w").close()
            ns = {"MARK": "M"}
            exec("stat_line = " + line.split("+=", 1)[1].strip(), ns)     # noqa: S102  (this package's own file, read from disk)
            r = subprocess.run(["bash", "-c", ns["stat_line"]], capture_output=True, text=True,
                               env={"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "R1D_MR_HOME": mr})
            if not r.stdout.strip().endswith(os.path.join("my mr", "peek", "a.jpg")):
                bad.append("the listing came back as %r" % r.stdout.strip()[:120])
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    check("quoting: the fast path lists the robot's pictures with a quoted $R1D_MR_HOME (a home with a blank)", not bad, "; ".join(bad))


def watcher():
    def verdict(lines, who=None):
        cmd = ["bash", os.path.join(ROOT, "scripts", "watch_job.sh"), "--classify"] + ([who] if who else [])
        r = subprocess.run(cmd, input=lines, capture_output=True, text=True)
        return r.stdout
    lines = ("12-04 18:00:00 | pen1 | 5s | pick go | PICK DONE held True\n"
             "12-04 18:01:00 | pen1 | 5s | pick go | PICK FAILED: MOTOR FAULT\n")
    check("watcher: a motor fault in a result line is reported", "released / fault / stop" in verdict(lines), verdict(lines).strip()[:120])
    check("watcher: a plain look is not a failure",
          "WATCH" not in verdict("12-04 18:00:00 | pen1 | 5s | view 0.5 0 | VIEW DONE picture view\n"), "a look was counted")
    # the recording gate is back: a refusal must wake the main session at once, not after three failures
    out = verdict("12-04 18:00:00 | pen1 | 5s | pick go | PICK FAILED: RECORDING NOT RUNNING - refusing to move the robot\n")
    check("watcher: RECORDING NOT RUNNING is reported at once", "released / fault / stop" in out, out.strip()[:120])
    # door close reports DONE NOT CLOSED: a DONE that did not work counts as a failure
    out = verdict("12-04 18:00:00 | pen1 | 9s | door close | DOOR DONE NOT CLOSED: the pull ended early\n"
                  "12-04 18:00:10 | pen1 | 9s | door close | DOOR DONE NOT CLOSED: the pull ended early\n")
    check("watcher: DOOR DONE NOT CLOSED counts as a failure", "same failure twice" in out, out.strip()[:120])
    # 2026-12-18: the door did not open when it was pressed - a DONE that asks for another press counts as a failure
    press = ("12-04 18:00:00 | door1 | 9s | door press | DOOR DONE pressed, base pushed 0.000 m | THE DOOR DID NOT OPEN: press again with `door press +0 0 down 180 push 0`\n")
    out = verdict(press + press.replace("18:00:00", "18:00:10"))
    check("watcher: two identical DOOR DONE ... THE DOOR DID NOT OPEN lines count as the same failure twice",
          "same failure twice" in out, out.strip()[:120])
    # the emergency stop is not a verb of mr.py: its two result lines must each wake the main session at once
    out = verdict("12-04 18:00:00 | main | 1s | stop | STOP DONE: the controller took `stop` and `release`\n")
    check("watcher: a single stop | STOP DONE line is reported at once", "released / fault / stop" in out, out.strip()[:120])
    out = verdict("12-04 18:00:00 | main | 1s | stop | STOP FAILED: the controller on the robot did not take the stop\n")
    check("watcher: a single stop | STOP FAILED line is reported at once", "released / fault / stop" in out, out.strip()[:120])
    # 2026-12-21: the counting verdicts look at the watched agent only. The manager measures and fails on its own
    # account (and it is the one that restarts the watch), so its lines must neither wake it nor hide "no first command".
    mine = "".join("12-04 18:%02d:00 | main | 2s | point 640 360 | POINT DONE x 0.4 y 0.1\n" % i for i in range(15))
    out = verdict(mine)
    check("watcher: the manager's own 15 measurements do not wake it", "WATCH" not in out, out.strip()[:120])
    out = verdict("12-04 18:00:00 | main | 5s | pick go | PICK FAILED: NOT HELD\n"
                  "12-04 18:01:00 | main | 5s | pick go | PICK FAILED: NOT HELD\n")
    check("watcher: the manager's own repeated failure does not wake it", "WATCH" not in out, out.strip()[:120])
    fail2 = ("12-04 18:00:00 | pen1 | 5s | pick go | PICK FAILED: NOT HELD\n"
             "12-04 18:01:00 | pen1 | 5s | pick go | PICK FAILED: NOT HELD\n")
    out = verdict(fail2.replace("pen1", "pen2"), "pen1")
    check("watcher: with a job name another agent's repeated failure is not counted", "WATCH" not in out, out.strip()[:120])
    out = verdict(fail2, "pen1")
    check("watcher: with a job name that agent's repeated failure is counted", "same failure twice" in out, out.strip()[:120])
    out = verdict("12-04 18:00:00 | main | 5s | pick go | PICK FAILED: MOTOR FAULT\n", "pen1")
    check("watcher: a fault line is reported whoever sent it", "released / fault / stop" in out, out.strip()[:120])
    out = verdict("".join("12-04 18:%02d:00 | pen1 | 2s | point 640 360 | POINT DONE x 0.4 y 0.1\n" % i for i in range(15)), "pen1")
    check("watcher: the agent's own 15 measurements still count", "measuring a lot" in out, out.strip()[:120])


def main():
    argv = [a for a in sys.argv[1:] if a != "--"]      # a runner may pass "--" before the options
    if argv and argv[0] == "--arity":          # `check_package.py --arity [DIR]`: this one check alone, on DIR (default: the package)
        arity(os.path.abspath(argv[1]) if len(argv) > 1 else ROOT)
        print("%d check(s) failed" % len(fails) if fails else "ALL CHECKS PASSED")
        return 1 if fails else 0
    _take_lock()                              # before anything is printed: a second copy says so and nothing else
    args = set(argv)
    if "--layout" in args:
        layout()
    else:
        layout(); frontmatter(); manual(); links(); syntax(); arity(); imports(); site(); quoting()
        if "--quick" not in args:
            dry(); dry_writes(); routes(); watcher()
    import shutil
    for dp, dn, fs in os.walk(ROOT):
        for d in list(dn):
            if d in ("__pycache__", ".home"):
                shutil.rmtree(os.path.join(dp, d), ignore_errors=True); dn.remove(d)
    # The lock file is removed again so that the package holds no leftover after a run. On POSIX it is unlinked while
    # this run still holds the lock, on Windows (which cannot delete an open file) after releasing it; a delete that
    # fails is not an error - the file is in .gitignore and the next run simply locks it again. By now every check has
    # run and tests/.home is gone, so a second run that starts in this last microsecond shares nothing with this one.
    if _LOCK is not None:                  # only the run that holds the lock may remove the file
        lock = os.path.join(ROOT, "tests", ".lock")
        if os.name == "nt":
            _unlock()
        try:
            os.remove(lock)
        except OSError:
            pass
        if os.name != "nt":
            _unlock()
    print("%d check(s) failed" % len(fails) if fails else "ALL CHECKS PASSED")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
