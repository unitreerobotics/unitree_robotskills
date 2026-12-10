"""scripts/r1.sh, R1_DRY=1: for every verb the NX-side script equals the original r1.sh's (2026-11-14) after a fixed,
listed set of path / import rewrites. Nothing is sent anywhere (dry run), no .env is needed.

What may differ is spelled out below in REWRITES (original text -> packaged text) and EXTRA_LINES (lines only the
package sends: comments, defaults of the helper files). Anything else that differs fails the test."""
import os
import re
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402

NEW = os.path.join(U.ROOT, "scripts", "r1.sh")
VERBS = ["help", "preflight", "ctl", "rec-start take_1", "rec-status", "rec-stop", "start", "look", "dock blue", "dock pink",
         "dock purple", "go", "go 1", "go 2", "nudge left 1 -2.5 3", "nudge right 0 0 -4", "nudge both 0 0 7", "grasp", "carry",
         "leg 0.05", "leg -0.03", "shift 0 0.02", "shift -0.01 0", "waist 0.2", "waist -0.4", "side 0.1", "side -0.25",
         "turn 0.05", "turn -0.1", "head 0.35 0", "head 0.30 -0.2", "place", "ret", "abort", "park", "park 0", "park 0.25",
         "note", "snap", "status", "nudge up 1 2 3", "go 3", "dock green", "park 0.5", "shift a b"]

HDR_OLD = "source ~/r1d_s5/env.sh >/dev/null; unset R1D_ARM_LOWCMD; cd ~/r1ctl"
HDR_NEW = ("source ~/r1d_s5/env.sh >/dev/null; unset R1D_ARM_LOWCMD; export R1_NX_ENV_SH=~/r1d_s5/env.sh R1D_PKG=~/r1d_plates "
           "R1CTL_HOME=~/r1ctl R1_PEEK_DIR=~/r1_survey/peek R1D_POV_URL=http://127.0.0.1:8099\n"
           "export PYTHONPATH=$R1D_PKG/src${PYTHONPATH:+:$PYTHONPATH}; B=$R1D_PKG/src/r1d_plates/bin; cd $R1CTL_HOME")
REWRITES = [
    # ctl: start_controller.sh (same commands, locations from the exported variables); first, because the original
    # tmux command contains the header text
    ('tmux new-session -d -s ctl "source ~/r1d_s5/env.sh >/dev/null; unset R1D_ARM_LOWCMD; cd ~/r1ctl && python ~/r1ctl/ff/r1ctl_ff.py 2>&1 | tee -a ~/r1ctl/log/ctl_console.log"',
     'tmux new-session -d -s ctl "source $R1_NX_ENV_SH >/dev/null; unset R1D_ARM_LOWCMD; cd $R1CTL_HOME && python $R1D_PKG/src/r1d_plates/controller/r1ctl_ff.py 2>&1 | tee -a $R1CTL_HOME/log/ctl_console.log"'),
    # header: the package on PYTHONPATH, robot-side locations exported once (same values as the original hard-coded ones)
    (HDR_OLD, HDR_NEW),
    # launchers keep the original file names (dashboard stop button); d4step.py includes d4run.py's stop watch
    ("python d4run.py d4step.py ", "python $B/d4step.py "),
    ("python sidepick.py ", "python $B/sidepick.py "), ("python run2.py ", "python $B/run2.py "),
    ("python kitchen.py ", "python $B/kitchen.py "),
    # robot-side paths / URLs -> the exported variables or r1d_plates.paths
    ("-o /home/unitree/r1_survey/peek/g_$n.jpg http://127.0.0.1:8099/snap/$n.jpg", "-o $R1_PEEK_DIR/g_$n.jpg $R1D_POV_URL/snap/$n.jpg"),
    ("curl -s --max-time 5 http://127.0.0.1:8099/rec/status", "curl -s --max-time 5 $R1D_POV_URL/rec/status"),
    (re.compile(r"curl -s --max-time 8 'http://127\.0\.0\.1:8099/rec/start\?label=(\w+)'"), r'curl -s --max-time 8 "$R1D_POV_URL/rec/start?label=\1"'),
    ("curl -s --max-time 8 http://127.0.0.1:8099/rec/stop", "curl -s --max-time 8 $R1D_POV_URL/rec/stop"),
    ('urllib.request.urlopen("http://127.0.0.1:8099/rec/status", timeout=4)', 'urllib.request.urlopen(paths.POV_URL + "/rec/status", timeout=4)'),
    ('import sys, base64\nsys.path.insert(0, "/home/unitree/r1d_pov")\nfrom ev import ev, ev_flush', "import base64\nfrom r1d_plates.events import ev, ev_flush"),
    ('import json, os, shutil, time, r1c\nH = "/home/unitree/r1ctl/"', 'import json, os, shutil, time\nfrom r1d_plates import client as r1c, paths\nH = paths.R1CTL_HOME + "/"'),
    ('import sys\nsys.argv = ["x"]\nimport guard as GD', "from r1d_plates import guard as GD"),
    ('import json, r1c\nH = "/home/unitree/r1ctl/"', "import json\nfrom r1d_plates import client as r1c, paths"),
    ('json.load(open(H + "sidepick_state.json"))', "json.load(open(paths.SIDEPICK_STATE))"),
    ('json.load(open(H + "poses.json"))', "json.load(open(paths.POSES_FILE))"),
    ("return json.load(open(H + f))", "return json.load(open(f))"),
    ('sp = jl("sidepick_state.json"); ks = jl("kitchen_state.json")', "sp = jl(paths.SIDEPICK_STATE); ks = jl(paths.KITCHEN_STATE)"),
    ("import json, urllib.request\nr = json.loads", "import json, urllib.request\nfrom r1d_plates import paths\nr = json.loads"),
    ("python3 - <<'R1CTL'\nimport r1c\n", "python3 - <<'R1CTL'\nfrom r1d_plates import client as r1c\n"),
    # preflight (scripts/nx_preflight.sh = _site1111/preflight.sh with package paths)
    ("python3 - <<'PY'\nimport json, time, shutil, urllib.request, os\nimport r1c\n",
     "python3 - <<'PY'\nimport json, time, shutil, urllib.request, os\nfrom r1d_plates import client as r1c, paths\n"),
    ("d = json.load(open('/home/unitree/r1see/latest.json'))", "d = json.load(open(paths.SEE_LATEST))"),
    ('print("disk free GB", round(shutil.disk_usage("/home/unitree/r1d_pov").free / 1e9), "| stop button enabled", os.path.exists("/home/unitree/r1d_pov/stop_button_enabled"))',
     'pov = os.path.expanduser(os.environ.get("R1_NX_POV_DIR") or "~/r1d_pov")\n'
     'print("disk free GB", round(shutil.disk_usage(pov).free / 1e9), "| stop button enabled", os.path.exists(pov + "/stop_button_enabled"))'),
    ('open("/home/unitree/r1ctl/desk.json")', "open(paths.DESK_FILE)"),
    # preflight code check: every package file instead of five files in ~/r1ctl
    ('for f in sidepick.py kitchen.py run2.py guard.py r1c.py; do echo "$(tr -d "\\r" < $f | sha256sum | cut -c1-12) $f"; done',
     '( cd $R1D_PKG && find src/r1d_plates config scripts/start_controller.sh -type f ! -path "*/__pycache__/*" ! -name "*.pyc" | LC_ALL=C sort | while read -r f; do echo "$(tr -d "\\r" < "$f" | sha256sum | cut -c1-12) $f"; done )'),
    ('ls side_blue.json handcal.json poses.json 2>&1 | tr "\\n" " "; echo',
     'ls $R1D_PKG/config/poses.json $R1D_PKG/config/plans/side_blue.json 2>&1 | tr "\\n" " "; echo'),
]
EXTRA_LINES = {   # lines only the packaged scripts send (comments and defaults of start_controller.sh / nx_preflight.sh)
    'R1D_PKG="${R1D_PKG:-$HOME/r1d_plates}"', 'R1CTL_HOME="${R1CTL_HOME:-$HOME/r1ctl}"',
    'R1_NX_ENV_SH="${R1_NX_ENV_SH:-$HOME/r1d_s5/env.sh}"', '  mkdir -p "$R1CTL_HOME/log"',
}


def _orig_r1sh(d):
    """the original r1.sh with only REPO moved to a scratch copy holding _site1111/preflight.sh (as on the laptop)."""
    os.makedirs(os.path.join(d, "_site1111"), exist_ok=True)
    shutil.copy(os.path.join(U.ORIG, "laptop", "preflight.sh"), os.path.join(d, "_site1111", "preflight.sh"))
    src = open(os.path.join(U.ORIG, "skill", "scripts", "r1.sh"), encoding="utf-8").read()
    repo = re.compile(r"^REPO=\S+$", re.M)            # the author laptop's checkout path in the original
    assert len(repo.findall(src)) == 1
    p = os.path.join(d, "r1.sh")
    open(p, "w", encoding="utf-8", newline="\n").write(repo.sub(lambda _m: f"REPO={d}", src))
    return p


def _dry(script, verb, env):
    r = subprocess.run(["bash", script] + verb.split(), env=env, capture_output=True, text=True, timeout=60)
    return r.returncode, r.stdout, r.stderr


def _env():
    env = {k: v for k, v in os.environ.items() if not k.startswith(("R1_", "R1D_", "R1CTL_", "NOTE_"))}
    env.update(R1_DRY="1", NOTE_T="标题 'q' $x", NOTE_D="细节\n第二行")
    return env


def _expected(orig_out):
    out = orig_out
    for a, b in REWRITES:
        out = a.sub(b, out) if hasattr(a, "sub") else out.replace(a, b)
    lines = out.split("\n")
    # preflight: the original sent preflight.sh's own copy of the header; the package's header is sent once
    hdr0 = HDR_NEW.split("\n")[0]
    idx = [i for i, ln in enumerate(lines) if ln == hdr0]
    for i in reversed(idx[1:]):
        del lines[i:i + 2]
    return lines


def _strip_extra(new_out):
    return [ln for ln in new_out.split("\n") if ln not in EXTRA_LINES and not re.match(r"^# ", ln)]


def test_every_verb_same_as_original():
    U.need_orig()
    d = U.tmpdir("r1sh")
    try:
        orig = _orig_r1sh(d)
        env = _env()
        bad = []
        for v in VERBS:
            rc0, o0, e0 = _dry(orig, v, env)
            rc1, o1, e1 = _dry(NEW, v, env)
            if v == "help":            # the verb list (help text) must be the same
                if (rc0, o0) != (rc1, o1):
                    bad.append((v, "help differs"))
                continue
            exp = [ln for ln in _expected(o0) if not re.match(r"^# ", ln)]
            got = _strip_extra(o1)
            if rc0 != rc1 or exp != got or e0.replace(orig, "r1.sh") != e1.replace(NEW, "r1.sh"):
                import difflib
                bad.append((v, rc0, rc1, e0[-200:], e1[-200:], "\n".join(difflib.unified_diff(exp, got, lineterm="", n=1))[:3000]))
        assert not bad, "\n\n".join(map(str, bad))
    finally:
        U.rmtree(d)


def test_dry_needs_no_login_and_sends_nothing():
    env = _env()
    for v in ("start", "go 2", "park", "preflight", "ctl"):
        rc, out, err = _dry(NEW, v, env)
        assert rc == 0 and "source ~/r1d_s5/env.sh" in out and "R1_SSH_PW" not in out, (v, rc, err)
    rc, out, err = _dry(NEW, "dock green", env)
    assert rc == 2 and "dock blue|pink|purple" in err


def test_no_secrets_or_site_paths_in_scripts():
    pat = re.compile(r"/c/code/R1-D|172\.16\.|192\.168\.|4c:bb:47|R1_SSH_PW:-|password=\"?123")
    hits = []
    for base in ("scripts", "src", "config"):
        for dp, _, fs in os.walk(os.path.join(U.ROOT, base)):
            for f in fs:
                if f.endswith((".py", ".sh", ".json", ".service", ".example")):
                    for i, ln in enumerate(open(os.path.join(dp, f), encoding="utf-8", errors="replace"), 1):
                        if pat.search(ln) and "re.compile(" not in ln:
                            hits.append(f"{os.path.relpath(os.path.join(dp, f), U.ROOT)}:{i}: {ln.strip()[:120]}")
    assert not hits, "\n".join(hits)


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
