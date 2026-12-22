"""scripts/r1.sh, R1_DRY=1: for every verb the NX-side script equals the original r1.sh's (2026-11-14) after a fixed,
listed set of path / import rewrites. Nothing is sent anywhere (dry run), no .env is needed.

What may differ is spelled out below in REWRITES (original text -> packaged text), EXTRA_LINES (lines only the
package sends: comments, defaults of the helper files) and STATUS_RULES (2026-12-22: the status lines r1.sh appends
so that its exit code is the status of the command itself). Anything else that differs fails the test."""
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
         "leg 0.05", "leg -0.03", "shift 0 0.02", "shift -0.01 0", "waist 0.2", "waist -0.4",
         "place", "ret", "abort", "park", "park 0", "park 0.25",
         "note", "snap", "status", "nudge up 1 2 3", "go 3", "dock green", "park 0.5", "shift a b"]
# Verbs of the original r1.sh the package does not ship: `side`, `turn` and `head` were added on 2026-11-14 at 16:22 / 16:32
# and never sent to the robot (the original SKILL.md says so), so they are left out. Everything else must be identical.
NO_VERBS = ("side  -  ", "turn  -  ", "head  -  ")

# The original r1.sh hard-codes absolute paths under the robot login's home. They are written here through
# U.ROBOT_HOME (default /home/unitree, $R1D_ORIG_HOME moves it) so that the comparison does not depend on the literal.
H = U.ROBOT_HOME + "/"
HDR_OLD = "source ~/r1d_s5/env.sh >/dev/null; unset R1D_ARM_LOWCMD; cd ~/r1ctl"
HDR_NEW = ("source ~/r1d_s5/env.sh >/dev/null; unset R1D_ARM_LOWCMD; export R1_NX_ENV_SH=~/r1d_s5/env.sh R1D_PKG=~/r1d_plates "
           "R1CTL_HOME=~/r1ctl R1_PEEK_DIR=~/r1_survey/peek R1D_POV_URL=http://127.0.0.1:8099 "
           "R1D_POV_EVENTS=http://127.0.0.1:8099/events\n"
           "export PYTHONPATH=$R1D_PKG/src${PYTHONPATH:+:$PYTHONPATH}; B=$R1D_PKG/src/r1d_plates/bin; cd $R1CTL_HOME")
REWRITES = [
    # 2026-12-21: rec-start. The original's guard was one text match on /rec/status, so a status query that FAILED (no
    # answer, an error page, capital `True`) fell into the "not recording" branch and started a second take. The package
    # sends the fail-closed form (the answer must be JSON whose `recording` is the boolean false). Listed here as one
    # original block -> one packaged block, with the label kept as the original wrote it. The replacement is a lambda
    # because the text holds both single and double quotes (a raw string cannot end in a backslash).
    (re.compile(r"if curl -s --max-time 5 http://127\.0\.0\.1:8099/rec/status \| grep -q \"\\\"recording\\\": \*true\"; then"
                r" echo \"ALREADY RECORDING - not starting a second take\"; else\n"
                r"  curl -s --max-time 8 'http://127\.0\.0\.1:8099/rec/start\?label=(\w+)'; echo; sleep 3\nfi"),
     lambda m: (
         'rec=$(curl -s -f --max-time 5 "$R1D_POV_URL/rec/status" 2>/dev/null | python3 -c \'import json, sys\n'
         'try:\n'
         '    v = json.loads(sys.stdin.read()).get("recording")\n'
         '    print(v if isinstance(v, bool) else "unknown")     # only the JSON boolean counts\n'
         'except Exception:\n'
         '    print("unknown")\' 2>/dev/null)\n'
         'case "$rec" in\n'
         '  False) curl -s --max-time 8 "$R1D_POV_URL/rec/start?label=' + m.group(1) + '"; echo; sleep 3; echo R1_RC=0 ;;\n'
         '  True)  echo "ALREADY RECORDING - not starting a second take"; echo R1_RC=1 ;;\n'
         '  *)     echo "REC STATUS UNKNOWN: $R1D_POV_URL/rec/status did not answer with a readable JSON state - NOT starting a take (check the camera snapshot service on the robot, then rec-status)"; echo R1_RC=1 ;;\n'
         'esac')),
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
    ("-o " + H + "r1_survey/peek/g_$n.jpg http://127.0.0.1:8099/snap/$n.jpg", "-o $R1_PEEK_DIR/g_$n.jpg $R1D_POV_URL/snap/$n.jpg"),
    # rec-start's status query is rewritten by the block at the top of REWRITES; this rule is what the other verb
    # (preflight's REC line) needs
    ("curl -s --max-time 5 http://127.0.0.1:8099/rec/status", "curl -s --max-time 5 $R1D_POV_URL/rec/status"),
    ("curl -s --max-time 8 http://127.0.0.1:8099/rec/stop", "curl -s --max-time 8 $R1D_POV_URL/rec/stop"),
    ('urllib.request.urlopen("http://127.0.0.1:8099/rec/status", timeout=4)', 'urllib.request.urlopen(paths.POV_URL + "/rec/status", timeout=4)'),
    # 2026-12-21: the level text of a note goes through base64 like the title and the detail (it used to be pasted into
    # the robot-side Python as a literal, so a quote or a newline in NOTE_L broke the note). The original wrote "ok".
    # A regex, not a literal: the original line carries the base64 of the caller's title / detail, whatever they are
    # (the first version used "$d" as a literal and therefore never matched).
    (re.compile(r'base64\.b64decode\("[^"]*"\)\.decode\("utf-8", "replace"\), base64\.b64decode\("[^"]*"\)\.decode\("utf-8", "replace"\), "ok"\)'),
     lambda m: m.group(0)[:-len(', "ok")')] + ', base64.b64decode("b2s=").decode("utf-8", "replace"))'),
    ('import sys, base64\nsys.path.insert(0, "' + H + 'r1d_pov")\nfrom ev import ev, ev_flush', "import base64\nfrom r1d_plates.events import ev, ev_flush"),
    ('import json, os, shutil, time, r1c\nH = "' + H + 'r1ctl/"', 'import json, os, shutil, time\nfrom r1d_plates import client as r1c, paths\nH = paths.R1CTL_HOME + "/"'),
    ('import sys\nsys.argv = ["x"]\nimport guard as GD', "from r1d_plates import guard as GD"),
    ('import json, r1c\nH = "' + H + 'r1ctl/"', "import json\nfrom r1d_plates import client as r1c, paths"),
    ('json.load(open(H + "sidepick_state.json"))', "json.load(open(paths.SIDEPICK_STATE))"),
    ('json.load(open(H + "poses.json"))', "json.load(open(paths.POSES_FILE))"),
    ("return json.load(open(H + f))", "return json.load(open(f))"),
    ('sp = jl("sidepick_state.json"); ks = jl("kitchen_state.json")', "sp = jl(paths.SIDEPICK_STATE); ks = jl(paths.KITCHEN_STATE)"),
    ("import json, urllib.request\nr = json.loads", "import json, urllib.request\nfrom r1d_plates import paths\nr = json.loads"),
    ("python3 - <<'R1CTL'\nimport r1c\n", "python3 - <<'R1CTL'\nfrom r1d_plates import client as r1c\n"),
    # preflight (scripts/nx_preflight.sh = _site1111/preflight.sh with package paths)
    ("python3 - <<'PY'\nimport json, time, shutil, urllib.request, os\nimport r1c\n",
     "python3 - <<'PY'\nimport json, time, shutil, urllib.request, os\nfrom r1d_plates import client as r1c, paths\n"),
    ("d = json.load(open('" + H + "r1see/latest.json'))", "d = json.load(open(paths.SEE_LATEST))"),
    ('print("disk free GB", round(shutil.disk_usage("' + H + 'r1d_pov").free / 1e9), "| stop button enabled", os.path.exists("' + H + 'r1d_pov/stop_button_enabled"))',
     'pov = os.path.expanduser(os.environ.get("R1_NX_POV_DIR") or "~/r1d_pov")\n'
     'print("disk free GB", round(shutil.disk_usage(pov).free / 1e9), "| stop button enabled", os.path.exists(pov + "/stop_button_enabled"))'),
    ('open("' + H + 'r1ctl/desk.json")', "open(paths.DESK_FILE)"),
    # preflight: the DDS network interface comes from .env (R1_NX_IFACE, default eth10 = the 2026-11-14 value)
    ('import time, sys\nfrom unitree_sdk2py.core.channel import ChannelFactoryInitialize',
     'import os, time, sys\nfrom unitree_sdk2py.core.channel import ChannelFactoryInitialize'),
    ('ChannelFactoryInitialize(0, "eth10")',
     'ChannelFactoryInitialize(0, os.environ.get("R1_NX_IFACE") or "eth10")     # .env: R1_NX_IFACE (default eth10)'),
    # preflight code check: every package file instead of five files in ~/r1ctl
    ('for f in sidepick.py kitchen.py run2.py guard.py r1c.py; do echo "$(tr -d "\\r" < $f | sha256sum | cut -c1-12) $f"; done',
     '( cd $R1D_PKG && find src/r1d_plates config scripts/start_controller.sh -type f ! -path "*/__pycache__/*" ! -name "*.pyc" | LC_ALL=C sort | while read -r f; do echo "$(tr -d "\\r" < "$f" | sha256sum | cut -c1-12) $f"; done )'),
    ('ls side_blue.json handcal.json poses.json 2>&1 | tr "\\n" " "; echo',
     'ls $R1D_PKG/config/poses.json $R1D_PKG/config/plans/side_blue.json 2>&1 | tr "\\n" " "; echo'),
    # 2026-12-22: start - the status of `back`, and a start that refused to raise the arms (it used to end the script
    # with exit 0, which looked like success to the caller)
    ('if [ "$M" != "0" ]; then timeout 70 python $B/d4step.py back $M 2>&1 | grep -vE "^EV" | tail -3; fi',
     'if [ "$M" != "0" ]; then timeout 70 python $B/d4step.py back $M 2>&1 | grep -vE "^EV" | tail -3; echo "R1_RC=${PIPESTATUS[0]}"; fi'),
    ('if [ -z "$M" ]; then echo "STOP: could not read the table distance - arms NOT raised"; exit 0; fi',
     'if [ -z "$M" ]; then echo "STOP: could not read the table distance - arms NOT raised"; echo R1_RC=1; exit 1; fi'),
    # 2026-12-22: go - a loop that stopped without a checkpoint is a failure
    ('  echo "$o" | grep -q "^CHECKPOINT" || { echo "STOPPED - no checkpoint reached"; break; }',
     '  echo "$o" | grep -q "^CHECKPOINT" || { echo "STOPPED - no checkpoint reached"; rc=1; break; }'),
    # 2026-12-22: park - every outcome of the check reports its status (GO: the park command's own; already parked:
    # success; anything else, "STOP: ...": failure)
    (re.compile(r'if \[ "\$OK" = GO \]; then (timeout 100 python \$B/d4step\.py park (\S+) 2>&1 \| grep -vE \'\^EV\' \| tail -3); fi'),
     lambda m: ('case "$OK" in GO) ' + m.group(1) + '; echo "R1_RC=${PIPESTATUS[0]}" ;; "PARKED already"*) echo R1_RC=0 ;;'
                ' *) echo R1_RC=1 ;; esac')),
]
EXTRA_LINES = {   # lines only the packaged scripts send (comments and defaults of start_controller.sh / nx_preflight.sh)
    'R1D_PKG="${R1D_PKG:-$HOME/r1d_plates}"', 'R1CTL_HOME="${R1CTL_HOME:-$HOME/r1ctl}"',
    'R1_NX_ENV_SH="${R1_NX_ENV_SH:-$HOME/r1d_s5/env.sh}"', '  mkdir -p "$R1CTL_HOME/log"',
    # 2026-12-22: the status lines of r1.sh (see STATUS_RULES); r1.sh filters them out of what it prints
    'echo "R1_LAST=$?"', 'echo R1_DONE', 'echo "R1_RC=$?"', 'rc=0', 'echo "R1_RC=$rc"',
}

# 2026-12-22: r1.sh reports the status of the command itself, so the NX-side text carries a few lines the original did
# not send. One rule per verb family; everything else still has to be the 2026-11-14 text.
#   * a step of `run` / `start` that is exactly `timeout <n> python <...> | tail -<n>` gets its own status printed
#   * `go` opens with `rc=0` and prints `R1_RC=$rc` after the loop (a `break` on "AT INSERT" is success)
#   * preflight, snap and note print `R1_RC=$?` after the line whose status counts
#   * every verb ends with `echo "R1_LAST=$?"` and `echo R1_DONE` (the last line of the script, and the end marker)
STEP = re.compile(r"^(timeout \d+ python \$B/\S+.*\| tail -\d+)$")
STEP_STATUS = '; echo "R1_RC=${PIPESTATUS[0]}"'
STEP_VERBS = ("look", "dock", "go", "nudge", "grasp", "carry", "leg", "shift", "waist", "place", "ret", "abort", "start")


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


def _packaged_r1sh(d):
    """the packaged scripts in a scratch skill root that has NO .env: an operator's .env (robot-side locations) must not
    change what the dry run sends, and the dry run must not depend on the real skill root at all."""
    root = os.path.join(d, "pkg")
    shutil.copytree(os.path.join(U.ROOT, "scripts"), os.path.join(root, "scripts"))
    return os.path.join(root, "scripts", "r1.sh")


def _env():
    env = {k: v for k, v in os.environ.items() if not k.startswith(("R1_", "R1D_", "R1CTL_", "NOTE_"))}
    env.update(R1_DRY="1", NOTE_T="标题 'q' $x", NOTE_D="细节\n第二行")
    return env


def _expected(orig_out, verb=""):
    out = orig_out
    for a, b in REWRITES:
        out = a.sub(b, out) if hasattr(a, "sub") else out.replace(a, b)
    if verb.split()[0] in STEP_VERBS:          # 2026-12-22: the status of each step (see STATUS_RULES)
        out = "\n".join(STEP.sub(lambda m: m.group(1) + STEP_STATUS, ln) for ln in out.split("\n"))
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
        new = _packaged_r1sh(d)
        env = _env()
        bad = []
        for v in VERBS:
            rc0, o0, e0 = _dry(orig, v, env)
            rc1, o1, e1 = _dry(new, v, env)
            if v == "help":            # the verb list (help text) must be the same, minus NO_VERBS
                exp_help = [ln for ln in o0.split("\n") if not ln.startswith(NO_VERBS)]
                if rc0 != rc1 or exp_help != o1.split("\n"):
                    bad.append((v, "help differs"))
                continue
            exp = [ln for ln in _expected(o0, v) if not re.match(r"^# ", ln)]
            got = _strip_extra(o1)
            if rc0 != rc1 or exp != got or e0.replace(orig, "r1.sh") != e1.replace(new, "r1.sh"):
                import difflib
                bad.append((v, rc0, rc1, e0[-200:], e1[-200:], "\n".join(difflib.unified_diff(exp, got, lineterm="", n=1))[:3000]))
        assert not bad, "\n\n".join(map(str, bad))
    finally:
        U.rmtree(d)


def test_dry_needs_no_login_and_sends_nothing():
    d = U.tmpdir("r1sh_dry")
    try:
        new = _packaged_r1sh(d)
        env = _env()
        for v in ("start", "go 2", "park", "preflight", "ctl"):
            rc, out, err = _dry(new, v, env)
            assert rc == 0 and "source ~/r1d_s5/env.sh" in out and "R1_SSH_PW" not in out, (v, rc, err)
        rc, out, err = _dry(new, "dock green", env)
        assert rc == 2 and "dock blue|pink|purple" in err
    finally:
        U.rmtree(d)


def test_no_secrets_or_site_paths_in_scripts():
    # 2026-12-21: the vendor MAC prefix of the build robot is gone (any MAC is matched by the pattern below); the dash
    # form aa-bb-cc-dd-ee-ff is matched too. 2026-12-22: the author's laptop path is no longer spelled out either - any
    # Windows drive path and any WSL drive mount (/mnt/<letter>/) or single-letter absolute directory counts.
    pat = re.compile(r"/mnt/[a-z]/|(?<![A-Za-z0-9_./-])/[a-z]/[A-Za-z0-9_.-]+|(?<![A-Za-z0-9])[A-Za-z]:[\\/](?![\\/])[A-Za-z0-9_.]"
                    r"|172\.16\.|192\.168\.|[0-9a-fA-F]{2}([:-][0-9a-fA-F]{2}){5}|R1_\d{5}|R1_SSH_PW:-|password=\"?[0-9]{3}")
    hits = []
    for base in ("scripts", "src", "config"):
        for dp, _, fs in os.walk(os.path.join(U.ROOT, base)):
            for f in fs:
                if f.endswith((".py", ".sh", ".json", ".service", ".example")):
                    rel = os.path.relpath(os.path.join(dp, f), U.ROOT)
                    # 2026-12-21: scripts/check_package.py is not scanned - it spells out the patterns of the package's
                    # secrets scan (and is exempt from that scan for the same reason). Until now every line with the
                    # text "re.compile(" was dropped instead, which also let a real secret through on such a line.
                    if rel == os.path.join("scripts", "check_package.py"):
                        continue
                    for i, ln in enumerate(open(os.path.join(dp, f), encoding="utf-8", errors="replace"), 1):
                        if pat.search(ln):
                            hits.append(f"{rel}:{i}: {ln.strip()[:120]}")
    assert not hits, "\n".join(hits)


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
