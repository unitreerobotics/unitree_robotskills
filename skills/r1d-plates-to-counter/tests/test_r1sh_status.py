"""r1.sh's exit status without a robot (2026-12-22).

Until 2026-12-22 `r1.sh` always exited 0: the status of `send` was the status of the last `grep` of its pipeline, so a
refused step, a crashed launcher or a lost connection looked like success to a chain of commands (`dock && go 2` went on
after `dock` had failed). Two things are checked here, both offline:

* `send` turns the text the robot sent back into an exit status. A fake runner replaces `nx.py` (`R1_PYRUN`), so no
  connection is made and nothing is sent.
* the NX-side lines `r1.sh` adds for that (`R1_RC=<n>` after each command, `R1_LAST=<n>` and `R1_DONE` at the end of the
  script) are run in a sandbox: the dry-run text of the verb without its header, with stub `python` / `python3` /
  `curl` on PATH.

Synthetic values only: 192.0.2.1 (RFC 5737 documentation range), a locally administered MAC, a made-up password.
"""
import os
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402

SCRIPTS = os.path.join(U.ROOT, "scripts")
HIDDEN = ("R1_DONE", "R1_LAST=", "R1_RC=0", "[rc=0]")      # status lines r1.sh keeps for itself and does not print

# what the robot sends back (nx.py always ends with a blank line and [rc=N]) -> the exit status of r1.sh
#   0 the command reported success · 1 it failed · 2 wrong arguments to r1.sh · 3 no answer / robot-side script cut short
CASES = [
    # a read-only command: the status of its last line
    (["status"], "robot: active True\nR1_LAST=0\nR1_DONE\n\n[rc=0]\n", 0, None),
    (["status"], "Traceback (most recent call last):\nR1_LAST=1\nR1_DONE\n\n[rc=1]\n", 1, "FAILED (status 1)"),
    (["status"], "Traceback (most recent call last):\nR1_LAST=2\nR1_DONE\n\n[rc=2]\n", 1, "FAILED (status 2)"),
    # a motion command: R1_RC is the command's own status, what follows it is the snapshot refresh
    (["nudge", "both", "0", "0", "7"], "nudged\nR1_RC=0\nR1_LAST=0\nR1_DONE\n\n[rc=0]\n", 0, None),
    (["nudge", "both", "0", "0", "7"], "refused: 21 mm\nR1_RC=1\nR1_LAST=0\nR1_DONE\n\n[rc=0]\n", 1, "FAILED (status 1)"),
    (["nudge", "both", "0", "0", "7"], "nudged\nR1_RC=0\nR1_LAST=1\nR1_DONE\n\n[rc=1]\n", 0, "snapshot refresh"),
    # the robot's own status is in the message, r1.sh's exit status is 1 whatever it was (2 is r1.sh's "wrong arguments")
    (["go", "2"], "CHECKPOINT ready\nR1_RC=0\nR1_RC=2\nR1_LAST=0\nR1_DONE\n\n[rc=0]\n", 1, "FAILED (status 2)"),
    # nothing came back: timeout, connection, login or MAC check
    (["status"], "", 3, "no answer"),
    (["status"], "w s l\n", 3, "no answer"),
    # the script was cut short (an early `exit`, a crash, a lost connection): R1_DONE is missing
    (["nudge", "both", "0", "0", "7"], "R1_RC=0\n\n[rc=0]\n", 3, "did not run to the end"),
    (["status"], "half\n\n[rc=1]\n", 3, "did not run to the end"),
]

FAKE_RUNNER = '#!/usr/bin/env bash\ncat "${R1_FAKE_OUT:?}"\n'

STUB = r'''#!/usr/bin/env bash
# stub of the NX side (no robot). `python -` / `python3 -` reads a heredoc and answers by what the heredoc contains;
# `python3 -c ...` prints $FAKE_PY; any other call is a launcher (`python $B/x.py ...`): prints $FAKE_LAUNCH, exits $FAKE_RC
if [ "${1:-}" = "-" ]; then
  body=$(cat)
  case "$body" in
    *load_desk*)     printf '%s\n' "${FAKE_M-0}" ;;                 # start: the back-off distance
    *KITCHEN_STATE*) echo "robot: active True" ;;                    # status
    *holding*)       printf '%s\n' "${FAKE_OK-GO}" ;;               # park: the check before any motion
    *shutil.copy*)   echo "state files reset" ;;                     # start: reset of yesterday's state
    *R1C*)           echo "CTL ok True" ;;                           # ctl
    *rec/status*)    echo "REC recording False | name None" ;;       # rec-status
    *)               echo "stub: unknown heredoc" ;;
  esac
  exit 0
fi
if [ "${1:-}" = "-c" ]; then printf '%s\n' "${FAKE_PY-ready}"; exit 0; fi
printf '%s\n' "${FAKE_LAUNCH-CHECKPOINT ready}"
exit "${FAKE_RC-0}"
'''


def _scripts(d):
    """the scripts in a scratch skill root WITHOUT .env, so that an operator's own <skill root>/.env (real login, real
    R1_PYRUN) never takes part in these offline tests."""
    root = os.path.join(d, "pkg")
    shutil.copytree(SCRIPTS, os.path.join(root, "scripts"))
    return os.path.join(root, "scripts")


def _env(**kw):
    env = {k: v for k, v in os.environ.items() if not k.startswith(("R1_", "R1D_", "R1CTL_", "NOTE_", "FAKE_"))}
    env.update(R1_NX_HOST="192.0.2.1", R1_SSH_PW="pw-test", R1_NX_MAC="02:00:00:00:00:01", R1_PY="python3")
    env.update(kw)
    return env


def test_send_turns_the_robots_answer_into_the_exit_status():
    d = U.tmpdir("r1sh_rc")
    try:
        scripts = _scripts(d)
        fake = os.path.join(d, "fake_nx.sh")
        open(fake, "w", newline="\n").write(FAKE_RUNNER)
        out = os.path.join(d, "answer.txt")
        for verb, text, code, err in CASES:
            open(out, "w", newline="\n").write(text)
            r = subprocess.run(["bash", os.path.join(scripts, "r1.sh")] + verb,
                               env=_env(R1_PYRUN="bash " + fake, R1_FAKE_OUT=out), capture_output=True, text=True, timeout=120)
            assert r.returncode == code, (verb, text, r.returncode, r.stdout[-400:], r.stderr[-400:])
            if err:
                assert err in r.stderr, (verb, text, r.stderr[-400:])
            else:
                assert r.stderr.strip() == "", (verb, text, r.stderr[-400:])
            for m in HIDDEN:
                assert m not in r.stdout, (verb, text, m, r.stdout[-400:])
        # a refused step stays visible: the non-zero status lines are printed
        open(out, "w", newline="\n").write("refused: 21 mm\nR1_RC=1\nR1_LAST=0\nR1_DONE\n\n[rc=0]\n")
        r = subprocess.run(["bash", os.path.join(scripts, "r1.sh"), "nudge", "both", "0", "0", "7"],
                           env=_env(R1_PYRUN="bash " + fake, R1_FAKE_OUT=out), capture_output=True, text=True, timeout=120)
        assert "refused: 21 mm" in r.stdout and "R1_RC=1" in r.stdout, r.stdout
    finally:
        U.rmtree(d)


def _nx_text(scripts, verb):
    """the NX-side script of a verb as r1.sh builds it (dry run), without the two header lines."""
    r = subprocess.run(["bash", os.path.join(scripts, "r1.sh")] + verb, env=_env(R1_DRY="1"), capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, (verb, r.stderr)
    lines = r.stdout.split("\n")
    assert lines[0].startswith("source ") and lines[1].startswith("export PYTHONPATH="), lines[:2]
    return "\n".join(lines[2:])


def _run_nx_text(d, scripts, verb, **fake):
    """run that text in a sandbox with stub python / python3 / curl; returns (R1_RC lines, whole output)."""
    bindir = os.path.join(d, "bin")
    os.makedirs(bindir, exist_ok=True)
    for name in ("python", "python3"):
        p = os.path.join(bindir, name)
        open(p, "w", newline="\n").write(STUB)
        os.chmod(p, 0o755)
    p = os.path.join(bindir, "curl")
    open(p, "w", newline="\n").write("#!/usr/bin/env bash\nexit 0\n")
    os.chmod(p, 0o755)
    work = os.path.join(d, "nx")
    os.makedirs(os.path.join(work, "peek"), exist_ok=True)
    body = os.path.join(d, "nx_side.sh")
    open(body, "w", newline="\n").write(_nx_text(scripts, verb))
    env = _env(PATH=bindir + os.pathsep + os.environ.get("PATH", ""), R1D_PKG=os.path.join(d, "nonexistent"),
               R1CTL_HOME=work, R1_PEEK_DIR=os.path.join(work, "peek"), R1D_POV_URL="http://127.0.0.1:9",
               R1D_POV_EVENTS="http://127.0.0.1:9/events")
    env.update(fake)
    r = subprocess.run(["bash", body], env=env, cwd=work, capture_output=True, text=True, timeout=120)
    assert r.returncode in (0, 1), (verb, fake, r.returncode, r.stdout[-600:], r.stderr[-600:])
    return [ln for ln in r.stdout.split("\n") if ln.startswith("R1_RC=")], r.stdout


def test_nx_side_status_lines():
    d = U.tmpdir("r1sh_nx")
    try:
        scripts = _scripts(d)
        # go: the loop prints one status; "AT INSERT" is a success, a missing checkpoint is a failure
        assert _run_nx_text(d, scripts, ["go", "2"])[0] == ["R1_RC=0"]
        assert _run_nx_text(d, scripts, ["go", "2"], FAKE_PY="close")[0] == ["R1_RC=0"]
        assert _run_nx_text(d, scripts, ["go", "2"], FAKE_LAUNCH="refused")[0] == ["R1_RC=1"]
        # park: GO runs the park command and reports its status; already parked is a success; "STOP: ..." is a failure
        assert _run_nx_text(d, scripts, ["park", "0.30"])[0] == ["R1_RC=0"]
        assert _run_nx_text(d, scripts, ["park", "0.30"], FAKE_RC="1")[0] == ["R1_RC=1"]
        assert _run_nx_text(d, scripts, ["park", "0.30"], FAKE_OK="PARKED already (not engaged)")[0] == ["R1_RC=0"]
        assert _run_nx_text(d, scripts, ["park", "0.30"], FAKE_OK="STOP: arms are not at INIT (off by 0.20 rad)")[0] == ["R1_RC=1"]
        # start: every step reports its status; no table distance read = the arms were not raised and the script ends
        assert _run_nx_text(d, scripts, ["start"])[0] == ["R1_RC=0", "R1_RC=0"]
        assert _run_nx_text(d, scripts, ["start"], FAKE_M="0.30")[0] == ["R1_RC=0", "R1_RC=0", "R1_RC=0"]
        assert _run_nx_text(d, scripts, ["start"], FAKE_RC="1")[0][0] == "R1_RC=1"
        rc, out = _run_nx_text(d, scripts, ["start"], FAKE_M="")      # engage ran, then the distance is unknown
        assert rc == ["R1_RC=0", "R1_RC=1"] and "R1_DONE" not in out, (rc, out[-400:])
        # rec-start: a refused or unknown state is a failure (the status query is the `python3 -c` of the gate)
        assert _run_nx_text(d, scripts, ["rec-start", "take_1"], FAKE_PY="False")[0] == ["R1_RC=0"]
        assert _run_nx_text(d, scripts, ["rec-start", "take_1"], FAKE_PY="True")[0] == ["R1_RC=1"]
        assert _run_nx_text(d, scripts, ["rec-start", "take_1"], FAKE_PY="unknown")[0] == ["R1_RC=1"]
    finally:
        U.rmtree(d)


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
