#!/usr/bin/env bash
# r1.sh - the single entry point for every robot command of the r1d-plates-to-counter skill (laptop side).
#   [NOTE_T='标题' NOTE_D='细节'] bash scripts/r1.sh <verb> [args]
#   NX login and robot-side locations: <skill root>/.env (see .env.example); nothing else has to be exported
#   R1_DRY=1 prints the script that would run on the NX and sends nothing (no .env needed)
# Every verb calls the package on the robot (~/r1d_plates/src/r1d_plates, pushed by scripts/deploy.sh) through the
# launchers in bin/ that keep the 2026-11-14 file names (sidepick.py, run2.py, kitchen.py, d4step.py): the dashboard
# stop button ends those. The fixed arguments live here so they cannot be forgotten. Do not add verbs during a recording.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
verb="${1:-help}"; [ $# -gt 0 ] && shift

# robot-side locations (defaults = the 2026-11-14 setup; tilde = the NX login's home)
NX_PKG="${R1_NX_PKG:-~/r1d_plates}"
NX_ENV="${R1_NX_ENV_SH:-~/r1d_s5/env.sh}"
NX_HOME="${R1_NX_R1CTL_HOME:-~/r1ctl}"
NX_PEEK="${R1_NX_PEEK_DIR:-~/r1_survey/peek}"
NX_POV="${R1_NX_POV_URL:-http://127.0.0.1:8099}"
NX_POV_EVENTS="${R1D_POV_EVENTS:-$NX_POV/events}"      # r1d_plates.events posts here (.env may override); the controller's is fixed
PEEK_LOCAL="${R1_PEEK_LOCAL:-$R1_ROOT/peek}"

# 2026-12-21: the robot-side locations go through r1_quote, as scripts/deploy.sh already does. The .env values were
# pasted raw, so a robot-side path with a blank, `;` or `$` was executed by the NX shell. With the default values the
# text is unchanged (r1_quote leaves `~/…` and a plain word as they are), which is why tests/test_r1sh_dry.py's
# byte-for-byte comparison with the 2026-11-14 script still holds.
HDR="source $(r1_quote "$NX_ENV") >/dev/null; unset R1D_ARM_LOWCMD; export R1_NX_ENV_SH=$(r1_quote "$NX_ENV") R1D_PKG=$(r1_quote "$NX_PKG") R1CTL_HOME=$(r1_quote "$NX_HOME") R1_PEEK_DIR=$(r1_quote "$NX_PEEK") R1D_POV_URL=$(r1_quote "$NX_POV") R1D_POV_EVENTS=$(r1_quote "$NX_POV_EVENTS")"
HDR="$HDR"$'\n'"export PYTHONPATH=\$R1D_PKG/src\${PYTHONPATH:+:\$PYTHONPATH}; B=\$R1D_PKG/src/r1d_plates/bin; cd \$R1CTL_HOME"
SNAP='for n in head wrist_left wrist_right; do curl -s --max-time 3 -o $R1_PEEK_DIR/g_$n.jpg $R1D_POV_URL/snap/$n.jpg; done'
NUM='^-?[0-9]+(\.[0-9]+)?$'
# Turn direction (operator 2026-11-14): every turn sweeps the robot's FRONT through the aisle side = its left while it faces
# the pick table. stages.py does this itself when no lateral offset is given: carry = LEFT 90 + LEFT 90, ret = RIGHT 90 +
# RIGHT 90, each quarter verified against the heading (stages.turn_checked). So SIDE is 0: no dog-leg.
SIDE=0

die() { echo "r1.sh: $*" >&2; exit 2; }

note_lines() {   # NX-side lines that post NOTE_T / NOTE_D to the live timeline (they become the subtitles)
  [ -n "${NOTE_T:-}" ] || return 0
  local t d l
  t=$(printf %s "$NOTE_T" | base64 -w0); d=$(printf %s "${NOTE_D:-}" | base64 -w0)
  # 2026-12-21: NOTE_L goes through base64 like the other two. It used to be pasted into the robot-side Python as
  # "${NOTE_L:-ok}", so a quote or a newline in it broke the note with a syntax error (or ended the string early).
  # Nothing in the package or its documents sets NOTE_L; the default text stays "ok".
  l=$(printf %s "${NOTE_L:-ok}" | base64 -w0)
  cat <<EOF
python3 - <<'R1NOTE'
import base64
from r1d_plates.events import ev, ev_flush
ev("进展", base64.b64decode("$t").decode("utf-8", "replace"), base64.b64decode("$d").decode("utf-8", "replace"), base64.b64decode("$l").decode("utf-8", "replace")); ev_flush(2)
R1NOTE
EOF
}

send() {         # $1 = seconds the NX side may take; stdin = NX-side script body. Returns the status of the call:
                 # 0 = the robot ran the command and it reported success; 1 = it failed; 3 = no answer / cut short.
  local t="$1" tmp raw vrc nrc last have
  # Two lines are appended to the NX-side script: R1_LAST is the status of the script's last line, R1_DONE is printed
  # only when the script ran to its end (an early `exit`, a crash or a lost connection leaves it out).
  if [ -n "${R1_DRY:-}" ]; then
    { echo "$HDR"; cat; echo 'echo "R1_LAST=$?"'; echo 'echo R1_DONE'; } | tr -d '\r'
    return 0
  fi
  r1_need_login
  tmp="${TMPDIR:-/tmp}/r1skill_$$_$RANDOM.sh"; raw="${TMPDIR:-/tmp}/r1skill_$$_$RANDOM.out"
  { echo "$HDR"; cat; echo 'echo "R1_LAST=$?"'; echo 'echo R1_DONE'; } | tr -d '\r' > "$tmp"
  # 2026-12-22: the output is still streamed (tee) and the raw text is kept for the status below. Until now the status of
  # this function was the status of the last grep of the pipeline, so every failure on the robot - a refused step, a
  # crashed launcher, a lost connection - still ended with exit 0 and a chain of commands went on.
  timeout $(( t + 90 )) bash "$HERE/nxs.sh" "$tmp" $(( t + 25 )) < /dev/null 2>&1 \
    | tee "$raw" | grep -v "^w s l" | grep -vE '^\[rc=0\][[:space:]]*$|^R1_DONE[[:space:]]*$|^R1_LAST=-?[0-9]+[[:space:]]*$|^R1_RC=0[[:space:]]*$|^[[:space:]]*$'
  rm -f "$tmp"
  # no [rc=...] line at all: nx.py never got to the end, so nothing is known to have run
  case "$(cat "$raw")" in
    *"[rc="*) ;;
    *) rm -f "$raw"; echo "r1.sh: no answer from the robot (timeout, connection, login or MAC check refused) - nothing is known to have run" >&2; return 3 ;;
  esac
  # the command's own status (R1_RC=<n> after each NX-side command): the first non-zero one wins
  vrc=$(sed -n 's/^R1_RC=\(-*[0-9][0-9]*\)[[:space:]]*$/\1/p' "$raw" | grep -v '^0$' | head -1)
  have=$(grep -c '^R1_RC=' "$raw")
  last=$(sed -n 's/^R1_LAST=\(-*[0-9][0-9]*\)[[:space:]]*$/\1/p' "$raw" | tail -1)
  nrc=$(sed -n 's/^\[rc=\(-*[0-9][0-9]*\)\][[:space:]]*$/\1/p' "$raw" | tail -1)
  if [ -n "$vrc" ]; then
    rm -f "$raw"; echo "r1.sh: the command on the robot FAILED (status $vrc) - see the lines above" >&2; return 1
  fi
  # every command reported success: the script still has to have run to its end
  if ! grep -q '^R1_DONE[[:space:]]*$' "$raw"; then
    rm -f "$raw"; echo "r1.sh: the robot-side script did not run to the end (${nrc:-unknown}) - see the lines above" >&2; return 3
  fi
  rm -f "$raw"
  [ -n "$last" ] || last=0
  if [ "$have" != 0 ]; then
    # a motion command: its own status is the R1_RC line, what follows it is the snapshot refresh
    [ "$last" = 0 ] || echo "r1.sh: the command reported success, but the snapshot refresh failed (status $last) - see the lines above" >&2
    return 0
  fi
  # a command without an R1_RC line (status, preflight, rec-*, ctl, note, snap): the status of its last line
  [ "$last" = 0 ] || { echo "r1.sh: the command on the robot FAILED (status $last) - see the lines above" >&2; return 1; }
  return 0
}

peek() {         # copy the three snapshots to the laptop
  [ -n "${R1_DRY:-}" ] && return 0
  r1_need_login
  mkdir -p "$PEEK_LOCAL"
  NX_TIMEOUT=60 r1_pycmd "$HERE/nx_peek.py"
  timeout 90 "${R1_CMD[@]}" "$R1_NX_HOST" "$(r1_path "$PEEK_LOCAL")" < /dev/null 2>&1 \
    | grep -c "^get" | sed 's/^/snapshots fetched: /'
  echo "images: $PEEK_LOCAL/g_head.jpg  g_wrist_left.jpg  g_wrist_right.jpg"
}

run() {          # $1 timeout, rest = NX command lines: post the note, run, refresh and fetch the snapshots
  local t="$1" rc line; shift
  # 2026-12-22: a line that is one command pipeline gets its own status printed on the NX (R1_RC=<n>), so that r1.sh can
  # report whether the command itself succeeded instead of the status of the trailing `tail`. The lines of `go` (a loop)
  # are passed through unchanged - `go` prints its own R1_RC line.
  { note_lines
    for line in "$@"; do
      case "$line" in
        "timeout "[0-9]*" python "*"| tail -"[0-9]*) printf '%s; echo "R1_RC=%s"\n' "$line" '${PIPESTATUS[0]}' ;;
        *) printf '%s\n' "$line" ;;
      esac
    done
    echo "$SNAP"; } | send "$t"; rc=$?
  peek
  return "$rc"     # 2026-12-22: the status of the command, not of the snapshot copy
}

REC_STATUS=$(cat <<'EOF'
python3 - <<'R1REC'
import json, urllib.request
from r1d_plates import paths
r = json.loads(urllib.request.urlopen(paths.POV_URL + "/rec/status", timeout=4).read())
print("REC recording", r.get("recording"), "| name", r.get("name") or r.get("dir"), "| sources",
      {k: (v.get("state"), v.get("fps")) for k, v in (r.get("sources") or {}).items()})
R1REC
EOF
)

case "$verb" in
  preflight)     # read-only: faults, temperatures, battery, controller, perception, recording, code versions
    out=$({ echo 'if pgrep -f "r1ctl(_ff)?[.]py" >/dev/null; then echo "CTL process running"; else echo "CTL NOT RUNNING -> r1.sh ctl"; fi'
            tr -d '\r' < "$HERE/nx_preflight.sh"
            echo 'echo "R1_RC=$?"'          # 2026-12-22: the status of the checks above (a crash is not a pass)
            echo 'echo "== code on the NX"'
            echo "( cd \$R1D_PKG && $CODE_LIST )"
            echo 'ls $R1D_PKG/config/poses.json $R1D_PKG/config/plans/side_blue.json 2>&1 | tr "\n" " "; echo'
          } | send 90); rc=$?
    echo "$out"
    [ -n "${R1_DRY:-}" ] && exit 0
    loc=$(cd "$R1_ROOT" && eval "$CODE_LIST")
    nx=$(echo "$out" | grep -E '^[0-9a-f]{12} [A-Za-z0-9_./-]+$')
    if [ -z "$nx" ]; then echo "CODE CHECK: no file list came back from the NX (deployed? scripts/deploy.sh)"; [ "$rc" != 0 ] || rc=1
    elif [ "$(echo "$nx" | sort)" = "$(echo "$loc" | sort)" ]; then echo "CODE MATCH: NX $NX_PKG = laptop $R1_ROOT"
    else echo "CODE DIFFERS (< NX, > laptop package):"; diff <(echo "$nx" | sort -k2) <(echo "$loc" | sort -k2) | grep '^[<>]'; [ "$rc" != 0 ] || rc=1; fi
    # 2026-12-22: exit status = the robot answered and every check passed (0), the checks failed / no answer (non-zero)
    exit "$rc"
    ;;
  ctl)           # start the controller if no controller process exists (never a second one)
    { tr -d '\r' < "$HERE/start_controller.sh"
      cat <<'EOF'
python3 - <<'R1CTL'
from r1d_plates import client as r1c
s = r1c.R1C().state()
print("CTL ok", s["ok"], "| active", s["active"], "| lowstate age", s["ls_age"], "| elbows", round(s["q"]["left"][3], 2), round(s["q"]["right"][3], 2))
R1CTL
EOF
    } | send 60; exit $?
    ;;
  rec-start)     # rec-start LABEL - starts ONE take; refuses to start a second one
    lab="${1:-}"; [[ "$lab" =~ ^[A-Za-z0-9_]+$ ]] || die "rec-start LABEL (letters, digits, _)"
    # 2026-12-21: fail closed, like scripts/deploy.sh of this package and the meeting-room package. The old guard was
    # one text match (`"recording": *true`), so a status query that FAILED (service down, timeout, an error page, or
    # Python's capital `True`) fell into the "not recording" branch and a second take was started blind - measured with
    # a stub dashboard: `recording: true` refused, and so did nothing, but "True", an empty answer and an error page
    # all reached /rec/start. Now the answer must be readable JSON whose `recording` is the boolean false.
    # The NX-side text is a fixed heredoc (the label is substituted with sed), so tests/test_r1sh_dry.py's byte-for-byte
    # comparison with the 2026-11-14 script is updated for it: see REC_START_OLD / REC_START_NEW there.
    { cat <<'EOF' | sed "s/label=LABEL/label=$lab/"
rec=$(curl -s -f --max-time 5 "$R1D_POV_URL/rec/status" 2>/dev/null | python3 -c 'import json, sys
try:
    v = json.loads(sys.stdin.read()).get("recording")
    print(v if isinstance(v, bool) else "unknown")     # only the JSON boolean counts
except Exception:
    print("unknown")' 2>/dev/null)
case "$rec" in
  False) curl -s --max-time 8 "$R1D_POV_URL/rec/start?label=LABEL"; echo; sleep 3; echo R1_RC=0 ;;
  True)  echo "ALREADY RECORDING - not starting a second take"; echo R1_RC=1 ;;
  *)     echo "REC STATUS UNKNOWN: $R1D_POV_URL/rec/status did not answer with a readable JSON state - NOT starting a take (check the camera snapshot service on the robot, then rec-status)"; echo R1_RC=1 ;;
esac
EOF
      echo "$REC_STATUS"
    } | send 40; rc=$?
    [ -n "${R1_DRY:-}" ] || { echo "third-person camera (laptop):"; curl -s --max-time 4 "${R1_EXTCAM_URL:-http://localhost:8098}/state" | head -c 400; echo; }
    exit "$rc"
    ;;
  rec-status)    # is a take running, which sources
    echo "$REC_STATUS" | send 30; exit $? ;;
  rec-stop)      # stop the take - only at the very end
    { echo 'curl -s --max-time 8 $R1D_POV_URL/rec/stop; echo'; echo "$REC_STATUS"; } | send 40; exit $? ;;
  start)         # reset yesterday's state, engage from the hanging pose, back off to >= 30 cm if needed, arms to INIT
    { note_lines; cat <<'EOF'
python3 - <<'R1RESET'
import json, os, shutil, time
from r1d_plates import client as r1c, paths
H = paths.R1CTL_HOME + "/"
if r1c.R1C().state()["active"]:
    print("already engaged - state files kept")
else:
    stamp = time.strftime("%m%d_%H%M%S")
    for f in ("sidepick_state.json", "kitchen_state.json"):      # yesterday's scene state must not be reused
        if os.path.exists(H + f):
            shutil.copy(H + f, H + f + ".bak_" + stamp)
        json.dump({}, open(H + f, "w"))
    for f in ("skill.json", "run2_ref.json"):                    # learned start values of unknown origin: set aside
        if os.path.exists(H + f):
            os.replace(H + f, H + f + ".bak_" + stamp)
    print("state files reset, backups *.bak_" + stamp)
R1RESET
timeout 70 python $B/d4step.py engage 0.60 2>&1 | grep -vE "^EV" | tail -5; echo "R1_RC=${PIPESTATUS[0]}"
M=$(python - <<'R1GAP' 2>/dev/null | tail -1
from r1d_plates import guard as GD
c = GD.Safe().c
g = GD.load_desk(c)[0].base_gap() if c.state()["active"] else 9.0
print("%.2f" % max(0.0, min(0.40 - g, 0.38)) if g < 0.32 else "0")
R1GAP
)
echo "back-off needed before raising the arms: ${M:-unknown} m"
if [ -z "$M" ]; then echo "STOP: could not read the table distance - arms NOT raised"; echo R1_RC=1; exit 1; fi
if [ "$M" != "0" ]; then timeout 70 python $B/d4step.py back $M 2>&1 | grep -vE "^EV" | tail -3; echo "R1_RC=${PIPESTATUS[0]}"; fi
timeout 100 python $B/d4step.py init 530 2>&1 | grep -vE "^EV" | tail -4; echo "R1_RC=${PIPESTATUS[0]}"
EOF
      echo "$SNAP"; } | send 280; rc=$?; peek; exit "$rc" ;;
  look)          # plates and table edge as perception sees them now
    run 80 "timeout 60 python \$B/sidepick.py look 2>&1 | grep -vE '^EV' | tail -8" ;;
  dock)          # dock blue|pink|purple - sidestep if needed, approach, load the grasp session (hands start wide)
    c="${1:-}"; [[ "$c" =~ ^(blue|pink|purple)$ ]] || die "dock blue|pink|purple"
    run 330 "timeout 300 python \$B/run2.py dock $c 2>&1 | grep -vE '^EV' | tail -8" ;;
  go)            # go [1|2] - advance one or two checkpoints (ready, above, pre, insert); never closes the jaws
    n="${1:-1}"; [[ "$n" =~ ^[12]$ ]] || die "go 1|2"
    run 230 \
      'rc=0' \
      'nxt() { python3 -c "import json;st=json.load(open(\"sidepick_state.json\"));print(json.load(open(st[\"plan\"]))[\"waypoints\"][st[\"i\"]][\"name\"])" 2>/dev/null; }' \
      "for i in \$(seq 1 $n); do" \
      '  if [ "$(nxt)" = "close" ]; then echo "AT INSERT - the next step closes the jaws: use  r1.sh grasp"; break; fi' \
      '  o=$(timeout 100 python $B/sidepick.py go 2>&1 | grep -vE "^EV" | tail -3); echo "$o"' \
      '  echo "$o" | grep -q "^CHECKPOINT" || { echo "STOPPED - no checkpoint reached"; rc=1; break; }' \
      'done' \
      'echo "R1_RC=$rc"' ;;
  nudge)         # nudge left|right|both DX DY DZ - mm, torso frame (X forward, Y left, Z up), each within 20
    s="${1:-}"; [[ "$s" =~ ^(left|right|both)$ ]] || die "nudge left|right|both DX DY DZ (mm; X forward, Y left, Z up)"
    for v in "${2:-}" "${3:-}" "${4:-}"; do [[ "$v" =~ $NUM ]] || die "nudge: three numbers in mm"; done
    run 70 "timeout 45 python \$B/sidepick.py nudge $s $2 $3 $4 2>&1 | grep -vE '^EV' | tail -2" ;;
  grasp)         # close -> stop if empty -> lift 3 cm -> pull the plate 9 cm toward the body -> plan the carry
    run 270 "timeout 240 python \$B/run2.py grasp 2>&1 | grep -vE '^EV' | tail -8" ;;
  carry)         # lift, waist 0, back to mid-aisle, turn 90 + 90 (left by default, the other way if that will not turn; each checked), square up on the counter edge, first leg toward the counter, STOP
    run 290 "timeout 260 python \$B/run2.py carry --side $SIDE 2>&1 | grep -vE '^EV' | tail -13" ;;
  leg)           # leg D - one small base step at the counter, true metres, + forward, at most 0.12
    d="${1:-}"; [[ "$d" =~ $NUM ]] || die "leg D (metres, + forward, |D| <= 0.12)"
    run 80 "timeout 60 python \$B/run2.py leg $d 2>&1 | grep -vE '^EV' | tail -3" ;;
  shift)         # shift DX DY - move the held plate with both hands, metres, torso frame (Y + = left), at most 0.06 each per call; may be repeated
    for v in "${1:-}" "${2:-}"; do [[ "$v" =~ $NUM ]] || die "shift DX DY (metres; X forward, Y left; each <= 0.06)"; done
    run 90 "timeout 60 python \$B/kitchen.py shift --by=$1,$2 2>&1 | grep -vE '^EV' | tail -3" ;;
  waist)         # waist RAD - turn the waist to RAD (rad, + = left, 0 = straight, within 1.0): swings the held plate sideways at the counter; place straightens it afterwards
    w="${1:-}"; [[ "$w" =~ $NUM ]] || die "waist RAD (rad, + = left, 0 = straight)"
    run 90 "timeout 60 python \$B/kitchen.py waist --to=$w 2>&1 | grep -vE '^EV' | tail -3" ;;
  place)          # lower onto the counter, open, hands out level, back off 15 cm, arms to INIT
    run 230 "timeout 200 python \$B/kitchen.py place --target counter 2>&1 | grep -vE '^EV' | tail -6" ;;
  ret)           # back to mid-aisle, turn 90 + 90 (right by default, the other way if that will not turn; each checked) back to the pick table, lift to travel height
    run 250 "timeout 220 python \$B/run2.py ret --side $SIDE 2>&1 | grep -vE '^EV' | tail -7" ;;
  abort)         # open the jaws, back the hands out along the approach, up, arms to INIT
    run 120 "timeout 90 python \$B/sidepick.py abort 2>&1 | grep -vE '^EV' | tail -3" ;;
  park)          # park [M] - back off M metres (default 0.30; 0 = stay), lower the arms to the hanging pose, stop torque
    # the regex is the 2026-11-14 one on purpose (no upper limit here): the limit 0..0.38 m is enforced on the robot by
    # r1d_plates.startpark (PARK_MAX), which refuses to back off further than the aisle was checked.
    a="${1:-0.30}"; [[ "$a" =~ ^0(\.[0-9]+)?$ ]] || die "park [metres to back off first, 0..0.38]"
    { note_lines; cat <<'EOF'
OK=$(python3 - <<'R1CHK' | tail -1
import json
from r1d_plates import client as r1c, paths
s = r1c.R1C().state()
try:
    sp = json.load(open(paths.SIDEPICK_STATE))
except Exception:
    sp = {}
init = json.load(open(paths.POSES_FILE))
gl, gr = s["q"]["grip_left"][0], s["q"]["grip_right"][0]
dev = max(abs(a - b) for k in ("left", "right") for a, b in zip(s["q"][k], init["init_" + k]))
if not s["active"]:
    print("PARKED already (not engaged)")
elif sp.get("holding") or 0.58 < gl < 1.0 or 0.58 < gr < 1.0:
    print("STOP: a plate is in the hands (grips %.2f / %.2f) - the operator must hold it first, then abort, then park" % (gl, gr))
elif dev > 0.05:
    print("STOP: arms are not at INIT (off by %.2f rad) - run abort first, then park" % dev)
else:
    print("GO")
R1CHK
)
echo "$OK"
EOF
      echo "case \"\$OK\" in GO) timeout 100 python \$B/d4step.py park $a 2>&1 | grep -vE '^EV' | tail -3; echo \"R1_RC=\${PIPESTATUS[0]}\" ;; \"PARKED already\"*) echo R1_RC=0 ;; *) echo R1_RC=1 ;; esac"
      echo "$SNAP"; } | send 150; rc=$?; peek; exit "$rc" ;;
  note)          # NOTE_T='标题' NOTE_D='细节' r1.sh note - narration only
    [ -n "${NOTE_T:-}" ] || die "note: set NOTE_T (and NOTE_D)"
    { note_lines; echo 'echo "R1_RC=$?"'; echo 'echo NOTE POSTED'; } | send 30; exit $? ;;
  snap)          # fresh snapshots only
    { echo "$SNAP"; echo 'echo "R1_RC=$?"'; echo 'echo SNAP DONE'; } | send 30; rc=$?; peek; exit "$rc" ;;
  status)        # where the robot and the task state are
    cat <<'EOF' | send 30
python3 - <<'R1ST'
import json
from r1d_plates import client as r1c, paths
def jl(f):
    try:
        return json.load(open(f))
    except Exception:
        return {}
s = r1c.R1C().state(); sp = jl(paths.SIDEPICK_STATE); ks = jl(paths.KITCHEN_STATE)
try:
    nxt = json.load(open(sp["plan"]))["waypoints"][sp["i"]]["name"]
except Exception:
    nxt = None
print("robot: active", s["active"], "| lift", round(s["height"]), "| waist", [round(v, 2) for v in s["q"]["waist"]],
      "| grips", s["q"]["grip_left"], s["q"]["grip_right"])
print("pick: docked", sp.get("docked"), "| next waypoint", nxt, "| holding", sp.get("holding"), "| carried", sp.get("carried"),
      "| nudge mm", {k: [round(1000 * x) for x in v] for k, v in (sp.get("nudge") or {}).items()})
print("counter: carried", bool(ks.get("carry")), "| place", (ks.get("place") or {}).get("phase"), "| plan ok", (ks.get("plan") or {}).get("ok"))
R1ST
EOF
    exit $?
    ;;
  # help (and no argument at all): the verb list, exit 0. No comment on the next line on purpose: the list is built
  # from the commented verbs and must stay the 2026-11-14 one.
  help)
    grep -E '^  [a-z-]+\) +#' "$0" | sed -E 's/^  ([a-z-]+)\) +# */\1  -  /'
    ;;
  *)              # an unknown verb must stop a chain of commands: same list, on stderr, exit 2
    grep -E '^  [a-z-]+\) +#' "$0" | sed -E 's/^  ([a-z-]+)\) +# */\1  -  /' >&2
    die "unknown verb '$verb' - see the list above (r1.sh help)"
    ;;
esac
