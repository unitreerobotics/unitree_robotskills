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
PEEK_LOCAL="${R1_PEEK_LOCAL:-$R1_ROOT/peek}"

HDR="source $NX_ENV >/dev/null; unset R1D_ARM_LOWCMD; export R1_NX_ENV_SH=$NX_ENV R1D_PKG=$NX_PKG R1CTL_HOME=$NX_HOME R1_PEEK_DIR=$NX_PEEK R1D_POV_URL=$NX_POV"
HDR="$HDR"$'\n''export PYTHONPATH=$R1D_PKG/src${PYTHONPATH:+:$PYTHONPATH}; B=$R1D_PKG/src/r1d_plates/bin; cd $R1CTL_HOME'
SNAP='for n in head wrist_left wrist_right; do curl -s --max-time 3 -o $R1_PEEK_DIR/g_$n.jpg $R1D_POV_URL/snap/$n.jpg; done'
NUM='^-?[0-9]+(\.[0-9]+)?$'
# Turn direction (operator 2026-11-14): every turn sweeps the robot's FRONT through the aisle side = its left while it faces
# the pick table. stages.py does this itself when no lateral offset is given: carry = LEFT 90 + LEFT 90, ret = RIGHT 90 +
# RIGHT 90, each quarter verified against the heading (stages.turn_checked). So SIDE is 0: no dog-leg.
SIDE=0

die() { echo "r1.sh: $*" >&2; exit 2; }

note_lines() {   # NX-side lines that post NOTE_T / NOTE_D to the live timeline (they become the subtitles)
  [ -n "${NOTE_T:-}" ] || return 0
  local t d
  t=$(printf %s "$NOTE_T" | base64 -w0); d=$(printf %s "${NOTE_D:-}" | base64 -w0)
  cat <<EOF
python3 - <<'R1NOTE'
import base64
from r1d_plates.events import ev, ev_flush
ev("进展", base64.b64decode("$t").decode("utf-8", "replace"), base64.b64decode("$d").decode("utf-8", "replace"), "${NOTE_L:-ok}"); ev_flush(2)
R1NOTE
EOF
}

send() {         # $1 = seconds the NX side may take; stdin = NX-side script body
  local t="$1" tmp="${TMPDIR:-/tmp}/r1skill_$$_$RANDOM.sh"
  { echo "$HDR"; cat; } | tr -d '\r' > "$tmp"
  if [ -n "${R1_DRY:-}" ]; then cat "$tmp"; rm -f "$tmp"; return 0; fi
  r1_need_login
  timeout $(( t + 90 )) bash "$HERE/nxs.sh" "$tmp" $(( t + 25 )) < /dev/null 2>&1 \
    | grep -v "^w s l" | grep -vE '^\[rc=0\]$|^[[:space:]]*$'
  rm -f "$tmp"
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
  local t="$1"; shift
  { note_lines; printf '%s\n' "$@"; echo "$SNAP"; } | send "$t"
  peek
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
            echo 'echo "== code on the NX"'
            echo "( cd \$R1D_PKG && $CODE_LIST )"
            echo 'ls $R1D_PKG/config/poses.json $R1D_PKG/config/plans/side_blue.json 2>&1 | tr "\n" " "; echo'
          } | send 90)
    echo "$out"
    [ -n "${R1_DRY:-}" ] && exit 0
    loc=$(cd "$R1_ROOT" && eval "$CODE_LIST")
    nx=$(echo "$out" | grep -E '^[0-9a-f]{12} [A-Za-z0-9_./-]+$')
    if [ -z "$nx" ]; then echo "CODE CHECK: no file list came back from the NX (deployed? scripts/deploy.sh)"
    elif [ "$(echo "$nx" | sort)" = "$(echo "$loc" | sort)" ]; then echo "CODE MATCH: NX $NX_PKG = laptop $R1_ROOT"
    else echo "CODE DIFFERS (< NX, > laptop package):"; diff <(echo "$nx" | sort -k2) <(echo "$loc" | sort -k2) | grep '^[<>]'; fi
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
    } | send 60
    ;;
  rec-start)     # rec-start LABEL - starts ONE take; refuses to start a second one
    lab="${1:-}"; [[ "$lab" =~ ^[A-Za-z0-9_]+$ ]] || die "rec-start LABEL (letters, digits, _)"
    { echo 'if curl -s --max-time 5 $R1D_POV_URL/rec/status | grep -q "\"recording\": *true"; then echo "ALREADY RECORDING - not starting a second take"; else'
      echo "  curl -s --max-time 8 \"\$R1D_POV_URL/rec/start?label=$lab\"; echo; sleep 3"
      echo 'fi'
      echo "$REC_STATUS"
    } | send 40
    [ -n "${R1_DRY:-}" ] || { echo "third-person camera (laptop):"; curl -s --max-time 4 "${R1_EXTCAM_URL:-http://localhost:8098}/state" | head -c 400; echo; }
    ;;
  rec-status)    # is a take running, which sources
    echo "$REC_STATUS" | send 30 ;;
  rec-stop)      # stop the take - only at the very end
    { echo 'curl -s --max-time 8 $R1D_POV_URL/rec/stop; echo'; echo "$REC_STATUS"; } | send 40 ;;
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
timeout 70 python $B/d4step.py engage 0.60 2>&1 | grep -vE "^EV" | tail -5
M=$(python - <<'R1GAP' 2>/dev/null | tail -1
from r1d_plates import guard as GD
c = GD.Safe().c
g = GD.load_desk(c)[0].base_gap() if c.state()["active"] else 9.0
print("%.2f" % max(0.0, min(0.40 - g, 0.38)) if g < 0.32 else "0")
R1GAP
)
echo "back-off needed before raising the arms: ${M:-unknown} m"
if [ -z "$M" ]; then echo "STOP: could not read the table distance - arms NOT raised"; exit 0; fi
if [ "$M" != "0" ]; then timeout 70 python $B/d4step.py back $M 2>&1 | grep -vE "^EV" | tail -3; fi
timeout 100 python $B/d4step.py init 530 2>&1 | grep -vE "^EV" | tail -4
EOF
      echo "$SNAP"; } | send 280; peek ;;
  look)          # plates and table edge as perception sees them now
    run 80 "timeout 60 python \$B/sidepick.py look 2>&1 | grep -vE '^EV' | tail -8" ;;
  dock)          # dock blue|pink|purple - sidestep if needed, approach, load the grasp session (hands start wide)
    c="${1:-}"; [[ "$c" =~ ^(blue|pink|purple)$ ]] || die "dock blue|pink|purple"
    run 330 "timeout 300 python \$B/run2.py dock $c 2>&1 | grep -vE '^EV' | tail -8" ;;
  go)            # go [1|2] - advance one or two checkpoints (ready, above, pre, insert); never closes the jaws
    n="${1:-1}"; [[ "$n" =~ ^[12]$ ]] || die "go 1|2"
    run 230 \
      'nxt() { python3 -c "import json;st=json.load(open(\"sidepick_state.json\"));print(json.load(open(st[\"plan\"]))[\"waypoints\"][st[\"i\"]][\"name\"])" 2>/dev/null; }' \
      "for i in \$(seq 1 $n); do" \
      '  if [ "$(nxt)" = "close" ]; then echo "AT INSERT - the next step closes the jaws: use  r1.sh grasp"; break; fi' \
      '  o=$(timeout 100 python $B/sidepick.py go 2>&1 | grep -vE "^EV" | tail -3); echo "$o"' \
      '  echo "$o" | grep -q "^CHECKPOINT" || { echo "STOPPED - no checkpoint reached"; break; }' \
      'done' ;;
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
  side)          # side D - move the BASE sideways D metres with the plate held at the counter (+ = left, 0.03..0.60): back to mid-aisle, turn toward that side, drive forward, turn back, square up, approach again
    d="${1:-}"; [[ "$d" =~ $NUM ]] || die "side D (metres, + = left when facing the counter)"
    run 290 "timeout 260 python \$B/run2.py side $d 2>&1 | grep -vE '^EV' | tail -13" ;;
  turn)          # turn RAD - small in-place heading correction (rad, + = left, 0.02..0.40), e.g. to stand square to a table; checked against the heading
    a="${1:-}"; [[ "$a" =~ $NUM ]] || die "turn RAD (rad, + = left, 0.02..0.40)"
    run 90 "timeout 60 python \$B/run2.py turn $a 2>&1 | grep -vE '^EV' | tail -3" ;;
  head)          # head PITCH YAW - turn the head to look around (rad; pitch + = down, yaw + = left; usual: 0.35 0 at the pick table, 0.30 0 at the counter), then fresh snapshots
    for v in "${1:-}" "${2:-}"; do [[ "$v" =~ $NUM ]] || die "head PITCH YAW (rad; pitch + = down, yaw + = left)"; done
    run 70 "timeout 45 python \$B/d4step.py head $1 $2 2>&1 | grep -vE '^EV' | tail -2" ;;
  place)         # lower onto the counter, open, hands out level, back off 15 cm, arms to INIT
    run 230 "timeout 200 python \$B/kitchen.py place --target counter 2>&1 | grep -vE '^EV' | tail -6" ;;
  ret)           # back to mid-aisle, turn 90 + 90 (right by default, the other way if that will not turn; each checked) back to the pick table, lift to travel height
    run 250 "timeout 220 python \$B/run2.py ret --side $SIDE 2>&1 | grep -vE '^EV' | tail -7" ;;
  abort)         # open the jaws, back the hands out along the approach, up, arms to INIT
    run 120 "timeout 90 python \$B/sidepick.py abort 2>&1 | grep -vE '^EV' | tail -3" ;;
  park)          # park [M] - back off M metres (default 0.30; 0 = stay), lower the arms to the hanging pose, stop torque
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
      echo "if [ \"\$OK\" = GO ]; then timeout 100 python \$B/d4step.py park $a 2>&1 | grep -vE '^EV' | tail -3; fi"
      echo "$SNAP"; } | send 150; peek ;;
  note)          # NOTE_T='标题' NOTE_D='细节' r1.sh note - narration only
    [ -n "${NOTE_T:-}" ] || die "note: set NOTE_T (and NOTE_D)"
    { note_lines; echo 'echo NOTE POSTED'; } | send 30 ;;
  snap)          # fresh snapshots only
    { echo "$SNAP"; echo 'echo SNAP DONE'; } | send 30; peek ;;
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
    ;;
  *)
    grep -E '^  [a-z-]+\) +#' "$0" | sed -E 's/^  ([a-z-]+)\) +# */\1  -  /'
    ;;
esac
