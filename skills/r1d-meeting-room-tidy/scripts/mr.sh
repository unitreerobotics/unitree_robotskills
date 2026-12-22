#!/usr/bin/env bash
# mr.sh - the single entry point for every robot command of the r1d-meeting-room-tidy skill (laptop side).
#   bash scripts/mr.sh <verb> [args]        robot verbs: `mr.sh help` lists them. They run src/mr.py on the robot
#                                           through src/d4run.py, which ends a verb at once when a stop is sent to the controller
#   bash scripts/mr.sh dry <verb> [args]    walk through a verb without sending any motion (plans and reach tests are real)
#   bash scripts/mr.sh preflight | ctl | rec-start LABEL | rec-status | rec-stop | stats | pics | stop
#   bash scripts/mr.sh room [use NAME|new NAME|save NAME]   which saved site is on the robot; the package ships none:
#                                           `new NAME` opens an empty site of your own (then map it, see references/mapping.md),
#                                           `save NAME` keeps the one on the robot, `use NAME` puts a saved one there
#   bash scripts/mr.sh keep NAME [PICTURE]  copy peek/PICTURE.jpg (default view) to peek/keep/<MMDD>_<HHMM>_NAME.jpg
# After every verb the pictures the robot left in $R1_NX_MR_HOME/peek are copied to <skill root>/peek/.
# NX login, robot-side locations and the Python runner: <skill root>/.env (see .env.example). Nothing has to be exported.
# MR_WHO=<name> says who sends the command (written to runs/cmd_live.log; the watcher reads it).
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
MRF_URL="${MRF_URL:-http://127.0.0.1:${MRF_PORT:-8094}}"
MRD_URL="${MRD_URL:-http://127.0.0.1:${MRD_PORT:-8096}}"
verb="${1:-help}"; [ $# -gt 0 ] && shift

# ---- FAST PATH (2026-12-01; operator: "把传输链路和命令延时这种压缩到极致"). With MR_FAST=1 a robot verb (also `dry VERB`) is
# ONE request to scripts/mrf.py: that service runs the verb exactly as the code below does, fetches the pictures that
# changed and writes the cmd_live.log line - so this script starts a single program (curl) instead of about twenty.
# Only when the service is not there at all (curl cannot connect: exit 7) does the command go the plain way below; any
# other outcome means it was, or may have been, sent, and it is never sent twice. Switched on for every session by the
# file runs/fast_on (touch it once the fast path has been checked against the robot: `MR_FAST=1 mr.sh status` must print
# what `MR_FAST=0 mr.sh status` prints; rm it to go back). MR_FAST=1 / MR_FAST=0 force it on / off for one call.
if [ "${MR_FAST:-}" = 1 ] || { [ "${MR_FAST:-}" != 0 ] && [ -e "$R1_ROOT/runs/fast_on" ]; }; then
  case "$verb" in
    preflight|ctl|rec-start|rec-status|rec-stop|push|pics|stats|room|keep|stop|help|-h|"") ;;
    *) body="${MR_WHO:-main}"$'\n'"$verb"; for a in "$@"; do body+=$'\n'"$a"; done
       curl -s -m 700 --data-binary @- "$MRF_URL/verb" <<< "$body"
       [ $? -ne 7 ] && exit 0 ;;
  esac
fi

die() { echo "mr.sh: $*" >&2; exit 2; }

mrd_up() {        # is the connection keeper answering for this robot?  (asked once per call of mr.sh, before the verb runs,
  # so that the pipelines - which run in sub-shells - all see the same answer)
  if [ -z "${MRD_UP:-}" ]; then
    if curl -s -m 2 "$MRD_URL/ping" 2>/dev/null | tr -d '\r' | grep -qx "mrd ok ${R1_NX_HOST:-}"; then MRD_UP=1; else MRD_UP=0; fi
  fi
  [ "$MRD_UP" = 1 ]
}

send() {          # $1 = seconds the NX side may take; stdin = NX-side script body
  local t="$1" tmp="${TMPDIR:-/tmp}/mrskill_$$_$RANDOM.sh"
  { r1_hdr; cat; } | tr -d '\r' > "$tmp"
  if mrd_up; then   # one ssh connection kept open by scripts/mrd.py
    curl -s -m $(( t + 90 )) --data-binary @"$tmp" "$MRD_URL/run?t=$(( t + 25 ))" 2>&1 \
      | grep -vE '^\[rc=[0-9]+\]$|^[[:space:]]*$'
  else
    timeout $(( t + 90 )) bash "$HERE/nxs.sh" "$tmp" $(( t + 25 )) < /dev/null 2>&1 \
      | grep -vE '^\[rc=[0-9]+\]$|^[[:space:]]*$'
  fi
  rm -f "$tmp"
}

pics() {          # copy the robot's pictures to the laptop
  mkdir -p "$R1_ROOT/peek"
  if mrd_up; then   # only the pictures that changed since the last copy
    curl -s -m 90 "$MRD_URL/pics?dst=peek" 2>&1 | grep -c "^get" | sed 's/^/pictures copied: /'
  else
    NX_TIMEOUT=90 r1_pycmd "$HERE/nx_get.py"
    timeout 90 "${R1_CMD[@]}" "$R1_NX_HOST" "$(r1_nxrel "$R1_NX_MR_HOME")/peek/*.jpg" "$(r1_path "$R1_ROOT/peek")" < /dev/null 2>&1 | grep -c "^get" | sed 's/^/pictures copied: /'
  fi
  echo "pictures: $R1_ROOT/peek/  (head view scan_top scan_zoom scan_cam floor_top search check inspect_* gather grasp into sw_deep wrist_* door_down door_push door_pushed door_swept door_pull door_grip door_latch way_ahead way_out way2_ahead way2_out map stops)"
}

q() { local s="" a t; for a in "$@"; do t="${a//\'/\'\\\'\'}"; s="$s '$t'"; done; printf %s "$s"; }
# 2026-12-21: the escape is done with bash parameter substitution. The old form piped the value through
# `sed "s/'/'\\''/g"`, which inside the double quotes ends up as `s/'/'\''/g` - the replacement was empty, so
# `O'Brien` came out as `'O'''Brien'` and the NX shell saw an unterminated quote.

# the recording state of the camera snapshot service, as the robot sees it (one line)
REC_STATUS=$(cat <<'XEOF'
python3 - <<'MRREC'
import json, os, urllib.request
r = json.loads(urllib.request.urlopen(os.environ.get("R1D_POV_URL", "http://127.0.0.1:8099") + "/rec/status", timeout=4).read())
print("REC recording", r.get("recording"), "| name", r.get("name") or r.get("dir"), "| sources",
      {k: (v.get("state"), v.get("fps")) for k, v in (r.get("sources") or {}).items()})
MRREC
XEOF
)

# every call leaves a mark: scripts/watch_job.sh takes "the agent is alive" from it (also for verbs that write no log line)
WHOF="${MR_WHO:-main}"; WHOF="${WHOF//[^A-Za-z0-9_]/_}"
mkdir -p "$R1_ROOT/runs" && : > "$R1_ROOT/runs/cmd_seen_$WHOF"
case "$verb" in help|-h|""|keep|room|stop|rec-start|rec-status|rec-stop) ;; *) mrd_up ;; esac

case "$verb" in
  preflight)      # read-only: controller, faults, temperatures, battery, camera snapshot service, code on the robot = code on the laptop
    out=$({ cat <<'XEOF'
if pgrep -f "r1ctl(_ff)?[.]py" >/dev/null; then echo "CTL process running"; else echo "CTL NOT RUNNING -> mr.sh ctl"; fi
python3 - <<'MRPRE'
import os, sys, json
sys.path.insert(0, os.environ["R1D_PKG"] + "/src")
try:
    import r1c
    s = r1c.R1C().state()
    bad = {g: v for g, v in s["motorstate"].items() if any(int(x) != 0 for x in v)}
    print("FAULTS", bad or "[]", "| active", s["active"], "| lift %.0f" % s["height"], "| lowstate age", s["ls_age"])
except Exception as e:
    print("CTL NOT ANSWERING:", e)
MRPRE
tp=$(python "$R1D_PKG/src/temps.py" 2>/dev/null | tail -3); [ -n "$tp" ] && echo "$tp" || echo "TEMPS unavailable"
ls "$R1D_MR_HOME/data/map.npz" >/dev/null 2>&1 && echo "map present" || echo "NO MAP on the robot -> the package ships no site: open your own with 'mr.sh room new NAME' and map it (references/mapping.md), or put a saved one there with 'mr.sh room use NAME'"
ls "$R1D_PKG/src/mr.py" >/dev/null 2>&1 || echo "PACKAGE NOT ON THE ROBOT -> bash scripts/deploy.sh"
ls "$R1D_MR_HOME/data/seeds_left_v1.npz" >/dev/null 2>&1 && echo "posture table present" || echo "posture table missing (the first reach test builds it, about 1 min)"
echo "== camera snapshot service (head / wrist pictures, and the recording state the moving verbs check)"
sc=$(curl -s -o /dev/null -m 6 -w '%{http_code}' "$R1D_POV_URL/snap/head.jpg" 2>/dev/null)
case "$sc" in
  200) echo "SNAP ok: $R1D_POV_URL answers /snap/head.jpg" ;;
  503) echo "SNAP service answers but has no head frame yet - check the cameras on the robot" ;;
  *) echo "SNAP NOT ANSWERING: $R1D_POV_URL/snap/head.jpg (HTTP ${sc:-none}) - view / pick / door pictures need this service" ;;
esac
# the grasp pictures come from the wrist cameras (src/mr.py asks for wrist_<side>_raw): probe one of them the same way
sc=$(curl -s -o /dev/null -m 6 -w '%{http_code}' "$R1D_POV_URL/snap/wrist_left_raw.jpg" 2>/dev/null)
case "$sc" in
  200) echo "SNAP ok: $R1D_POV_URL answers /snap/wrist_left_raw.jpg" ;;
  503) echo "SNAP service answers but has no wrist frame yet - check the wrist cameras on the robot" ;;
  *) echo "SNAP NOT ANSWERING: $R1D_POV_URL/snap/wrist_left_raw.jpg (HTTP ${sc:-none}) - pick / into / door pictures need this service" ;;
esac
# mrlib.need_rec() refuses the verbs that move while no recording is running (MR_NO_REC=1 on the robot side skips it)
rc=$(curl -s -m 6 "$R1D_POV_URL/rec/status" 2>/dev/null | python3 -c 'import json,sys; print(json.load(sys.stdin).get("recording"))' 2>/dev/null)
case "$rc" in
  True) echo "REC ok: a recording is running" ;;
  False) echo "REC NOT RUNNING: start a recording on the camera snapshot service - the verbs that move refuse until then (RECORDING NOT RUNNING - refusing to move the robot)" ;;
  *) echo "REC UNKNOWN: $R1D_POV_URL/rec/status did not answer - the moving verbs will refuse (RECORDING NOT RUNNING - dashboard not reachable)" ;;
esac
echo "== code on the NX"
# the hash is written with letters only, so that a masked login password can never turn it into a number
cd "$R1D_PKG" && find src -maxdepth 2 -type f \( -name "*.py" -o -name "*.json" -o -name "*.urdf" \) ! -path "*/__pycache__/*" | LC_ALL=C sort | while read -r f; do echo "$(tr -d "\r" < "$f" | sha256sum | cut -c1-12 | tr 0-9 g-p) ${f#src/}"; done
XEOF
      } | send 90)
    echo "$out"
    loc=$(cd "$R1_ROOT" && eval "$CODE_LIST")
    nx=$(echo "$out" | grep -E '^[a-p]{12} [A-Za-z0-9_./-]+$')
    if [ -z "$nx" ]; then echo "CANNOT REACH THE ROBOT (no answer to the code check) - not a code difference, do NOT deploy; check .env (R1_NX_HOST)"; rc=1
    elif [ "$(echo "$nx" | sort)" = "$(echo "$loc" | sort)" ]; then echo "CODE MATCH"; else echo "CODE DIFFERS -> bash scripts/deploy.sh"; rc=1; fi
    if mrd_up; then echo "MRD ok (connection kept open: fast commands)"; else echo "MRD not running: commands still work, each about 6 s slower and each picture copy 12 s slower -> bash scripts/mrd_start.sh"; fi
    # 2026-12-21: the two lines above printed a verdict but the case arm ended 0 either way, so a caller that reads the
    # exit status (a setup script: `mr.sh preflight && deploy.sh`) went on after "CANNOT REACH THE ROBOT" / "CODE DIFFERS"
    exit "${rc:-0}" ;;
  ctl)            # start the controller if none is running (never a second one)
    { cat "$HERE/start_controller.sh"; cat <<'XEOF'
python3 -c "
import os, sys; sys.path.insert(0, os.environ['R1D_PKG'] + '/src'); import r1c
s = r1c.R1C().state(); print('CTL ok', s['ok'], '| active', s['active'], '| lowstate age', s['ls_age'])"
XEOF
    } | send 60 ;;
  push)           # kept for the old wording: the code goes to the robot with deploy.sh
    bash "$HERE/deploy.sh" ;;
  rec-start)      # rec-start LABEL - one take from start to end; refuses to start a second one
    lab="${1:-}"; [[ "$lab" =~ ^[A-Za-z0-9_]+$ ]] || die "rec-start LABEL (letters, digits, _)"
    # 2026-12-18: the old guard was one text match ("recording": *true), so a FAILED status query fell into the
    # "not recording" branch and a take was started blind. Now: the answer must be valid JSON that says
    # "recording": false - anything else (no answer, HTTP error, unparseable, recording true) refuses to start.
    { cat <<'XEOF'
rec=$(curl -s -f --max-time 5 "$R1D_POV_URL/rec/status" 2>/dev/null | python3 -c 'import json, sys
try:
    v = json.loads(sys.stdin.read()).get("recording")
    print(v if isinstance(v, bool) else "unknown")     # 2026-12-21: only the JSON boolean counts
except Exception:
    print("unknown")' 2>/dev/null)
case "$rec" in
  False) curl -s --max-time 8 "$R1D_POV_URL/rec/start?label=LABEL"; echo; sleep 3 ;;
  True)  echo "ALREADY RECORDING - not starting a second take" ;;
  *)     echo "REC STATUS UNKNOWN: $R1D_POV_URL/rec/status did not answer with a readable JSON state - NOT starting a take (check the camera snapshot service, then rec-status)" ;;
esac
XEOF
    } | sed "s/label=LABEL/label=$lab/" | { cat; echo "$REC_STATUS"; } | send 40 ;;
  rec-status) echo "$REC_STATUS" | send 30 ;;
  rec-stop)       # stop the take - only at the very end
    { echo 'curl -s --max-time 8 "$R1D_POV_URL/rec/stop"; echo'; echo "$REC_STATUS"; } | send 40 ;;
  pics) pics ;;
  stop)           # stop - the emergency stop: two commands to the controller (127.0.0.1:7777 on the robot); no dashboard involved
    [ -n "${R1_NX_HOST:-}" ] || die "stop: no R1_NX_HOST in $R1_ROOT/.env (see .env.example)"
    t0=$(date +%s)
    out=$(cat <<'XEOF' | send 60
cd "$R1D_PKG" || { echo "STOP FAILED: the package is not on the robot at $R1D_PKG -> bash scripts/deploy.sh"; exit 1; }
python3 - <<'MRSTOP'
import os, sys
sys.path.insert(0, os.environ["R1D_PKG"] + "/src")
import r1c
try:
    c = r1c.R1C(timeout=30)
    c.call("stop")                      # base + lift zero, arms hold; a running verb (src/d4run.py) sees hold/why=client and ends
    try:
        c.wait(("arm", "base", "lift"), timeout=15)
    except Exception as e:              # wait() sends the stop again itself; go on to the release either way
        print("NOTE: still busy 15 s after the stop:", e)
    c.call("release")                   # the controller DRIVES both arms to the hanging rest pose, then stops streaming
except Exception as e:
    print("STOP FAILED: the controller on the robot (127.0.0.1:7777) did not take the stop:", e)
    sys.exit(1)
# 2026-12-18: the old sentence stated as fact what nothing checks (that both arms arrived, that the motors are disabled,
# when what is in a hand drops). This one says only what was done: the controller took `stop` and `release`.
print("STOP DONE: the controller took `stop` (the running command is asked to end, base and lift are commanded to zero) and `release` (it drives both arms toward the hanging pose, then stops streaming) - nothing here checks that every joint arrived or when what is in a hand drops - afterwards: status; to carry on, start first")
MRSTOP
XEOF
    )
    echo "$out"
    # an emergency stop is a command like any other: the run log and the watcher have to see it, a failure too. (No `pics`
    # here: the pictures on the robot are not fetched, the robot may be moving while the stop is sent.)
    echo "$(date '+%m-%d %H:%M:%S') | ${MR_WHO:-main} | $(( $(date +%s) - t0 ))s | stop | $(printf '%s' "$out" | grep -E 'STOP (DONE|FAILED)|NOTE:' | tail -1 | cut -c1-200)" >> "$R1_ROOT/runs/cmd_live.log"
    case "$out" in *"STOP DONE"*) ;; *) echo "STOP FAILED: no confirmation from the controller - check that it is running (mr.sh ctl) and that the robot is reachable" >&2; exit 1 ;; esac ;;
  room)           # room | room use NAME | room new NAME | room save NAME - which saved room is on the robot (no motion)
    bash "$HERE/room.sh" "$@" ;;
  stats)          # time per verb from the robot's log ($R1D_MR_HOME/log.jsonl): calls, failures, seconds
    cat <<'XEOF' | send 30
python3 - <<'MRST'
import json, collections, os
rows, bad = [], 0
for l in open(os.path.join(os.environ["R1D_MR_HOME"], "log.jsonl"), errors="replace"):
    if not l.strip():
        continue
    try:
        rows.append(json.loads(l))
    except ValueError:
        bad += 1            # a line torn by a power cut
if bad:
    print("(%d unreadable line(s) in the log skipped)" % bad)
t0 = max((r["t"] for r in rows if r["verb"] == "start"), default=0)
rows = [r for r in rows if r["t"] >= t0]
agg = collections.OrderedDict()
for r in rows:
    a = agg.setdefault(r["verb"], [0, 0, 0.0]); a[0] += 1; a[1] += (not r["ok"]); a[2] += r["dt"]
for k, (n, f, t) in agg.items():
    print("%-8s calls %-3d failed %-2d robot seconds %.0f" % (k, n, f, t))
if rows:
    print("since the last start: %d commands, %.0f s inside commands, %.0f s wall" % (len(rows), sum(r["dt"] for r in rows), rows[-1]["t"] + rows[-1]["dt"] - rows[0]["t"]))
MRST
XEOF
    ;;
  dry)            # dry VERB [args] - no motion is sent
    v="${1:-}"; [ -n "$v" ] || die "dry VERB [args]"; shift
    # 2026-12-21: the verb goes into the robot-side command line as it is (the other arm takes it from the case list
    # below, scripts/mrf.py checks it with the same pattern): a verb is a word, nothing else
    [[ "$v" =~ ^[a-z][a-z0-9_-]*$ ]] || die "dry VERB [args]: '$v' is not a verb (letters, digits, _ and -)"
    lo="${TMPDIR:-/tmp}/mrout_$$_$RANDOM.txt"; t0=$(date +%s)
    # 2026-12-21: the package path goes through r1_quote as well (the header already did): a path with a space, ; or $
    # in .env used to be pasted raw into the command the NX shell runs
    echo "MR_DRY=1 timeout 200 python $(r1_quote "$R1_NX_PKG")/src/mr.py $v$(q "$@") 2>&1 | grep -vE '^EV'" | send 230 | tee "$lo"
    res=$(grep -E ' (DONE|FAILED)|Traceback' "$lo" | tail -1 | cut -c1-260)
    echo "$(date '+%m-%d %H:%M:%S') | ${MR_WHO:-main} | $(( $(date +%s) - t0 ))s | dry $v $* | ${res:-NO RESULT LINE (timeout / connection / blocked?)}" >> "$R1_ROOT/runs/cmd_live.log"
    rm -f "$lo" ;;
  keep)           # keep NAME [PICTURE] - a picture of peek/ put aside (the next command overwrites peek/view.jpg ...). No robot.
    nm="${1:-}"; [[ "$nm" =~ ^[A-Za-z0-9_]+$ ]] || die "keep NAME [view|head|gather|wrist_pre|wrist_grasp|into|door_pull|...]  (NAME: letters, digits, _)"
    pic="${2:-view}"; mkdir -p "$R1_ROOT/peek/keep"; dst="$R1_ROOT/peek/keep/$(date +%m%d_%H%M)_$nm.jpg"
    if [ -s "$R1_ROOT/peek/$pic.jpg" ]; then cp -p "$R1_ROOT/peek/$pic.jpg" "$dst" && echo "KEEP DONE $dst (copy of peek/$pic.jpg)"
    else echo "KEEP FAILED: no picture $R1_ROOT/peek/$pic.jpg"; fi ;;
  help|-h|"")
    sed -n '/^  status /,/^  park /p' "$R1_ROOT/src/mr.py"
    echo "  + preflight | ctl | rec-start LABEL | rec-status | rec-stop | stats | pics | room [use|new|save NAME] | dry VERB ..."
    echo "  + stop                                      the emergency stop (two commands to the controller: stop = the running command ends, base and lift stop; release = both arms are driven toward the hanging pose, then the controller stops streaming - safety.md)"
    echo "  + keep NAME [PICTURE]                       peek/PICTURE.jpg (default view) -> peek/keep/<MMDD>_<HHMM>_NAME.jpg"
    # 2026-12-18: the table above is cut out of the src/mr.py docstring, which has no row for `view` and `charge`
    # (all 48 registered verbs must be listed here): the two are described in the manual's verb table.
    echo "  + view [PITCH] [YAW]                        the head picture peek/view.jpg (point U V works on it) - see docs/operation_manual.md"
    echo "  + charge ...                                the charging draft (src/mrcharge.py) - see docs/operation_manual.md" ;;
  status|start|inspect|scan|patrol|todo|shift|around|floor|bin|pick|drop|place|into|stow|align|view|point|press|goto|turn|drive|home|park|stand|site|door|back|check|search|approach|survey|go|down|squeeze|mark|here|front|hover|thing|near|grip|wall|gather|handover|stops|nogo|charge)
    case "$verb" in patrol) T=330;; stand) T=220;; start|shift|around|goto|back|go|door) T=260;; scan|inspect|drop) T=200;; *) T=150;; esac
    # every robot verb leaves one line in runs/cmd_live.log (time | who | seconds | verb args | result line);
    # scripts/watch_job.sh reads it while a sub-agent works. MR_WHO names the caller.
    lo="${TMPDIR:-/tmp}/mrout_$$_$RANDOM.txt"; t0=$(date +%s)
    # a command that is still running is not silence: watch_job.sh reads this mark (start second, seconds it may take, who, what)
    bz="$R1_ROOT/runs/cmd_busy_$$"; echo "$t0 $(( T + 100 )) ${MR_WHO:-main} $verb $*" > "$bz"
    # 2026-12-21: as in the dry arm - the package path is a robot-side setting and goes through r1_quote
    echo "timeout $T python $(r1_quote "$R1_NX_PKG")/src/d4run.py $(r1_quote "$R1_NX_PKG")/src/mr.py $verb$(q "$@") 2>&1 | grep -vE '^EV|dry move'" | send $(( T + 10 )) | tee "$lo"
    res=$(grep -E ' (DONE|FAILED)|STOPPED BY OPERATOR|MOTOR FAULT|Traceback' "$lo" | tail -1 | cut -c1-260)
    logl="$(date '+%m-%d %H:%M:%S') | ${MR_WHO:-main} | $(( $(date +%s) - t0 ))s | $verb $* | ${res:-NO RESULT LINE (timeout / connection / blocked?)}"
    # with the connection keeper up the pictures are on the laptop BEFORE the log line appears - whoever watches the log
    # and then reads peek/*.jpg gets the pictures of THIS command. Without the keeper: the other order.
    case "$verb" in
      status|bin|point|todo|mark|here|thing|nogo) echo "$logl" >> "$R1_ROOT/runs/cmd_live.log" ;;
      *) if [ "${MRD_UP:-0}" = 1 ]; then pics; echo "$logl" >> "$R1_ROOT/runs/cmd_live.log"
         else echo "$logl" >> "$R1_ROOT/runs/cmd_live.log"; pics; fi ;;
    esac
    rm -f "$lo" "$bz"; : > "$R1_ROOT/runs/cmd_seen_$WHOF" ;;
  *) die "unknown verb '$verb' - mr.sh help" ;;
esac
