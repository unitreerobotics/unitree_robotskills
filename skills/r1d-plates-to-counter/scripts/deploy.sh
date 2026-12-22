#!/usr/bin/env bash
# deploy.sh - push the package to the NX (laptop side):  bash scripts/deploy.sh
#   src/r1d_plates, config/ and scripts/start_controller.sh -> $R1_NX_PKG (default ~/r1d_plates) on the NX.
#   The previous copy is kept as <dir>.bak_<stamp> (nothing is overwritten in place); ~/r1ctl and the dashboard /
#   perception services are not touched. Ends with the sha256 list that `r1.sh preflight` compares (CODE MATCH).
#   Refuses while a recording runs (project rule: no pushes during a take) AND while the recording dashboard does not
#   answer with a readable state: since 2026-12-21 the gate needs valid JSON that says "recording": false, and the
#   robot-side exit code decides the outcome (a refused deploy used to look like success to the caller).
#   R1_DRY=1: build the archive, print the file list and the NX-side script; nothing is sent.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
NX_PKG="${R1_NX_PKG:-~/r1d_plates}"
NX_POV="${R1_NX_POV_URL:-http://127.0.0.1:8099}"
NX_HOME="${R1_NX_R1CTL_HOME:-~/r1ctl}"
NX_PEEK="${R1_NX_PEEK_DIR:-~/r1_survey/peek}"
stamp=$(date +%m%d_%H%M%S)
tgz="$R1_ROOT/.deploy_$stamp.tgz"          # inside the skill root: a WSL / pixi runner (R1_PY_PATHS=wsl) can read it
rtgz="/tmp/r1d_plates_deploy_$stamp.tgz"
( cd "$R1_ROOT" && tar --exclude=__pycache__ --exclude='*.pyc' -czf "$tgz" src/r1d_plates config scripts/start_controller.sh ) \
  || { echo "deploy: could not build the archive" >&2; exit 1; }
echo "archive $(du -k "$tgz" | cut -f1) kB; laptop files:"
( cd "$R1_ROOT" && eval "$CODE_LIST" )

remote=$(cat <<EOF
set -e
# 2026-12-21: fail closed, like the meeting-room package (2026-12-18). The old guard was one text match and let the
# deploy go on whenever /rec/status did not answer at all (service down, timeout, an error page) or wrote True with
# a capital letter. Now the answer must be valid JSON that says "recording": false.
U=$(r1_quote "$NX_POV")
rec=\$(curl -s -f --max-time 5 "\$U/rec/status" 2>/dev/null | python3 -c 'import json, sys
try:
    print(json.loads(sys.stdin.read()).get("recording"))
except Exception:
    print("unknown")' 2>/dev/null)
case "\$rec" in
  False) ;;
  True) echo "RECORDING RUNS - not deploying"; rm -f $rtgz; exit 3 ;;
  *) echo "REC STATUS UNKNOWN: \$U/rec/status did not answer with a readable JSON state - not deploying (check the recording dashboard on the robot, then run deploy.sh again)"; rm -f $rtgz; exit 3 ;;
esac
D=$(r1_quote "$NX_PKG"); N="\$D.new_$stamp"
rm -rf "\$N"; mkdir -p "\$N"; tar -xzf $rtgz -C "\$N"; rm -f $rtgz
if [ -d "\$D" ]; then mv "\$D" "\$D.bak_$stamp"; echo "previous copy kept: \$D.bak_$stamp"; fi
mv "\$N" "\$D"
mkdir -p $(r1_quote "$NX_HOME")/log $(r1_quote "$NX_PEEK") ~/r1see
echo "deployed to \$D; NX files:"
cd "\$D" && $CODE_LIST
EOF
)
if [ -n "${R1_DRY:-}" ]; then echo "--- [dry] would copy $tgz -> NX:$rtgz, then run:"; echo "$remote"; rm -f "$tgz"; exit 0; fi
r1_need_login
NX_TIMEOUT=60 r1_pycmd "$HERE/nx_put.py"
timeout 120 "${R1_CMD[@]}" "$R1_NX_HOST" "$(r1_path "$tgz")" "$rtgz" < /dev/null || { rm -f "$tgz"; exit 1; }
rm -f "$tgz"
tmp="${TMPDIR:-/tmp}/r1deploy_$$.sh"; printf '%s\n' "$remote" | tr -d '\r' > "$tmp"
# 2026-12-21: the robot-side exit code decides. The pipeline below used to end on grep's status, so a refused deploy
# (exit 3 on the robot: recording runs, or the dashboard did not answer) looked like success to the caller.
out=$(timeout 150 bash "$HERE/nxs.sh" "$tmp" 90 < /dev/null 2>&1)
rm -f "$tmp"
printf '%s\n' "$out" | grep -vE '^\[rc=[0-9]+\]$|^[[:space:]]*$'
# nxs.sh ends with nx.py, which always prints [rc=N]: N is the robot-side exit code, and the line is dropped by the
# grep above on purpose - so it is read here. No line at all = the robot was not reached (or the 150 s ran out).
case "$out" in
  *"[rc=0]"*) ;;
  *"[rc="*) echo "deploy: the robot-side script FAILED (${out##*$'\n'}) - see the lines above" >&2; exit 1 ;;
  *) echo "deploy: no answer from the robot (timeout / connection / login refused) - nothing is known to be deployed" >&2; exit 1 ;;
esac
