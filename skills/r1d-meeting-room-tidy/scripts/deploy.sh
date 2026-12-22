#!/usr/bin/env bash
# deploy.sh - put this skill's robot-side code on the NX (laptop side):  bash scripts/deploy.sh
#   src/ (the robot-side code, the calibrated model, the URDFs) and config/ (the saved rooms) -> $R1_NX_PKG (default
#   ~/r1d_tidy) on the NX.
#   The previous copy is kept as <dir>.bak_<stamp> (nothing is overwritten in place). The robot's runtime directory
#   ($R1_NX_MR_HOME: map, places, state, pictures) and its controller home ($R1_NX_CTL_HOME) are NOT touched.
#   Ends with the hash list that `mr.sh preflight` compares (CODE MATCH).
#   Refuses while a recording runs (project rule: no code changes during a take) AND while the camera snapshot service
#   does not answer with a readable state (since 2026-12-18 the gate needs valid JSON that says "recording": false, and
#   the robot-side exit code decides the outcome - a refused deploy used to look like success to the caller).
#   R1_DRY=1: build the archive, print the file list and the NX-side script; nothing is sent.
#   A first install on a robot that has no map yet: `bash scripts/mr.sh room use <name>` afterwards (map and places).
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
stamp=$(date +%m%d_%H%M%S)
tgz="$R1_ROOT/.deploy_$stamp.tgz"          # inside the skill root: a WSL / pixi runner (R1_PY_PATHS=wsl) can read it
rtgz="/tmp/r1d_tidy_deploy_$stamp.tgz"
( cd "$R1_ROOT" && tar --exclude=__pycache__ --exclude='*.pyc' -czf "$tgz" src config ) \
  || { echo "deploy: could not build the archive" >&2; exit 1; }
echo "archive $(du -k "$tgz" | cut -f1) kB; laptop files:"
( cd "$R1_ROOT" && eval "$CODE_LIST" )

remote=$(cat <<EOF
set -e
# 2026-12-18: fail closed. The old guard was one text match and let the deploy go on whenever /rec/status did not
# answer at all (service down, timeout, an error page). Now the answer must be valid JSON that says "recording": false.
U=$(r1_quote "$R1_NX_POV_URL")      # 2026-12-21: a robot-side setting, quoted like the ones of the header
rec=\$(curl -s -f --max-time 5 "\$U/rec/status" 2>/dev/null | python3 -c 'import json, sys
try:
    v = json.loads(sys.stdin.read()).get("recording")
    print(v if isinstance(v, bool) else "unknown")     # 2026-12-21: only the JSON boolean counts
except Exception:
    print("unknown")' 2>/dev/null)
case "\$rec" in
  False) ;;
  True) echo "RECORDING RUNS - not deploying"; rm -f $rtgz; exit 3 ;;
  *) echo "REC STATUS UNKNOWN: \$U/rec/status did not answer with a readable JSON state - not deploying (check the camera snapshot service on the robot, then run deploy.sh again)"; rm -f $rtgz; exit 3 ;;
esac
D=$(r1_quote "$R1_NX_PKG"); N="\$D.new_$stamp"
rm -rf "\$N"; mkdir -p "\$N"; tar -xzf $rtgz -C "\$N"; rm -f $rtgz
if [ -d "\$D" ]; then mv "\$D" "\$D.bak_$stamp"; echo "previous copy kept: \$D.bak_$stamp"; fi
mv "\$N" "\$D"
mkdir -p $(r1_quote "$R1_NX_CTL_HOME")/log $(r1_quote "$R1_NX_MR_HOME")/data $(r1_quote "$R1_NX_MR_HOME")/peek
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
# 2026-12-18: the pipe into grep hid the remote exit code (nxs.sh ends in nx.py, which prints [rc=N] of the robot-side
# script). Capture it and fail: a deploy that did not finish must not look like one that did.
out=$(timeout 150 bash "$HERE/nxs.sh" "$tmp" 90 < /dev/null 2>&1); rc=$?
rm -f "$tmp"
printf '%s\n' "$out" | grep -vE '^\[rc=[0-9]+\]$|^[[:space:]]*$'
# nxs.sh ends with nx.py, which always prints [rc=N]: N is the robot-side exit code, and the line is dropped by the
# grep above on purpose - so it is read here. No line at all = the robot was not reached (or the 150 s ran out).
case "$out" in
  *"[rc=0]"*) ;;
  *"[rc="*) echo "deploy: the robot-side script FAILED (${out##*$'\n'}) - see the lines above" >&2; exit 1 ;;
  *) echo "deploy: no answer from the robot (timeout / connection / login refused) - nothing is known to be deployed" >&2; exit 1 ;;
esac
[ "$rc" -eq 0 ] || { echo "deploy: the transfer to the robot failed or timed out (exit $rc)" >&2; exit 1; }
