#!/usr/bin/env bash
# deploy.sh - push the package to the NX (laptop side):  bash scripts/deploy.sh
#   src/r1d_plates, config/ and scripts/start_controller.sh -> $R1_NX_PKG (default ~/r1d_plates) on the NX.
#   The previous copy is kept as <dir>.bak_<stamp> (nothing is overwritten in place); ~/r1ctl and the dashboard /
#   perception services are not touched. Ends with the sha256 list that `r1.sh preflight` compares (CODE MATCH).
#   Refuses while a recording runs (project rule: no pushes during a take).
#   R1_DRY=1: build the archive, print the file list and the NX-side script; nothing is sent.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
NX_PKG="${R1_NX_PKG:-~/r1d_plates}"
NX_POV="${R1_NX_POV_URL:-http://127.0.0.1:8099}"
stamp=$(date +%m%d_%H%M%S)
tgz="$R1_ROOT/.deploy_$stamp.tgz"          # inside the skill root: a WSL / pixi runner (R1_PY_PATHS=wsl) can read it
rtgz="/tmp/r1d_plates_deploy_$stamp.tgz"
( cd "$R1_ROOT" && tar --exclude=__pycache__ --exclude='*.pyc' -czf "$tgz" src/r1d_plates config scripts/start_controller.sh ) \
  || { echo "deploy: could not build the archive" >&2; exit 1; }
echo "archive $(du -k "$tgz" | cut -f1) kB; laptop files:"
( cd "$R1_ROOT" && eval "$CODE_LIST" )

remote=$(cat <<EOF
set -e
if curl -s --max-time 5 $NX_POV/rec/status | grep -q '"recording": *true'; then echo "RECORDING RUNS - not deploying"; rm -f $rtgz; exit 3; fi
D=$NX_PKG; N=\$D.new_$stamp
rm -rf \$N; mkdir -p \$N; tar -xzf $rtgz -C \$N; rm -f $rtgz
if [ -d \$D ]; then mv \$D \$D.bak_$stamp; echo "previous copy kept: \$D.bak_$stamp"; fi
mv \$N \$D
mkdir -p ~/r1ctl/log ~/r1_survey/peek ~/r1see
echo "deployed to \$D; NX files:"
cd \$D && $CODE_LIST
EOF
)
if [ -n "${R1_DRY:-}" ]; then echo "--- [dry] would copy $tgz -> NX:$rtgz, then run:"; echo "$remote"; rm -f "$tgz"; exit 0; fi
r1_need_login
NX_TIMEOUT=60 r1_pycmd "$HERE/nx_put.py"
timeout 120 "${R1_CMD[@]}" "$R1_NX_HOST" "$(r1_path "$tgz")" "$rtgz" < /dev/null || { rm -f "$tgz"; exit 1; }
rm -f "$tgz"
tmp="${TMPDIR:-/tmp}/r1deploy_$$.sh"; printf '%s\n' "$remote" | tr -d '\r' > "$tmp"
timeout 150 bash "$HERE/nxs.sh" "$tmp" 90 < /dev/null 2>&1 | grep -vE '^\[rc=0\]$|^[[:space:]]*$'
rm -f "$tmp"
