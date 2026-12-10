#!/usr/bin/env bash
# nxs.sh SCRIPT [TIMEOUT] - run a local shell script on the NX (laptop side): base64 inside the SSH command line,
# unique remote file per run, removed afterwards. Login, MAC check and Python runner: scripts/_nx_common.sh (.env).
# (No $ in the remote line: a pixi / WSL runner in R1_PYRUN may expand $VARS on the laptop side.)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
[ -f "${1:-}" ] || { echo "usage: nxs.sh SCRIPT [TIMEOUT]" >&2; exit 2; }
r1_need_login
b64=$(base64 -w0 "$1"); F="/tmp/r1d_step_$$_$RANDOM.sh"
NX_TIMEOUT="${2:-120}" r1_pycmd "$HERE/nx.py"
"${R1_CMD[@]}" "$R1_NX_HOST" "echo $b64 | base64 -d > $F && bash $F && rm -f $F || { rm -f $F; false; }"
