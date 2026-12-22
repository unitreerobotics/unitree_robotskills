#!/usr/bin/env bash
# nxs.sh SCRIPT [TIMEOUT] - run a local shell script on the NX (laptop side). Login, MAC check and Python runner:
# scripts/_nx_common.sh (.env). Used by mr.sh when the connection keeper (mrd.py) is not running.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
[ -f "${1:-}" ] || { echo "usage: nxs.sh SCRIPT [TIMEOUT]" >&2; exit 2; }
r1_need_login
NX_TIMEOUT="${2:-120}" r1_pycmd "$HERE/nx.py"
"${R1_CMD[@]}" "$R1_NX_HOST" "bash -s" < "$1"
