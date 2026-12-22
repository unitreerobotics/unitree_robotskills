#!/usr/bin/env bash
# mrf_start.sh - start the fast path (scripts/mrf.py, port 8094) if it is not answering. Laptop side.
# It does not touch the connection keeper (mrd.py, port 8096), which keeps serving the plain path.
#   bash scripts/mrf_start.sh [restart]
# Stop it: kill the python process that runs scripts/mrf.py.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
r1_need_login
r1_pycmd "$HERE/mrf.py"          # sets R1_CMD: the laptop Python with the NX login in its environment
U="http://127.0.0.1:${MRF_PORT:-8094}"
if curl -s -m 2 "$U/ping" | grep -q "^mrf ok"; then
  [ "${1:-}" = restart ] || { curl -s -m 2 "$U/ping"; exit 0; }
  ls "$R1_ROOT"/runs/cmd_busy_f* > /dev/null 2>&1 && { echo "a command is running through the fast path right now - not restarting"; exit 3; }
  pkill -f "scripts/mrf.py" 2>/dev/null; sleep 1
fi
( nohup "${R1_CMD[@]}" "$(r1_path "$HERE/mrf.py")" > "${TMPDIR:-/tmp}/mrf.log" 2>&1 < /dev/null & )
for i in $(seq 1 45); do
  # 2026-12-21: readiness is the service's own answer ("mrf ok <host>"), not any non-empty body
  r=$(curl -s -f -m 2 "$U/ping" 2>/dev/null)
  case "$r" in "mrf ok "*) echo "$r"; exit 0 ;; esac
  sleep 1
done
echo "mrf did not come up - see ${TMPDIR:-/tmp}/mrf.log (mr.sh still works the plain way)"; exit 1
