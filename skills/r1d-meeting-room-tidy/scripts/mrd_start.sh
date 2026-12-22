#!/usr/bin/env bash
# mrd_start.sh - start the connection keeper (scripts/mrd.py, port 8096) if it is not answering. Laptop side.
# It holds one ssh connection to the robot; mr.sh uses it when it answers and works without it when it does not.
#   bash scripts/mrd_start.sh [restart]      (restart: also when it is already running - new code / changed address)
# Stop it: kill the python process that runs scripts/mrd.py.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"
r1_need_login
r1_pycmd "$HERE/mrd.py"          # sets R1_CMD: the laptop Python with the NX login in its environment
if curl -s -m 2 "http://127.0.0.1:${MRD_PORT:-8096}/ping" | grep -q "^mrd ok"; then
  [ "${1:-}" = restart ] || { curl -s -m 2 "http://127.0.0.1:${MRD_PORT:-8096}/ping"; exit 0; }
  pkill -f "scripts/mrd.py" 2>/dev/null; sleep 1
fi
( nohup "${R1_CMD[@]}" "$(r1_path "$HERE/mrd.py")" > "${TMPDIR:-/tmp}/mrd.log" 2>&1 < /dev/null & )
for i in $(seq 1 45); do
  # 2026-12-21: readiness is the service's own answer ("mrd ok <host>"), not any non-empty body - an error page or an
  # unrelated listener on the port used to count as "it came up"
  r=$(curl -s -f -m 2 "http://127.0.0.1:${MRD_PORT:-8096}/ping" 2>/dev/null)
  case "$r" in "mrd ok "*) echo "$r"; exit 0 ;; esac
  sleep 1
done
echo "mrd did not come up - see ${TMPDIR:-/tmp}/mrd.log (mr.sh still works the plain way)"; exit 1
