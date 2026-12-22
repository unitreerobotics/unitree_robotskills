#!/usr/bin/env bash
# dry.sh - walk through verbs of src/mr.py on the LAPTOP, without the robot. State and pictures come from the captured
# set tests/cap0 (2026-11-19: robot 36 cm in front of the meeting table, arms hanging); nothing can be sent.
#   bash tests/dry.sh VERB [args]        one verb (state carries over between calls)
#   bash tests/dry.sh reset              forget the carried-over state
# No motion logic is faked: planning, reach and collision tests are the real ones, only the controller client, the
# head stereo pair, the event poster, the HTTP helpers of selfcal (sc: /rec/status, /snap/<name>.jpg) and the lidar
# recorder are stand-ins (tests/offline/r1c.py, tests/offline/cams.py, tests/offline/ev.py, tests/offline/sc.py,
# tests/offline/livox_cap.py, loaded first by tests/offline/run.py). The real src/ev.py would POST every progress event
# to $R1D_POV_EVENTS (default http://127.0.0.1:8099/events) and the real src/livox_cap.py would bind two UDP sockets;
# the stand-ins count the events and refuse the lidar, and the launcher replaces the socket functions of this process,
# so a dry run opens no socket.
# Needs a Python 3 with numpy, scipy and opencv (the robot's own environment has all three):
#   R1_PY=python3 bash tests/dry.sh status
#   R1_PYRUN="/path/to/px.sh run" R1_PY=python R1_PY_PATHS=wsl bash tests/dry.sh status      (a pixi / WSL environment)
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd | tr '\\' /)"     # forward slashes: this shell prints C:\...\ paths
ROOT="$(cd "$HERE/.." && pwd | tr '\\' /)"
w() { if [ "${R1_PY_PATHS:-}" = wsl ]; then printf '%s' "$1" | sed -E 's#^([a-zA-Z]):/#/mnt/\L\1/#; s#^/([a-zA-Z])/#/mnt/\L\1/#'; else printf '%s' "$1"; fi; }
H="$(w "${R1D_DRY_HOME:-$ROOT/tests/.home}")"
if [ "${1:-}" = reset ]; then rm -f "$H"/mr/state_dry.json "$H"/mr/state.json; echo reset; exit 0; fi
mkdir -p "$H/mr/data" "$H/mr/peek"
read -r -a pre <<< "${R1_PYRUN:-}"
# the settings go with `env` on the command line: a runner that crosses into WSL (R1_PYRUN=.../px.sh run) does not
# forward the caller's environment, only what is written here
# 2026-12-21: the exit code is the walk-through's, not grep's. The pipeline below used to end on `grep -a -v "^w s l"`,
# so a Python that crashed (a traceback has lines, so grep matched) exited 0 - the same "it ran" a caller reads from
# a clean run. `w s l` lines (the WSL launcher banner) are still filtered out of the output.
# 2026-12-21: the robot-side settings of the caller's environment are dropped (`env -u`). They used to pass through, so
# a shell that already exported R1D_MR_HOME (the robot's own environment, or a laptop where the operator exported it)
# made the dry run read and write the REAL site directory - and `dry.sh reset` then cleaned a different one. The
# caller's environment is kept otherwise: a runner that crosses into WSL (R1_PYRUN=.../px.sh run) needs its own
# variables (HOME for the pixi cache, PATH), and only what is written here reaches the walk-through.
# R1D_DRY_HOME is read above and not passed on (src does not know it).
# R1D_MR_HOME is also SET, to the sandbox: src/mrlib.py falls back to `~/mr`, and a native Windows Python takes `~`
# from USERPROFILE, not from HOME - so on Windows the files landed in the user's real profile while the shell made
# $H/mr. With the variable set there is no `~` involved.
"${pre[@]+"${pre[@]}"}" env -u R1D_CTL_HOME -u R1D_SELF_DATA -u R1D_FLOOR_CACHE -u R1CTL_REST_FILE \
  -u R1D_MODEL -u R1D_URDF -u R1D_POV_URL -u R1D_POV_EVENTS -u R1CTL_IFACE -u R1CTL_PORT -u R1_NX_ENV_SH \
  HOME="$H" R1D_MR_HOME="$H/mr" MR_CAP="$(w "${MR_CAP:-$ROOT/tests/cap0}")" MR_DRY=1 PYTHONDONTWRITEBYTECODE=1 \
  "${R1_PY:-python3}" -I "$(w "$ROOT/tests/offline/run.py")" "$@" < /dev/null 2>&1 | grep -a -v "^w s l"
exit "${PIPESTATUS[0]}"
