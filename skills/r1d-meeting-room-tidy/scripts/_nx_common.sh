# _nx_common.sh - sourced by mr.sh / nxs.sh / deploy.sh / room.sh / mrd_start.sh / mrf_start.sh: laptop settings from
# <skill root>/.env and the Python runner for the SSH helpers. Nothing here contacts the robot.
#
# .env (copy of .env.example; never committed):
#   R1_NX_HOST / R1_NX_HOST_FILE   NX address, or a file that holds it (one line; a "~" in it is the laptop's home)
#   R1_SSH_USER, R1_SSH_PW         NX login
#   R1_NX_MAC, R1_NX_IFACE         the robot is identified by the MAC of this interface, never by the SSH host key
#   R1_PYRUN, R1_PY, R1_PY_PATHS   how to run the laptop Python helpers (nx.py, nx_get.py, nx_put.py; they need paramiko)
#   R1_NX_PKG, R1_NX_CTL_HOME, R1_NX_MR_HOME   robot-side locations
#   R1_NX_ENV_SH                   optional vendor environment on the NX: sourced before every command when set, skipped when empty
#   R1_NX_POV_URL                  camera snapshot service as seen from the NX: head / wrist pictures (src/sc.py snap_bytes)
#                                  and /rec/status come from it; a recording must be running on it (the moving verbs refuse
#                                  otherwise); `mr.sh rec-start LABEL | rec-status | rec-stop` start, show and stop one
#   optional robot-side settings (exported on the NX only when set; each has a default in src/):
#     R1CTL_IFACE        the DDS network card the controller uses (default eth10)
#     R1D_URDF           another URDF for the controller and src/kin.py (default: src/r1d.urdf next to the code)
#     R1D_MODEL          another calibration model (default: src/model.json)
#     R1D_SELF_DATA      directory with head_cam_robot.json for another head camera (default ~/selfcal/data)
#     R1D_FLOOR_CACHE    saved lidar floor fit (default ~/selfcal/data/lidar_floor.json)
#     R1CTL_REST_FILE    the controller's rest pose JSON (default $R1D_CTL_HOME/rest_pose.json)
#     R1D_POV_EVENTS     where src/ev.py posts progress events (default $R1D_POV_URL/events)
#     MR_NO_REC          1 = the moving verbs do not check for a recording (debugging only)
#     Paths: a value starting with "~/" is expanded by the NX shell (r1_quote); any other path must be absolute.
R1_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "$R1_ROOT/.env" ]; then
  set -a
  eval "$(tr -d '\r' < "$R1_ROOT/.env" | grep -E '^[[:space:]]*[A-Za-z_][A-Za-z0-9_]*=')"
  set +a
fi
if [ -z "${R1_NX_HOST:-}" ] && [ -n "${R1_NX_HOST_FILE:-}" ]; then
  f="$R1_NX_HOST_FILE"
  case "$f" in "~"/*) f="$(cd ~ && pwd)${f#\~}" ;; esac      # a "~" in the file name is the laptop user's home
  [ -f "$f" ] && R1_NX_HOST="$(tr -d '\r\n ' < "$f")"
fi
export R1_SSH_USER="${R1_SSH_USER:-unitree}" R1_NX_IFACE="${R1_NX_IFACE:-eth10}"
export R1_NX_PKG="${R1_NX_PKG:-~/r1d_tidy}" R1_NX_ENV_SH="${R1_NX_ENV_SH:-}"
export R1_NX_CTL_HOME="${R1_NX_CTL_HOME:-~/r1ctl}" R1_NX_MR_HOME="${R1_NX_MR_HOME:-~/mr}"
export R1_NX_POV_URL="${R1_NX_POV_URL:-http://127.0.0.1:8099}"
# optional robot-side settings: the names src/ reads, exported on the NX only when .env sets them (see .env.example)
export R1_ROBOT_ENV="R1CTL_IFACE R1D_URDF R1D_MODEL R1D_SELF_DATA R1D_FLOOR_CACHE R1CTL_REST_FILE R1D_POV_EVENTS MR_NO_REC"

r1_need_login() {   # refuse to talk to a robot that is not fully identified
  local v miss=""
  for v in R1_NX_HOST R1_SSH_PW R1_NX_MAC; do [ -n "${!v:-}" ] || miss="$miss $v"; done
  [ -z "$miss" ] || { echo "r1: set$miss in $R1_ROOT/.env (see .env.example)" >&2; exit 2; }
}

r1_path() {         # a laptop path as the Python of R1_PYRUN sees it (R1_PY_PATHS=wsl: a Windows drive path -> /mnt/<drive>/...)
  if [ "${R1_PY_PATHS:-}" = wsl ]; then printf '%s' "$1" | sed -E 's#^([a-zA-Z]):/#/mnt/\L\1/#; s#^/([a-zA-Z])/#/mnt/\L\1/#'; else printf '%s' "$1"; fi
}

r1_pycmd() {        # r1_pycmd SCRIPT : sets the array R1_CMD = the command that runs a laptop helper with the NX login
  local f pre v opt  # in its environment (-I: isolated). Usage: r1_pycmd x.py; timeout 60 "${R1_CMD[@]}" ARGS...
  f="$(r1_path "$1")"
  read -r -a pre <<< "${R1_PYRUN:-}"          # R1_PYRUN is a command prefix, split on blanks on purpose
  opt=(); for v in $R1_ROBOT_ENV; do [ -n "${!v:-}" ] && opt+=("$v=${!v}"); done    # the optional robot-side settings (mrf.py builds the same header)
  # 2026-12-21: R1_MASK_PW was dropped - nothing read it (nx.py masks a long password by length, see its own comment)
  R1_CMD=("${pre[@]}" env R1_SSH_PW="${R1_SSH_PW:-}" R1_SSH_USER="$R1_SSH_USER" R1_NX_MAC="${R1_NX_MAC:-}" R1_NX_IFACE="$R1_NX_IFACE"
          NX_TIMEOUT="${NX_TIMEOUT:-120}" "${opt[@]}" "${R1_PY:-python3}" -I "$f")
}

r1_quote() {       # shell-quote a value for the NX header. A leading "~/" stays unquoted so that the NX shell expands it
  case "$1" in     # (the login's home) - `printf %q` would escape the "~" and the value would reach Python as a literal;
    "~/"*) printf '~/%q' "${1#\~/}" ;;   # nothing else is expanded: "$VAR" and "`cmd`" stay as they are written
    *) printf '%q' "$1" ;;
  esac
}
# the robot-side command header: the vendor environment (only when R1_NX_ENV_SH is set), the skill's locations, then
# the controller's working directory (r1ctl's runtime files live there; d4run.py ends every verb when the controller is stopped)
# The optional robot-side settings are exported only when .env sets them (each has a default in src/).
# 2026-12-18: every value goes through r1_quote (a path with a space, ;, $ or ` used to be pasted raw into the
# header and executed by the NX shell). A leading "~/" stays expandable, nothing else is.
r1_hdr() {
  [ -z "$R1_NX_ENV_SH" ] || printf 'source %s >/dev/null; unset R1D_ARM_LOWCMD\n' "$(r1_quote "$R1_NX_ENV_SH")"
  printf 'export R1D_PKG=%s R1D_CTL_HOME=%s R1D_MR_HOME=%s R1D_POV_URL=%s R1_NX_ENV_SH=%s\n' \
    "$(r1_quote "$R1_NX_PKG")" "$(r1_quote "$R1_NX_CTL_HOME")" "$(r1_quote "$R1_NX_MR_HOME")" \
    "$(r1_quote "$R1_NX_POV_URL")" "$(r1_quote "$R1_NX_ENV_SH")"
  local v
  for v in $R1_ROBOT_ENV; do [ -n "${!v:-}" ] && printf 'export %s=%s\n' "$v" "$(r1_quote "${!v}")"; done
  printf 'cd %s\n' "$(r1_quote "$R1_NX_CTL_HOME")"
}
# the path of a robot-side file below the package, without the "~" (for SFTP, which starts at the login's home)
r1_nxrel() { printf '%s' "${1#\~/}"; }

# the files whose hashes `mr.sh preflight` compares between the laptop package and the NX copy (run in the skill root)
CODE_LIST='find src -maxdepth 2 -type f \( -name "*.py" -o -name "*.json" -o -name "*.urdf" \) ! -path "*/__pycache__/*" | LC_ALL=C sort | while read -r f; do echo "$(tr -d "\r" < "$f" | sha256sum | cut -c1-12 | tr 0-9 g-p) ${f#src/}"; done'
