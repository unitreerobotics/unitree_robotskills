# _nx_common.sh - sourced by r1.sh / nxs.sh / deploy.sh: laptop settings from <skill root>/.env and the Python runner.
# Nothing here contacts the robot.
#
# .env (copy of .env.example; never committed):
#   R1_NX_HOST / R1_NX_HOST_FILE   NX address, or a file that holds it (one line)
#   R1_SSH_USER, R1_SSH_PW         NX login
#   R1_NX_MAC, R1_NX_IFACE         the robot is identified by the MAC of this interface, never by the SSH host key
#   R1_PYRUN, R1_PY, R1_PY_PATHS   how to run the laptop Python helpers (nx.py, nx_peek.py; they need paramiko)
#   R1_NX_PKG, R1_NX_ENV_SH, R1_NX_R1CTL_HOME, R1_NX_PEEK_DIR, R1_NX_POV_URL   robot-side locations (defaults = 2026-11-14)
R1_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# .env only FILLS IN variables that are not set yet: whatever the caller exported (R1_PYRUN=echo of the offline tests,
# R1_DRY, a host on the command line ...) wins over the file. Without .env nothing changes.
if [ -f "$R1_ROOT/.env" ]; then
  while IFS= read -r r1_env_line || [ -n "$r1_env_line" ]; do
    case "$r1_env_line" in
      ""|\#*) continue ;;
    esac
    [[ "$r1_env_line" =~ ^[[:space:]]*[A-Za-z_][A-Za-z0-9_]*= ]] || continue
    r1_env_name="${r1_env_line%%=*}"; r1_env_name="${r1_env_name//[[:space:]]/}"
    [ -n "${!r1_env_name+x}" ] && continue          # already set by the caller: keep the caller's value
    set -a; eval "$r1_env_line"; set +a
  done < <(tr -d '\r' < "$R1_ROOT/.env")
  unset r1_env_line r1_env_name
fi
if [ -z "${R1_NX_HOST:-}" ] && [ -n "${R1_NX_HOST_FILE:-}" ]; then
  f="$R1_NX_HOST_FILE"
  case "$f" in "~"/*) f="$(cd ~ && pwd)${f#\~}" ;; esac      # a "~" in the file name is the laptop user's home
  [ -f "$f" ] && R1_NX_HOST="$(tr -d '\r\n ' < "$f")"
fi
export R1_SSH_USER="${R1_SSH_USER:-unitree}" R1_NX_IFACE="${R1_NX_IFACE:-eth10}"

r1_need_login() {   # refuse to talk to a robot that is not fully identified
  local v miss=""
  for v in R1_NX_HOST R1_SSH_PW R1_NX_MAC; do [ -n "${!v:-}" ] || miss="$miss $v"; done
  [ -z "$miss" ] || { echo "r1: set$miss in $R1_ROOT/.env (see .env.example)" >&2; exit 2; }
}

r1_quote() {       # shell-quote a value for the NX-side text (2026-12-21; the same rule as r1_quote in the
  case "$1" in     # meeting-room package). A leading "~/" stays unquoted so that the NX shell expands it to the
    "~/"*) printf '~/%q' "${1#\~/}" ;;   # login's home (`printf %q` would escape the "~" and it would reach Python
    *) printf '%q' "$1" ;;               # as a literal); nothing else is expanded: "$VAR" and "`cmd`" stay as written
  esac
}

r1_path() {         # a laptop path as the Python of R1_PYRUN sees it (R1_PY_PATHS=wsl: a drive path -> the WSL mount form)
  if [ "${R1_PY_PATHS:-}" = wsl ]; then printf '%s' "$1" | sed -E 's#^/([a-zA-Z])/#/mnt/\L\1/#'; else printf '%s' "$1"; fi
}

r1_pycmd() {        # r1_pycmd SCRIPT : sets the array R1_CMD = the command that runs a laptop helper with the NX login
  local f pre        # in its environment (-I: isolated). Usage: r1_pycmd x.py; timeout 60 "${R1_CMD[@]}" ARGS...
  f="$(r1_path "$1")"
  read -r -a pre <<< "${R1_PYRUN:-}"          # R1_PYRUN is a command prefix, split on blanks on purpose
  R1_CMD=("${pre[@]}" env R1_SSH_PW="$R1_SSH_PW" R1_SSH_USER="$R1_SSH_USER" R1_NX_MAC="$R1_NX_MAC" R1_NX_IFACE="$R1_NX_IFACE"
          NX_TIMEOUT="${NX_TIMEOUT:-120}" R1_NX_PEEK_DIR="${R1_NX_PEEK_DIR:-r1_survey/peek}" "${R1_PY:-python3}" -I "$f")
}

# the files whose hashes `r1.sh preflight` compares between the laptop package and the NX copy (run in the skill root)
CODE_LIST='find src/r1d_plates config scripts/start_controller.sh -type f ! -path "*/__pycache__/*" ! -name "*.pyc" | LC_ALL=C sort | while read -r f; do echo "$(tr -d "\r" < "$f" | sha256sum | cut -c1-12) $f"; done'
