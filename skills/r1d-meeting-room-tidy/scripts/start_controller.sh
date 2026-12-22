# start_controller.sh - start the controller on the NX if no controller process exists (never a second one).
# Runs ON the NX: `mr.sh ctl` sends this file (after the header that exports R1D_PKG / R1D_CTL_HOME / R1_NX_ENV_SH
# and the optional robot-side settings of .env).
#   tmux session `ctl`, working directory $R1D_CTL_HOME (the controller's runtime files live there), console log
#   $R1D_CTL_HOME/log/ctl_console.log - the same start command as on the robot. The controller file itself comes from
#   this package ($R1D_PKG/src/r1ctl_ff.py) and keeps its default settings (no gravity feed-forward).
R1D_PKG="${R1D_PKG:-$HOME/r1d_tidy}"; R1D_CTL_HOME="${R1D_CTL_HOME:-$HOME/r1ctl}"; R1_NX_ENV_SH="${R1_NX_ENV_SH:-}"   # empty = the NX environment is ready as it is
R1D_POV_URL="${R1D_POV_URL:-http://127.0.0.1:8099}"      # the controller posts a motor fault there (src/r1ctl_ff.py)
if pgrep -f "r1ctl(_ff)?[.]py" >/dev/null; then echo "controller already running - not starting another"; else
  mkdir -p "$R1D_CTL_HOME/log"
  tmux kill-session -t ctl 2>/dev/null
  # nq: shell-quote a value, but leave a leading "~/" unquoted so that the shell expands it to the login's home
  # (`printf %q` would escape the "~" and the path would reach Python as a literal; same rule as r1_quote in _nx_common.sh)
  nq() { case "$1" in "~/"*) printf '~/%q' "${1#\~/}" ;; *) printf '%q' "$1" ;; esac; }
  # the vendor environment is sourced only when R1_NX_ENV_SH names one (same rule as r1_hdr in _nx_common.sh)
  envsh=""; [ -z "$R1_NX_ENV_SH" ] || envsh="source $(nq "$R1_NX_ENV_SH") >/dev/null; unset R1D_ARM_LOWCMD; "
  # every robot-side setting the controller reads is written into the command: a tmux server that is already running
  # keeps the environment it was started with, so the exported values would not reach the new session. R1D_CTL_HOME
  # (rest_pose.json, the logs) and R1D_POV_URL (the motor-fault event) are read by the controller itself, not only by
  # the `cd` and the `tee` of this line.
  envsh="${envsh}export R1D_CTL_HOME=$(nq "$R1D_CTL_HOME") R1D_POV_URL=$(nq "$R1D_POV_URL"); "
  for v in R1CTL_IFACE R1D_URDF R1D_MODEL R1D_SELF_DATA R1D_FLOOR_CACHE R1CTL_REST_FILE R1D_POV_EVENTS MR_NO_REC; do
    [ -n "${!v:-}" ] && envsh="${envsh}export $v=$(nq "${!v}"); "
  done
  # 2026-12-18: the paths of this line went into the tmux command raw (a space, ; or $ in a path was executed by the
  # shell tmux starts). The text of $(nq ...) is inserted as it is - it is not scanned again for expansion.
  tmux new-session -d -s ctl "${envsh}cd $(nq "$R1D_CTL_HOME") && python $(nq "$R1D_PKG")/src/r1ctl_ff.py 2>&1 | tee -a $(nq "$R1D_CTL_HOME")/log/ctl_console.log"
  sleep 7
fi
