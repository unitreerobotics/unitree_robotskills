# start_controller.sh - start the controller on the NX if no controller process exists (never a second one).
# Runs ON the NX: `r1.sh ctl` sends this file (after its header), or on the NX itself:
#     bash ~/r1d_plates/scripts/start_controller.sh
# Same start command as 2026-11-14 (tmux session `ctl`, cwd ~/r1ctl, console log ~/r1ctl/log/ctl_console.log); only the
# controller file now comes from the package. Without R1CTL_* environment variables it runs with its defaults
# (no gravity feed-forward), as on 2026-11-14.
R1D_PKG="${R1D_PKG:-$HOME/r1d_plates}"
R1CTL_HOME="${R1CTL_HOME:-$HOME/r1ctl}"
R1_NX_ENV_SH="${R1_NX_ENV_SH:-$HOME/r1d_s5/env.sh}"
if pgrep -f "r1ctl(_ff)?[.]py" >/dev/null; then echo "controller already running - not starting another"; else
  mkdir -p "$R1CTL_HOME/log"
  tmux kill-session -t ctl 2>/dev/null
  tmux new-session -d -s ctl "source $R1_NX_ENV_SH >/dev/null; unset R1D_ARM_LOWCMD; cd $R1CTL_HOME && python $R1D_PKG/src/r1d_plates/controller/r1ctl_ff.py 2>&1 | tee -a $R1CTL_HOME/log/ctl_console.log"
  sleep 7
fi
