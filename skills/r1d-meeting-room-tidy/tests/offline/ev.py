"""offline stand-in for src/ev.py: a dry run sends nothing, so the progress events are counted instead of posted.

The real module (src/ev.py) puts every event on a queue and a background thread POSTs it to $R1D_POV_EVENTS
(default http://127.0.0.1:8099/events). A dry run must not open a socket at all - the target may be a live service
on the machine that runs the checks. This stand-in keeps the same three names and the same call shape and only
counts; tests/check_package.py imports the real src/ev.py separately, so the real module is still checked."""
import atexit
import sys

count = 0


def ev(phase, title, detail="", level="info", image=None, code=None, t=None, what=None, how=None, changed=None):
    global count
    count += 1
    print("  EV (offline, not sent) %s | %s | %s" % (level, phase, title), flush=True)


def ev_flush(timeout_s=3.0):
    return True


def _report():
    if count:
        print("  EV offline: %d event(s) were not sent" % count, file=sys.stderr, flush=True)


atexit.register(_report)
