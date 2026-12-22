"""d4run - run a motion script so that an operator stop also ends it.   usage: python d4run.py SCRIPT [args...]

A stop sent to r1ctl is logged there as the event hold / why=client. A stopper that kills scripts by file name gets
only the ones on its own list (sidepick.py, kitchen.py, fixapproach.py, auto.py, run2.py, ...); a script that is not on
that list (calgrasp.py, the small step files of 2026-11-12) would simply send its next motion command. Run through this
file, every motion command first looks at r1ctl's recent events: a hold / why=client newer than this process -> exit
at once, nothing more is sent (arms stay held by r1ctl, grippers keep their command).  2026-11-14.

2026-12-18: r1ctl keeps 50 events but `state` returns only the last five, so a stop could be pushed out of that window
before the next motion command and the script went on. The controller now also counts client holds (`stop_n` in
`state`, a counter that is never truncated): a count that differs from the one this process read first is a stop too.
A controller without `stop_n` (an older one) falls back to the events list alone."""
import runpy
import sys
import time

import r1c

T0 = time.time()
MOTION = {"move", "turn", "drive", "lift", "base", "engage"}
STOP_N0 = None            # r1ctl's count of client holds, as this process read it first
_call = r1c.R1C.call
_state = r1c.R1C.state


def _stop_since_start(s):
    """has a client hold happened since this process started? -> (stopped, seconds after the start | None)"""
    global STOP_N0
    n = s.get("stop_n")
    if n is not None and STOP_N0 is None:
        STOP_N0 = n
    hit = [e for e in (s.get("events") or []) if e.get("what") == "hold" and e.get("why") == "client" and e.get("t", 0) > T0]
    if hit:
        return True, hit[-1]["t"] - T0
    if n is not None and n != STOP_N0:
        return True, time.time() - T0
    return False, None


def state(self):
    s = _state(self)
    _stop_since_start(s)                                 # remembers the first count; never stops anything by itself
    return s


def call(self, cmd, **kw):
    if cmd in MOTION:
        stopped, dt = _stop_since_start(_call(self, "state"))
        if stopped:
            print("D4RUN: stop seen %.1f s after start - no further motion commands, exiting (refused: %s)" % (dt, cmd), flush=True)
            raise SystemExit("STOPPED BY OPERATOR")
    return _call(self, cmd, **kw)


r1c.R1C.call = call
r1c.R1C.state = state
sys.argv = sys.argv[1:]
runpy.run_path(sys.argv[0], run_name="__main__")
