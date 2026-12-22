#!/usr/bin/env python3
"""Robot-side launcher: `python d4step.py STEP ARGS` = the 2026-11-14 `python d4run.py d4step.py STEP ARGS`
(r1d_plates.startpark with the operator-stop watch of d4run.py installed).

It keeps the file name because the recording dashboard's stop button (pov.py STOP_SCRIPTS) finds and kills motion
scripts by that name. The stop watch counts events from the start of this process, as d4run.py did."""
import time

T0 = time.time()
import os  # noqa: E402
import sys  # noqa: E402

sys.path[0] = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # .../src instead of bin/
from r1d_plates import startpark  # noqa: E402

startpark.install_stop_watch(T0)
startpark.main(sys.argv[1:])
