#!/usr/bin/env python3
"""Robot-side launcher: `python stop_recover.py ARGS` = `python -m r1d_plates.recover ARGS`.

It keeps the file name the scripts had on 2026-11-14 because the recording dashboard's stop button (pov.py STOP_SCRIPTS)
finds and kills motion scripts by that name; `python -m ...` would not be found. r1.sh uses these launchers."""
import os
import sys

sys.path[0] = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # .../src instead of bin/
from r1d_plates.recover import run  # noqa: E402

run()
