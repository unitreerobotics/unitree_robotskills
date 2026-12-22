"""recover - what the dashboard stop button does after the stop (was stop_recover.py; operator, 2026-11-14 16:10):
"直接停下来，手臂自然下垂就行" -> release: the controller lowers both arms to the measured hanging pose and stops
torque (motors cool down). Nothing else: no back-off, no hand retreat, no jaw test.
  python -m r1d_plates.recover          run           (bin/stop_recover.py: the name the dashboard expects)
  python -m r1d_plates.recover --dry    print the state only
The dashboard (pov.py) starts $POV_STOP_RECOVER, default ~/r1ctl/stop_recover.py: point it at
<package>/src/r1d_plates/bin/stop_recover.py to use this copy."""
import sys
import time

from . import client as r1c
from .events import ev, ev_flush


def main(dry=False):
    c = r1c.R1C()
    s = c.state()
    print("state: active", s["active"], "elbows", round(s["q"]["left"][3], 2), round(s["q"]["right"][3], 2), flush=True)
    if not s["active"]:
        return "RECOVER SKIPPED: not engaged (arms already without torque)"
    if dry:
        return "DRY DONE: would release (arms down, torque off)"
    c.release()
    time.sleep(1.0)
    s = c.state()
    ev("进展", "停止：双臂已自然下垂，电机不出力", f"肘部 {s['q']['left'][3]:.2f} / {s['q']['right'][3]:.2f}。再开工要重新 start", "ok")
    ev_flush(2)
    return "RECOVER DONE: arms down, torque off"


def run(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    try:
        print(main(dry="--dry" in argv), flush=True)
    except Exception as err:  # noqa: BLE001
        print("RECOVER FAILED:", type(err).__name__, str(err)[:300], flush=True)


if __name__ == "__main__":
    run()
