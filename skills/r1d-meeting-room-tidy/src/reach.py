"""reach - offline (no motion): where can a hand make a top-down grasp?  python reach.py [LIFT] [TABLE_H] [GAP]
For fingertip heights above the table: a map x (ahead of the waist axis) by y of the SMALLEST finger lean from the
vertical (degrees / 10, one digit) with which the pose is reachable, for closing direction along x ("a") and along
y ("b"). "." = not reachable up to 60 deg. Run on the NX (needs scipy)."""
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import r1model  # noqa: E402
import mrarm  # noqa: E402

lift = float(sys.argv[1]) if len(sys.argv) > 1 else 530.0
table_h = float(sys.argv[2]) if len(sys.argv) > 2 else 0.745
gap = float(sys.argv[3]) if len(sys.argv) > 3 else 0.09
tz = table_h - (0.339 + lift / 1000.0)      # 2026-12-21: mrlib.PELVIS_Z0, what the robot code uses since 2026-11-20 (it was 0.315). REACH_IN = 0.27 in mr.py was computed on 2026-11-19 with 0.315: a map printed now is for a plane 24 mm lower and may differ from that one
edge = 0.168 + gap
C = r1model.Cal()
t0 = time.time()
L = mrarm.seed_table(C)
print("seed table: %d postures (%.0f s)" % (len(L["q"]), time.time() - t0), flush=True)
A = mrarm.Arms(C, tz, edge)
print("lift %.0f table_z %.3f edge_x %.3f" % (lift, tz, edge), flush=True)
xs = np.arange(edge + 0.03, edge + 0.66, 0.06)
ys = np.arange(0.60, -0.151, -0.10)
TILTS = (0.0, 0.25, 0.5, 0.75, 1.0)
for hz in (0.005, 0.20):
    print("--- left hand, fingertip %.0f mm above the table. columns y = %s" % (hz * 1000, "  ".join("%+.2f" % y for y in ys)), flush=True)
    for x in xs:
        row = ""
        for y in ys:
            cell = ""
            for yaw in (0.0, math.pi / 2):
                got = "."
                for tilt in TILTS:
                    q, info = A.top("left", (x, y), tz + hz, yaw, tilt=tilt, clear=-0.03)
                    if q is not None:
                        got = str(int(round(math.degrees(tilt) / 10)))
                        break
                cell += got
            row += "  " + cell + "   "
        print("x %.2f (%.2f past edge) %s" % (x, x - edge, row), flush=True)
print("%.0f s" % (time.time() - t0), flush=True)
