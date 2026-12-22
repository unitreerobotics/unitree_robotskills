# nx_preflight.sh - NX-side, read-only: motor faults / temperatures, battery, controller, perception, recording, disk.
# Sent by `r1.sh preflight` after r1.sh's header (env.sh sourced, PYTHONPATH = the package, cd $R1CTL_HOME).
# Same checks as _site1111/preflight.sh of 2026-11-14; paths come from the package (r1d_plates.paths).
timeout 20 python - <<'PY' 2>&1 | grep -v "^EV" | tail -12
import os, time, sys
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
import unitree_sdk2py.idl.unitree_hg.msg.dds_ as HG
ChannelFactoryInitialize(0, os.environ.get("R1_NX_IFACE") or "eth10")     # .env: R1_NX_IFACE (default eth10)
got = {}
s0 = ChannelSubscriber("rt/lowstate", HG.LowState_); s0.Init(lambda m: got.__setitem__("ls", m), 2)
s1 = ChannelSubscriber("rt/lf/bmsstate", HG.BmsState_); s1.Init(lambda m: got.__setitem__("bms", m), 2)
t0 = time.time()
while ("ls" not in got or "bms" not in got) and time.time() - t0 < 8: time.sleep(0.05)
if "ls" not in got:
    print("NO LOWSTATE"); sys.exit()
time.sleep(0.4); m = got["ls"]; b = got.get("bms")
print("mode_machine", m.mode_machine, "| BMS mA", None if b is None else b.current, "soc", None if b is None else b.soc)
idx = [0, 1, 12, 13] + list(range(15, 32)) + [33]
bad = [(i, m.motor_state[i].mode, m.motor_state[i].motorstate) for i in idx if m.motor_state[i].mode != 1 or m.motor_state[i].motorstate != 0]
print("FAULTS", bad, "| max temp", max(max(m.motor_state[i].temperature) for i in idx), "| R2 (slot 24) temp", list(m.motor_state[24].temperature),
      "| L2", list(m.motor_state[17].temperature))
PY
python3 - <<'PY'
import json, time, shutil, urllib.request, os
from r1d_plates import client as r1c, paths
s = r1c.R1C().state()
print("r1ctl: active", s["active"], "height", round(s["height"]), "odom", s["odom"], "elbows", round(s["q"]["left"][3], 2), round(s["q"]["right"][3], 2),
      "head", s["q"]["head"], "waist", s["q"]["waist"], "grips", s["q"]["grip_left"], s["q"]["grip_right"])
d = json.load(open(paths.SEE_LATEST))
print("see: age", round(time.time() - d['t_result'], 1), "plates", [(p['color'], p['center_manip'][:2], p.get('radius_err_mm'), p.get('confidence')) for p in d.get('plates') or []])
print("see desk:", {k: d['desk'].get(k) for k in ('found', 'edge_x', 'edge_yaw', 'height_above_floor_measured', 'z_manip_used')})
r = json.loads(urllib.request.urlopen(paths.POV_URL + "/rec/status", timeout=4).read())
print("rec: recording", r.get("recording"), "| sources", {k: (v.get("state"), v.get("fps")) for k, v in r.get("sources", {}).items()})
pov = os.path.expanduser(os.environ.get("R1_NX_POV_DIR") or "~/r1d_pov")
print("disk free GB", round(shutil.disk_usage(pov).free / 1e9), "| stop button enabled", os.path.exists(pov + "/stop_button_enabled"))
print("desk.json", open(paths.DESK_FILE).read()[:260].replace("\n", " "))
PY
