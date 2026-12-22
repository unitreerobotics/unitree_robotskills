"""temps - read-only: motor temperatures, faults, battery.   python temps.py"""
import sys
import time

import unitree_sdk2py.idl.unitree_hg.msg.dds_ as HG
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber

ChannelFactoryInitialize(0, "eth10")
got = {}
s0 = ChannelSubscriber("rt/lowstate", HG.LowState_); s0.Init(lambda m: got.__setitem__("ls", m), 2)
s1 = ChannelSubscriber("rt/lf/bmsstate", HG.BmsState_); s1.Init(lambda m: got.__setitem__("bms", m), 2)
t0 = time.time()
while ("ls" not in got or "bms" not in got) and time.time() - t0 < 6:
    time.sleep(0.05)
if "ls" not in got:
    print("NO LOWSTATE"); sys.exit()
m, b = got["ls"], got.get("bms")
idx = [13] + list(range(15, 32)) + [33]
T = {i: max(m.motor_state[i].temperature) for i in idx}
bad = [(i, m.motor_state[i].mode, m.motor_state[i].motorstate) for i in idx if m.motor_state[i].mode != 1 or m.motor_state[i].motorstate != 0]
print("TEMPS max %d | L arm %s | R arm %s | waist %d head %s | FAULTS %s | BMS mA %s soc %s" % (
    max(T.values()), [T[i] for i in range(15, 22)], [T[i] for i in range(22, 29)], T[13], [T[29], T[30]], bad,
    None if b is None else b.current, None if b is None else b.soc), flush=True)
