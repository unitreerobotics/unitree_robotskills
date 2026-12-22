#!/usr/bin/env python3
"""r1ctl - real-time whole-body controller daemon for the real Unitree R1 A7D, runs on the NX (PC2).

Why: the deployment package's in-process gate/backend starves on the real robot (perception shares the GIL with the
control thread -> stale commands -> refusal dead-locks). r1ctl is a separate process that owns the motors; mission /
perception processes send it targets over a local TCP JSON socket.

Interfaces MEASURED on this robot (2026-11-11, see memory r1-a7d-control-interfaces):
  upper body = rt/lowcmd (hg LowCmd, mode_pr 0, mode_machine from lowstate, CRC, mode 1 per sent slot);
  slots: waist yaw 13, L arm 15-21, R arm 22-28, head pitch 29 (+ down) / yaw 30, grippers 31 = LEFT, 33 = RIGHT
  (0.50 closed .. 5.0 open); stopping the stream -> the master holds the pose.
  base + lift = rt/cmd_vel (normalised): x 1.0 = 0.87 m/s, angular.z 1.0 = 0.785 rad/s with + = RIGHT turn,
  linear.z 1.0 = ~62 height_state units/s; rt/height_alarm bits 1 NOT_HOMED 2 LOWER 4 UPPER 8 STALL.
  heading: rt/secondary_imu rpy[2] (CCW +).

Protocol: TCP 127.0.0.1:7777, one JSON object per line, one JSON reply per line. Commands:
  {"cmd":"state"}                                   -> measured q per slot, setpoints, flags, base/lift/imu
  {"cmd":"engage"}                                  start streaming lowcmd, setpoints = measured (no jump)
  {"cmd":"release"}                                 stop streaming; the arms are driven to the hanging rest pose FIRST
                                                   unless they are already there (master holds the pose afterwards)
  {"cmd":"move","targets":{"right":[7],"left":[7],"head":[p,y],"waist":[y],"grip_left":q,"grip_right":q},
                "T":2.0}                            synchronized min-jerk to the targets (T raised to respect vmax)
  {"cmd":"hold"}                                    freeze setpoints at the current measured pose
  {"cmd":"base","vx":0.1,"wz":0.0,"ttl":0.3}        body velocity (m/s, rad/s, wz + = LEFT/CCW), auto-zero after ttl
  {"cmd":"turn","rad":0.5,"w":0.25}                 closed-loop turn on IMU yaw (+ = LEFT/CCW)
  {"cmd":"drive","m":0.30,"v":0.10}                 closed-loop straight drive on integrated state_vel x
  {"cmd":"lift","z":450,"rate":25}                  closed-loop lift to a height_state value (units/s)
  {"cmd":"stop"}                                    base + lift zero, arms hold (setpoints = measured, grippers keep
                                                   their command); a script run through d4run.py ends on it
  {"cmd":"busy"}                                    {"arm":bool,"base":bool,"lift":bool}
Safety: tracking |q_set - q_meas| > 0.35 rad on any streamed slot -> freeze at measured (event); lowstate stale
> 0.1 s -> freeze the motion and keep streaming the last setpoints (the motors hold), stale > 1.5 s -> release (stop
streaming); no client message for 3 s while a move/base/lift action runs -> stop/hold; base/lift
commands time out; lift refuses toward an active limit bit; NOT_HOMED/STALL -> lift stop.
Log: $R1D_CTL_HOME/log/<start>.jsonl (every command, every event, 10 Hz state).

ff patch (the 2026-11-25 revision of tools/r1ctl/ff/r1ctl_ff.py): optional gravity feed-forward (R1CTL_FF), min-jerk velocity in dq
(R1CTL_DQ), arm kd / sag-integral settings by env, REST from $R1D_CTL_HOME/rest_pose.json (the free-hanging pose: elbow
~1.40 rad; the old constant has the forearm horizontal and is NOT gravity-neutral), and raw motor feedback (tau_est,
dq, ioff, tau_ff, gains, cfg) in the state reply. All env switches at their defaults = the unpatched control output
(tests/test_replay.py). See the env block below.
"""
import json
import math
import os
import socket
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import geometry_msgs_msg_dds__Twist_, unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import Point32_, Twist_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import Error_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import IMUState_, LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

IFACE = os.environ.get("R1CTL_IFACE", "eth10")
PORT = int(os.environ.get("R1CTL_PORT", "7777"))
URDF = os.environ.get("R1D_URDF") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "r1d.urdf")
HZ = 200.0
ARM_J = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
GROUPS = {"left": list(range(15, 22)), "right": list(range(22, 29)), "head": [29, 30], "waist": [13],
          "grip_left": [31], "grip_right": [33]}
SLOT_NAME = {13: "waist_yaw_joint", 29: "head_pitch_joint", 30: "head_yaw_joint"}
for _b, _s in ((15, "left"), (22, "right")):
    for _k, _j in enumerate(ARM_J):
        SLOT_NAME[_b + _k] = f"{_s}_{_j}_joint"
UPPER = sorted(SLOT_NAME) + [31, 33]
KP = {13: 300.0, 29: 50.0, 30: 10.0, 31: 5.0, 33: 5.0}
KD = {13: 5.0, 29: 2.0, 30: 0.1, 31: 0.1, 33: 0.1}
for _b in (15, 22):
    for _k, (_p, _d) in enumerate(((100, 2), (100, 2), (100, 2), (100, 2), (50, 2), (50, 2), (50, 2))):
        KP[_b + _k], KD[_b + _k] = float(_p), float(_d)
VMAX = {s: 0.8 for s in UPPER}
VMAX.update({13: 0.4, 29: 0.8, 30: 0.8, 31: 1000.0, 33: 1000.0})      # grippers: no speed cap (operator 2026-11-20); the motor's own speed is the limit
TRACK_ABORT = 0.35
STALE_RELEASE_S = 1.5          # lowstate silent this long -> release (shorter gaps: hold the last setpoints)
# Hanging rest pose (measured at power-up: arms down, q ~0 with elbows ~0.05-0.2). Gravity torque is tiny here, so
# the arms do not fall when the lowcmd stream stops. NEVER stop streaming with the arms raised: the master does NOT
# hold a raised arm (both arms dropped on 2026-11-11 when the NX went offline with the arms in the ready pose).
REST = {"left": [0.15, 0.0, 0.0, 0.20, 0.0, 0.0, 0.0], "right": [0.15, 0.0, 0.0, 0.20, 0.0, 0.0, 0.0]}
GRIP_RANGE = (0.45, 5.0)
WRIST_PITCH = float(os.environ.get("R1CTL_WRIST_PITCH", "0.72"))   # r1d URDF +-0.5236; r1_a7 URDF +-1.6144 (verify on robot)
MPS_FULL, RPS_FULL, LIFT_FULL = 0.87, 0.785, 62.0     # measured: normalised 1.0 -> m/s, rad/s, height units/s
V_CAP, W_CAP, LIFT_RATE_CAP = 0.50, 0.70, 40.0      # 2026-11-25: were 0.20 / 0.40 (operator: faster on open floor)
A_UP, AW_UP = 0.35, 1.2                             # m/s2, rad/s2: the base speed is ramped UP (it used to step); slowing down is the 1.2*rem / 1.5*err law

# ---------------------------------------------------------------- ff patch (tools/r1ctl/ff, 2026-11-12)
# Every switch defaults to the unpatched behaviour (tests/test_replay.py: same inputs -> identical LowCmd fields).
#   R1CTL_FF=0..1          gravity feed-forward scale in LowCmd.tau of the 14 arm slots (armff, calibrated URDF), at the
#                          min-jerk SETPOINT (not the measured pose, not including the sag offset); default 0 = tau 0.
#   R1CTL_FF_DIR           where armff.py lives (default: <this file's dir>/ff, else this file's dir)
#   R1CTL_FF_SCALES        optional per-joint gravity scale JSON (t2_gravity fine-tune); default none
#   R1CTL_DQ=1             min-jerk velocity in LowCmd.dq of the arm slots; default 0 = dq 0
#   R1CTL_ARM_KD="4" or "4,4,4,4,2,2,2"   arm kd; default = the table above (2)
#   R1CTL_IOFF_LIM / _LIM_HEAD / _KI / _KI_TEACH / _GATE   sag integral limits / gain / gate; defaults 0.30 / 0.15 / 1.0 /
#                          0.3 / 0.30 as before (LIM applies to every non-head slot incl. the waist, as before)
#   R1CTL_REST_FILE        rest pose JSON {"left":[7],"right":[7]} (t0_rest.py writes it); default ~/r1ctl/rest_pose.json;
#                          absent -> the REST constant above. Read on every use (no restart needed), validated.
FF_SCALE = float(os.environ.get("R1CTL_FF", "0"))
DQ_FF = os.environ.get("R1CTL_DQ", "0") == "1"
IOFF_LIM = float(os.environ.get("R1CTL_IOFF_LIM", "0.30"))
IOFF_LIM_HEAD = float(os.environ.get("R1CTL_IOFF_LIM_HEAD", "0.15"))
IOFF_KI = float(os.environ.get("R1CTL_IOFF_KI", "1.0"))
IOFF_KI_TEACH = float(os.environ.get("R1CTL_IOFF_KI_TEACH", "0.3"))
IOFF_GATE = float(os.environ.get("R1CTL_IOFF_GATE", "0.30"))
CTL_HOME = os.environ.get("R1D_CTL_HOME") or os.path.expanduser("~/r1ctl")
REST_FILE = os.environ.get("R1CTL_REST_FILE", os.path.join(CTL_HOME, "rest_pose.json"))
ARM_SLOTS = list(range(15, 29))
if os.environ.get("R1CTL_ARM_KD"):
    _kdv = [float(v) for v in os.environ["R1CTL_ARM_KD"].split(",")]
    _kdv = _kdv * 7 if len(_kdv) == 1 else _kdv
    if len(_kdv) != 7 or not all(0.0 <= v <= 10.0 for v in _kdv):
        raise SystemExit(f"R1CTL_ARM_KD must be 1 or 7 values in 0..10, got {os.environ['R1CTL_ARM_KD']!r}")
    for _b in (15, 22):
        for _k in range(7):
            KD[_b + _k] = _kdv[_k]
if not 0.0 <= FF_SCALE <= 1.0 or not 0.0 <= IOFF_LIM <= 0.30 or not 0.0 <= IOFF_LIM_HEAD <= 0.15 or IOFF_KI < 0 or IOFF_KI_TEACH < 0:
    raise SystemExit("r1ctl_ff: R1CTL_FF must be 0..1, IOFF limits may only be reduced (<= 0.30 / 0.15), gains >= 0")
ARMFF = None
if FF_SCALE > 0:
    import sys as _sys
    _here = os.path.dirname(os.path.abspath(__file__))
    for _d in (os.environ.get("R1CTL_FF_DIR"), os.path.join(_here, "ff"), _here):
        if _d and os.path.exists(os.path.join(_d, "armff.py")):
            _sys.path.insert(0, _d)
            break
    import armff as _armff   # a missing / broken model must stop the start, never run silently without it
    ARMFF = _armff.ArmGravity(_armff.CAL_URDF, scales=os.environ.get("R1CTL_FF_SCALES") or None, expect_sha=_armff.CAL_SHA)
    print(f"r1ctl_ff: gravity feed-forward x{FF_SCALE} from {ARMFF.path} ({ARMFF.sha[:12]})", flush=True)
CFG = {"ff": FF_SCALE, "dq": DQ_FF, "arm_kd": [KD[s] for s in range(15, 22)], "ioff_lim": IOFF_LIM,
       "ioff_lim_head": IOFF_LIM_HEAD, "ioff_ki": IOFF_KI, "ioff_ki_teach": IOFF_KI_TEACH, "ioff_gate": IOFF_GATE,
       "rest_file": REST_FILE, "ff_sha": None if ARMFF is None else ARMFF.sha, "patch": "ff-20261112"}


def urdf_limits():
    lim = {}
    try:
        root = ET.parse(URDF).getroot()
        for j in root.iter("joint"):
            l = j.find("limit")
            if l is not None and l.get("lower") is not None:
                lim[j.get("name")] = (float(l.get("lower")), float(l.get("upper")))
    except Exception as e:  # noqa: BLE001
        print("urdf limits unavailable:", e, flush=True)
    out = {}
    for s, n in SLOT_NAME.items():
        lo, hi = lim.get(n, (-3.0, 3.0))
        m = 0.05
        lo, hi = lo + m, hi - m
        if "wrist_pitch" in n:
            # the r1d URDF says +-0.5236, the r1_a7 URDF +-1.6144; R1CTL_WRIST_PITCH (verified on the robot) overrides
            lo, hi = -WRIST_PITCH, WRIST_PITCH   # measured mechanical limit +-0.79 (both wrists)
        if n == "head_pitch_joint":
            lo, hi = max(lo, -0.10), min(hi, 0.60)
        out[s] = (lo, hi)
    out[31] = out[33] = GRIP_RANGE
    return out


class R1Ctl:
    def __init__(self):
        ChannelFactoryInitialize(0, IFACE)
        self.lock = threading.RLock()
        self.ls = None; self.ls_t = 0.0
        self.h = None; self.h_t = 0.0
        self.alarm = None
        self.sv = None; self.sv_t = 0.0
        self.imu_yaw = None
        self.odom, self.odom_yaw = [0.0, 0.0], None   # x, y (m) and unwrapped yaw (rad) since start
        self._subs = []
        for topic, T, cb in (("rt/lowstate", LowState_, self._on_ls), ("rt/height_state", Point32_, self._on_h),
                             ("rt/height_alarm", Error_, self._on_alarm), ("rt/state_vel", Twist_, self._on_sv),
                             ("rt/secondary_imu", IMUState_, self._on_imu)):
            s = ChannelSubscriber(topic, T); s.Init(cb, 10); self._subs.append(s)
        self.pub_lc = ChannelPublisher("rt/lowcmd", LowCmd_); self.pub_lc.Init()
        self.pub_cv = ChannelPublisher("rt/cmd_vel", Twist_); self.pub_cv.Init()
        self.crc = CRC()
        self.lim = urdf_limits()
        self.active = False
        self.set = {}            # slot -> current setpoint
        self.seg = None          # (t0, T, {slot: (q0, q1)})
        self.base = None         # dict(kind, ...)
        self._vx_out = 0.0; self._wz_out = 0.0     # what was sent to the base last (for the ramp)
        self.lift = None
        self.client_t = time.time()
        self.odom_x = 0.0
        self.teach = None      # None or {"slots": [...], "kp_scale": 0.3}
        os.makedirs(os.path.join(CTL_HOME, "log"), exist_ok=True)
        self.logf = open(os.path.join(CTL_HOME, "log", time.strftime("%Y%m%d_%H%M%S") + ".jsonl"), "a", buffering=1)
        self.events = []
        # 2026-12-18: how many times a client asked for a hold. `state` returns only the last five events, so a stop can
        # leave that window before the next motion command; this counter never does.
        self.stop_n = 0
        self._last_state_log = 0.0

    # ---------------------------------------------------------------- DDS callbacks
    def _on_ls(self, m): self.ls, self.ls_t = m, time.time()
    def _on_h(self, m): self.h, self.h_t = m.z, time.time()
    def _on_alarm(self, m): self.alarm = int(m.state)
    def _on_sv(self, m):
        now = time.time()
        # odometry (dynamic world model): integrate body speed along the IMU heading; frame = where r1ctl started
        if self.sv_t and self.odom_yaw is not None and now - self.sv_t < 0.2:
            dt = now - self.sv_t
            v = float(m.linear.x)
            self.odom[0] += v * math.cos(self.odom_yaw) * dt
            self.odom[1] += v * math.sin(self.odom_yaw) * dt
        self.sv, self.sv_t = (m.linear.x, m.angular.z, m.linear.z), now

    def _on_imu(self, m):
        y = float(m.rpy[2])
        if self.imu_yaw is not None:
            d = math.atan2(math.sin(y - self.imu_yaw), math.cos(y - self.imu_yaw))
            self.odom_yaw = (self.odom_yaw or 0.0) + d
        else:
            self.odom_yaw = 0.0
        self.imu_yaw = y

    def log(self, kind, **kw):
        rec = {"t": round(time.time(), 4), "kind": kind, **kw}
        self.logf.write(json.dumps(rec, default=float) + "\n")
        if kind in ("event", "error"):
            self.events = (self.events + [rec])[-50:]
            print(json.dumps(rec, default=float), flush=True)

    def meas(self, s):
        return float(self.ls.motor_state[s].q)

    # ---------------------------------------------------------------- arm / upper body
    def engage(self):
        with self.lock:
            if not self.fresh():
                raise RuntimeError("lowstate not fresh")
            self.set = {s: self.meas(s) for s in UPPER}
            self.ioff = {s: 0.0 for s in UPPER}
            self.seg, self.active = None, True
        self.log("event", what="engage")

    def rest_pose(self):
        """REST from REST_FILE when it exists and is plausible (free-hanging pose written by ff/t0_rest.py), else REST."""
        if not os.path.exists(REST_FILE):
            return REST
        try:
            j = json.load(open(REST_FILE))
            r = {g: [float(v) for v in j[g]] for g in ("left", "right")}
            for g in ("left", "right"):
                if len(r[g]) != 7 or not all(math.isfinite(v) for v in r[g]):
                    raise ValueError(f"{g}: need 7 finite values")
                for s, v in zip(GROUPS[g], r[g]):
                    lo, hi = self.lim[s]
                    if not lo <= v <= hi:
                        raise ValueError(f"slot {s} value {v:.3f} outside [{lo:.3f}, {hi:.3f}]")
                if not (abs(r[g][0]) <= 0.5 and 1.0 <= r[g][3] <= 1.9):
                    raise ValueError(f"{g}: not a hanging pose (shoulder pitch {r[g][0]:.2f}, elbow {r[g][3]:.2f})")
        except Exception as e:  # noqa: BLE001
            if getattr(self, "_rest_err", None) != str(e):
                self._rest_err = str(e)
                self.log("error", what="rest_file_rejected", file=REST_FILE, err=str(e))
            return REST
        return r

    def arms_low(self):
        """True when every arm joint is close to the hanging rest pose (safe to stop streaming)."""
        if self.ls is None:
            return False
        rest = self.rest_pose()
        return all(abs(self.meas(s) - q) < 0.35 for g in ("left", "right") for s, q in zip(GROUPS[g], rest[g]))

    def lower_to_rest(self, T=None):
        """Slow synchronized move of both arms to the hanging rest pose; blocks until done."""
        if not self.active:
            return
        rest = self.rest_pose()
        T = self.move({"left": rest["left"], "right": rest["right"]}, T)
        t_end = time.time() + T + 1.5
        while time.time() < t_end:
            self.client_t = time.time()
            time.sleep(0.05)

    def release(self, force=False):
        """Stop streaming. Lowers the arms to the hanging rest pose FIRST unless they are already low."""
        if self.active and not force and not self.arms_low():
            self.log("event", what="release_lowering_first")
            self.lower_to_rest()
        with self.lock:
            self.active, self.seg, self.teach = False, None, None
        self.log("event", what="release", arms_low=self.arms_low())

    def hold(self, why="hold"):
        with self.lock:
            if self.ls is not None:
                # arms / waist / head freeze where they ARE. The grippers keep their COMMAND (2026-11-13): a setpoint
                # equal to the measured position means zero squeeze, so every contact stop or operator stop while a
                # plate was held would have let it slip out of the fingers.
                sp = self._setpoints(time.time()) if self.active else {}
                self.set = {s: (sp[s] if (s in (31, 33) and s in sp) else self.meas(s)) for s in UPPER}
            self.seg = None
        if why == "client":
            self.stop_n += 1
        self.log("event", what="hold", why=why)

    def move(self, targets, T=None):
        with self.lock:
            if not self.active:
                raise RuntimeError("not engaged")
            self.teach = None
            goal = {}
            for g, v in targets.items():
                slots = GROUPS[g]
                vals = [v] if not isinstance(v, (list, tuple)) else list(v)
                if len(vals) != len(slots):
                    raise ValueError(f"{g}: need {len(slots)} values")
                for s, q in zip(slots, vals):
                    lo, hi = self.lim[s]
                    if not (lo <= float(q) <= hi):
                        raise ValueError(f"slot {s} ({SLOT_NAME.get(s, 'gripper')}) target {float(q):.3f} outside [{lo:.3f}, {hi:.3f}]")
                    goal[s] = float(q)
            now = time.time()
            cur = self._setpoints(now)
            Tmin = max([1.875 * abs(goal[s] - cur[s]) / VMAX[s] for s in goal] + [0.05])
            T = max(float(T or 0.0), Tmin)
            self.seg = (now, T, {s: (cur[s], goal[s]) for s in goal})
            self.set.update(cur)
        self.log("cmd", what="move", T=round(T, 3), goal={str(k): round(v, 4) for k, v in goal.items()})
        return T

    def _setpoints(self, now):
        sp = dict(self.set)
        if self.seg:
            t0, T, d = self.seg
            u = min(1.0, max(0.0, (now - t0) / T))
            s5 = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5           # min-jerk
            for s, (a, b) in d.items():
                sp[s] = a + (b - a) * s5
        return sp

    def _setvel(self, now):
        """ff patch: d/dt of the min-jerk setpoint (rad/s) for the arm slots of the running segment, else 0."""
        v = {}
        if self.seg:
            t0, T, d = self.seg
            u = (now - t0) / T
            if 0.0 < u < 1.0:
                ds5 = (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) / T
                for s, (a, b) in d.items():
                    if s in ARM_SLOTS:
                        v[s] = (b - a) * ds5
        return v

    def _ff_tau(self, sp):
        """ff patch: FF_SCALE x gravity holding torque (clipped) at the setpoint of the 14 arm slots; cached."""
        key = tuple(round(sp[s], 6) for s in ARM_SLOTS)
        if getattr(self, "_ff_cache", (None,))[0] != key:
            tau = {}
            for side, base in (("left", 15), ("right", 22)):
                for k, t in enumerate(ARMFF.feedforward(side, [sp[base + i] for i in range(7)], FF_SCALE)):
                    tau[base + k] = float(t)
            self._ff_cache = (key, tau)
        return self._ff_cache[1]

    # ---------------------------------------------------------------- base / lift
    def fresh(self):
        return self.ls is not None and time.time() - self.ls_t < 0.1

    def base_cmd(self, vx=0.0, wz=0.0, ttl=0.3):
        vx = float(np.clip(vx, -V_CAP, V_CAP)); wz = float(np.clip(wz, -W_CAP, W_CAP))
        with self.lock:
            self.base = {"kind": "vel", "vx": vx, "wz": wz, "until": time.time() + min(float(ttl), 1.0)}

    def turn(self, rad, w=0.25):
        if self.imu_yaw is None:
            raise RuntimeError("no IMU yaw")
        with self.lock:
            self.base = {"kind": "turn", "goal": self.imu_yaw + float(rad), "w": min(abs(float(w)), W_CAP),
                         "until": time.time() + 4.0 + abs(float(rad)) / max(abs(float(w)), 0.05) * 2.5}
        self.log("cmd", what="turn", rad=rad, w=w)

    def drive(self, m, v=0.1):
        with self.lock:
            self.base = {"kind": "drive", "goal": float(m), "x": 0.0, "v": min(abs(float(v)), V_CAP),
                         "until": time.time() + 4.0 + abs(float(m)) / max(abs(float(v)), 0.03) * 2.5,
                         "yaw0": self.imu_yaw}
        self.log("cmd", what="drive", m=m, v=v)

    def lift_to(self, z, rate=25.0):
        with self.lock:
            self.lift = {"goal": float(z), "rate": min(abs(float(rate)), LIFT_RATE_CAP),
                         "until": time.time() + 5.0 + abs(float(z) - float(self.h or 0)) / max(abs(float(rate)), 5) * 2}
        self.log("cmd", what="lift", z=z, rate=rate)

    def stop(self, why="stop"):
        with self.lock:
            self.base, self.lift = None, None
        self.hold(why)

    # ---------------------------------------------------------------- loop
    def loop(self):
        period = 1.0 / HZ
        nxt = time.monotonic()
        last_t = time.time()
        while True:
            t_start = time.monotonic()
            now = time.time()
            dt = now - last_t; last_t = now
            try:
                self.tick(now, dt)
            except Exception as e:  # noqa: BLE001
                self.log("error", what="tick", err=f"{type(e).__name__}: {e}")
                with self.lock:
                    self.base, self.lift = None, None
            # ff patch: longest tick over ~2 s windows (state reply "tick_ms_max"; the loop budget is 1000/HZ ms)
            _dur = (time.monotonic() - t_start) * 1000.0
            if now - getattr(self, "_tick_win", 0.0) > 2.0:
                self._tick_win, self._tick_max = now, _dur
            else:
                self._tick_max = max(getattr(self, "_tick_max", 0.0), _dur)
            nxt = max(nxt + period, t_start + 0.9 * period)
            time.sleep(max(0.0, nxt - time.monotonic()))

    def _send(self, sp, now):
        msg = unitree_hg_msg_dds__LowCmd_()
        msg.mode_pr = 0
        msg.mode_machine = int(self.ls.mode_machine)
        tau_ff = self._ff_tau(sp) if ARMFF is not None else {}
        vel = self._setvel(now) if DQ_FF else {}
        for s in UPPER:
            c = msg.motor_cmd[s]
            kp_ = KP[s] * (self.teach["kp_scale"] if (self.teach is not None and s in self.teach["slots"]) else 1.0)
            md = 0 if (s in getattr(self, '_reset', {}) and now < self._reset[s]) else 1   # motor soft reset: disable briefly
            tau_ = tau_ff.get(s, 0.0) if md == 1 else 0.0
            c.mode, c.q, c.dq, c.kp, c.kd, c.tau = md, float(sp[s] + getattr(self, "ioff", {}).get(s, 0.0)), vel.get(s, 0.0), kp_, KD[s], tau_
        self._tau_sent = tau_ff
        msg.crc = self.crc.Crc(msg)
        self.pub_lc.Write(msg)

    def tick(self, now, dt):
        with self.lock:
            moving = self.seg is not None or self.base is not None or self.lift is not None
            if moving and now - self.client_t > 3.0:
                self.base, self.lift = None, None
                if self.seg is not None:
                    self.set = self._setpoints(now); self.seg = None
                self.log("event", what="client_silent_stop")
            # ---- upper body
            if self.active:
                stale_for = (now - self.ls_t) if self.ls is not None else 9.9
                if stale_for > STALE_RELEASE_S:
                    self.active, self.seg = False, None
                    self.log("event", what="lowstate_stale_release", stale_s=round(stale_for, 3))
                elif stale_for > 0.1:
                    # 2026-11-11: two releases on ~0.1 s lowstate gaps under load. Freeze the motion and keep
                    # streaming the last setpoints (the motors hold); release only after STALE_RELEASE_S.
                    if self.seg is not None:
                        self.set = self._setpoints(now); self.seg = None
                    if not getattr(self, "_stale_hold", False):
                        self._stale_hold = True
                        self.log("event", what="lowstate_stale_hold", stale_s=round(stale_for, 3))
                    self._send(dict(self.set), now)
                else:
                    if getattr(self, "_stale_hold", False):
                        self._stale_hold = False
                        self.log("event", what="lowstate_fresh_again")
                    sp = self._setpoints(now)
                    if self.seg and now - self.seg[0] >= self.seg[1]:
                        self.set.update(sp); self.seg = None
                    # gravity sag compensation: integral offset on the commanded q while the slot is not
                    # moving (seg idle), so the MEASURED pose converges to the setpoint (elbow sags ~0.045 rad
                    # at kp 100, head ~0.024). Offset clamped to +-0.12 rad; frozen during segments.
                    if not hasattr(self, "ioff"):
                        self.ioff = {s: 0.0 for s in UPPER}
                    if self.seg is None:
                        tslots_ = set(self.teach["slots"]) if self.teach is not None else set()
                        for s in UPPER:
                            if s in (31, 33):
                                continue
                            e = sp[s] - self.meas(s)
                            lim = IOFF_LIM_HEAD if s in (29, 30) else IOFF_LIM
                            if abs(e) < IOFF_GATE:
                                k_i = IOFF_KI_TEACH if s in tslots_ else IOFF_KI   # teach: slow compensation so it holds gravity but
                                self.ioff[s] = float(np.clip(self.ioff[s] + k_i * e * dt, -lim, lim))   # does not fight the hand
                    tslots = set(self.teach["slots"]) if self.teach is not None else set()
                    faulted = [s for s in UPPER if self.ls.motor_state[s].motorstate != 0 or self.ls.motor_state[s].mode == 0]
                    if faulted and faulted != getattr(self, '_faulted', []):
                        self._faulted = faulted
                        self.set = {s: self.meas(s) for s in UPPER}; self.seg = None; self.teach = None
                        self.log("event", what="MOTOR_FAULT_freeze", slots={str(s): int(self.ls.motor_state[s].motorstate) for s in faulted})
                        try:        # the recording service shows the fault at once (the address is the package's R1D_POV_URL)
                            import urllib.request as _u
                            _u.urlopen(_u.Request((os.environ.get("R1D_POV_URL") or "http://127.0.0.1:8099") + "/events", data=json.dumps({"phase": "故障", "title": f"电机故障，已冻结：{faulted}", "detail": "motorstate 非 0 或被断使能；需检查/重启", "level": "error"}).encode(), headers={"Content-Type": "application/json"}), timeout=0.5)
                        except Exception:  # noqa: BLE001
                            pass
                    elif not faulted:
                        self._faulted = []
                    sp = self._setpoints(now)
                    bad = [(s, sp[s] - self.meas(s)) for s in UPPER if s not in tslots and abs(sp[s] - self.meas(s)) > TRACK_ABORT]
                    if bad:
                        self.set = {s: self.meas(s) for s in UPPER}; self.seg = None; sp = dict(self.set)
                        self.ioff = {s: 0.0 for s in UPPER}
                        self.log("event", what="tracking_guard_freeze", slots={str(s): round(e, 3) for s, e in bad})
                    if self.teach is not None:   # hand-guiding: setpoint follows the measured pose when pushed
                        for s_ in self.teach["slots"]:
                            e_ = self.meas(s_) - self.set[s_]
                            if abs(e_) > 0.02:
                                self.set[s_] += e_ * min(1.0, 4.0 * dt)
                        sp = self._setpoints(now)
                    self._send(sp, now)
            # ---- base + lift (50 Hz)
            if int(now * HZ) % 4 == 0:
                vx = wz = vz = 0.0
                b, L = self.base, self.lift
                if b is not None:
                    if now > b["until"]:
                        self.base = None
                        if b["kind"] != "vel":
                            self.log("event", what=f"base_{b['kind']}_timeout")
                    elif b["kind"] == "vel":
                        vx, wz = b["vx"], b["wz"]
                    elif b["kind"] == "turn":
                        err = math.atan2(math.sin(b["goal"] - self.imu_yaw), math.cos(b["goal"] - self.imu_yaw))
                        if abs(err) < 0.012:
                            self.base = None; self.log("event", what="turn_done", err=round(err, 4))
                        else:
                            wz = float(np.clip(1.5 * err, -b["w"], b["w"]))
                            if abs(wz) < 0.06: wz = math.copysign(0.06, err)
                    elif b["kind"] == "drive":
                        if self.sv is not None and now - self.sv_t < 0.3:
                            b["x"] += self.sv[0] * dt * 4
                        rem = b["goal"] - b["x"]
                        if abs(rem) < 0.005:
                            self.base = None; self.log("event", what="drive_done", x=round(b["x"], 4))
                        else:
                            vx = float(np.clip(1.2 * rem, -b["v"], b["v"]))
                            if abs(vx) < 0.03: vx = math.copysign(0.03, rem)
                            if b.get("yaw0") is not None and self.imu_yaw is not None:
                                e = math.atan2(math.sin(b["yaw0"] - self.imu_yaw), math.cos(b["yaw0"] - self.imu_yaw))
                                wz = float(np.clip(1.0 * e, -0.1, 0.1))
                if L is not None:
                    al = self.alarm or 0
                    if self.h is None or now - self.h_t > 0.3 or now > L["until"] or al & 9:
                        self.lift = None; self.log("event", what="lift_stop", alarm=al, h=self.h)
                    else:
                        err = L["goal"] - self.h
                        if abs(err) < 2.0:
                            self.lift = None; self.log("event", what="lift_done", h=round(self.h, 2))
                        elif (err > 0 and al & 4) or (err < 0 and al & 2):
                            self.lift = None; self.log("event", what="lift_limit", alarm=al)
                        else:
                            vz = float(np.clip(0.8 * err, -L["rate"], L["rate"]))
                            if abs(vz) < 4.0: vz = math.copysign(4.0, err)
                # ramp up only: a larger speed in the same direction is approached at A_UP / AW_UP (base tick = 4 dt)
                if b is not None and b.get("kind") in ("drive", "turn"):
                    if vx * self._vx_out >= 0 and abs(vx) > abs(self._vx_out):
                        vx = math.copysign(min(abs(vx), max(abs(self._vx_out), 0.03) + A_UP * 4 * dt), vx)
                    if b["kind"] == "turn" and wz * self._wz_out >= 0 and abs(wz) > abs(self._wz_out):
                        wz = math.copysign(min(abs(wz), max(abs(self._wz_out), 0.06) + AW_UP * 4 * dt), wz)
                self._vx_out, self._wz_out = vx, wz
                if b is not None or L is not None or getattr(self, "_cv_live", False):
                    m = geometry_msgs_msg_dds__Twist_()
                    m.linear.x = vx / MPS_FULL
                    m.angular.z = -wz / RPS_FULL               # robot: + = RIGHT; API: + = LEFT (CCW)
                    m.linear.z = vz / LIFT_FULL
                    self.pub_cv.Write(m)
                    self._cv_live = (b is not None or L is not None)
            if now - self._last_state_log > 0.1:
                self._last_state_log = now
                self.logf.write(json.dumps({"t": round(now, 3), "kind": "state", "active": self.active,
                                            "h": self.h, "alarm": self.alarm, "yaw": self.imu_yaw,
                                            "sv": self.sv, "q": None if self.ls is None else
                                            {str(s): round(self.meas(s), 4) for s in UPPER}}) + "\n")

    # ---------------------------------------------------------------- API
    def state(self):
        with self.lock:
            now = time.time()
            sp = self._setpoints(now) if self.active else {}
            q = {} if self.ls is None else {g: [round(self.meas(s), 4) for s in sl] for g, sl in GROUPS.items()}
            return {"ok": True, "active": self.active, "q": q,
                    "set": {g: [round(sp[s], 4) for s in sl] for g, sl in GROUPS.items()} if sp else None,
                    "moving": self.seg is not None, "base": None if self.base is None else self.base["kind"],
                    "lift": self.lift is not None, "height": self.h, "alarm": self.alarm, "yaw": self.imu_yaw,
                    "odom": [round(self.odom[0], 4), round(self.odom[1], 4), round(self.odom_yaw or 0.0, 4)],
                    "state_vel": self.sv, "ls_age": round(now - self.ls_t, 3), "events": self.events[-5:],
                    "stop_n": self.stop_n,
                    "limits": {str(s): self.lim[s] for s in UPPER},
                    # ---- ff patch: raw motor feedback for the ff/ tests (no effect on control)
                    "t": now, "ls_t": self.ls_t,
                    "q_raw": {} if self.ls is None else {g: [self.meas(s) for s in sl] for g, sl in GROUPS.items()},
                    "dq": {} if self.ls is None else {g: [float(self.ls.motor_state[s].dq) for s in sl] for g, sl in GROUPS.items()},
                    "tau_est": {} if self.ls is None else {g: [float(self.ls.motor_state[s].tau_est) for s in sl] for g, sl in GROUPS.items()},
                    "motorstate": {} if self.ls is None else {g: [int(self.ls.motor_state[s].motorstate) for s in sl] for g, sl in GROUPS.items()},
                    "set_raw": {g: [sp[s] for s in sl] for g, sl in GROUPS.items()} if sp else None,
                    "ioff": {g: [getattr(self, "ioff", {}).get(s, 0.0) for s in sl] for g, sl in GROUPS.items()},
                    "tau_ff": {g: [getattr(self, "_tau_sent", {}).get(s, 0.0) for s in sl] for g, sl in GROUPS.items()},
                    "kp": {g: [KP[s] for s in sl] for g, sl in GROUPS.items()},
                    "kd": {g: [KD[s] for s in sl] for g, sl in GROUPS.items()},
                    "teach": self.teach is not None, "tick_ms_max": round(getattr(self, "_tick_max", 0.0), 2),
                    "rest": self.rest_pose(), "cfg": CFG}

    def handle(self, req):
        self.client_t = time.time()
        c = req.get("cmd")
        if c != "state":
            self.log("cmd", what=c, req=req)
        if c == "state": return self.state()
        if c == "engage": self.engage(); return {"ok": True}
        if c == "release": self.release(); return {"ok": True}
        if c == "hold": self.hold("client"); return {"ok": True}
        if c == "move": return {"ok": True, "T": self.move(req["targets"], req.get("T"))}
        if c == "base": self.base_cmd(req.get("vx", 0.0), req.get("wz", 0.0), req.get("ttl", 0.3)); return {"ok": True}
        if c == "turn": self.turn(req["rad"], req.get("w", 0.25)); return {"ok": True}
        if c == "drive": self.drive(req["m"], req.get("v", 0.1)); return {"ok": True}
        if c == "lift": self.lift_to(req["z"], req.get("rate", 25.0)); return {"ok": True}
        if c == "stop": self.stop("client"); return {"ok": True}
        if c == "ping": return {"ok": True}
        if c == "reset_motor":
            with self.lock:
                if not self.active:
                    raise RuntimeError("engage first (other joints must be held)")
                sl = int(req["slot"])
                self._reset = {sl: time.time() + float(req.get("off_s", 0.5))}
                self.set[sl] = self.meas(sl)
            self.log("event", what="reset_motor", slot=sl)
            return {"ok": True}
        if c == "teach":
            with self.lock:
                if req.get("on"):
                    if not self.active:
                        raise RuntimeError("engage first")
                    sl = [x for g in req.get("groups", ["left", "right"]) for x in GROUPS[g]]
                    self.seg = None
                    self.teach = {"slots": sl, "kp_scale": float(min(1.0, max(0.15, req.get("kp_scale", 0.3))))}
                else:
                    self.teach = None
            self.log("event", what="teach", on=bool(req.get("on")))
            return {"ok": True}
        if c == "busy":
            with self.lock:
                return {"ok": True, "arm": self.seg is not None, "base": self.base is not None, "lift": self.lift is not None}
        return {"ok": False, "err": f"unknown cmd {c}"}

    def serve(self):
        srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", PORT)); srv.listen(4)
        print(f"r1ctl listening on 127.0.0.1:{PORT}", flush=True)
        while True:
            conn, _ = srv.accept()
            threading.Thread(target=self._client, args=(conn,), daemon=True).start()

    def _client(self, conn):
        f = conn.makefile("rw", buffering=1)
        for line in f:
            try:
                rep = self.handle(json.loads(line))
            except Exception as e:  # noqa: BLE001
                rep = {"ok": False, "err": f"{type(e).__name__}: {e}"}
                self.log("error", what="request", err=rep["err"])
            f.write(json.dumps(rep, default=float) + "\n")
        conn.close()


if __name__ == "__main__":
    c = R1Ctl()
    t0 = time.time()
    while not c.fresh() and time.time() - t0 < 5:
        time.sleep(0.05)
    print("lowstate fresh:", c.fresh(), "mode_machine", None if c.ls is None else c.ls.mode_machine, flush=True)
    threading.Thread(target=c.loop, daemon=True).start()
    import signal

    def _graceful(signum, frame):
        print("signal", signum, "- lowering arms before exit", flush=True)
        try:
            c.release()
        finally:
            os._exit(0)
    signal.signal(signal.SIGINT, _graceful)
    signal.signal(signal.SIGTERM, _graceful)
    c.serve()
