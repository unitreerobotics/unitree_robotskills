"""mrlib - robot side of the meeting-room task: one Bot object that owns the controller client, the calibrated model,
the cameras and the task state. Every verb of mr.py is a few calls on it.

Run verbs as:   cd $R1D_CTL_HOME && python $R1D_PKG/src/d4run.py $R1D_PKG/src/mr.py VERB ...     (d4run makes the dashboard stop button end it)

Conventions
  P frame      pelvis (x forward, y left, z up, origin on the waist axis, rides the lift) - everything is in P.
  table_z      table top in P = table_h - (0.339 + lift / 1000)   (PELVIS_Z0; it was 0.315 before 2026-11-20).
  state file   $R1D_MR_HOME/state.json : site (table_h, table size), station, last scan, what each hand holds, counters.
  result line  every verb ends with ONE line "VERB DONE ..." or "VERB FAILED: ..." - the agent reads only that.
No defensive refusals: a check exists only where the program needs it to know what happened (reached? held? touched?).
"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import r1c  # noqa: E402
import r1model  # noqa: E402
import sc  # noqa: E402
import mrarm  # noqa: E402

try:
    from ev import ev, ev_flush  # noqa: E402
except Exception:  # noqa: BLE001
    def ev(*a, **k): pass
    def ev_flush(*a, **k): return True

DIR = os.environ.get("R1D_MR_HOME") or os.path.expanduser("~/mr")
DATA = DIR + "/data"
PEEK = DIR + "/peek"                      # pictures the laptop pulls after every verb
STATE = DIR + "/state.json"
LOG = DIR + "/log.jsonl"                  # one line per verb: start, end, result (timing statistics come from here)
PELVIS_Z0 = 0.339   # MEASURED 2026-11-20 (was 0.315): a fingertip touching the table read 0.710 m, the stereo 0.712 m, the tape 0.735 m; the lidar (0.738) agrees with the tape - the pelvis is 2.4 cm higher than the model said
BASE_FRONT_P = 0.227 - 0.0592             # base front edge ahead of the waist axis
GRIP_MM = {"left": (14.35, -1.87), "right": (13.79, -1.01)}      # fingertip opening mm = a * reading + b (selfcal 2026-11-18)
GRIP_MAX = 4.75
GRIP_RATE = float(os.environ.get('MR_GRIP_RATE', '4.0'))      # jaw readings per second a command is spread over
SITE0 = {"table_h": 0.769, "work_lift": 530.0, "scan_lift": 800.0, "gap": 0.06, "bottle_h": 0.20,
         "walk_up": 100.0}          # mm the lift stands above the working height while the robot walks / looks with the arms down


class Fail(SystemExit):
    """a verb cannot go on; the message becomes the FAILED line"""


def open_mm(side, reading):
    a, b = GRIP_MM[side]
    return a * reading + b


def reading_for(side, mm):
    a, b = GRIP_MM[side]
    return float(np.clip((mm - b) / a, 0.5, GRIP_MAX))


def jload(path, default=None):
    try:
        return json.load(open(path))
    except Exception:  # noqa: BLE001
        return {} if default is None else default


def jsave(obj, path):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, ensure_ascii=False, indent=1, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else float(o))
    os.replace(tmp, path)


class Bot:
    def __init__(self, motion=True):
        for d in (DATA, PEEK):
            os.makedirs(d, exist_ok=True)
        self.c = r1c.R1C()
        self.cal = r1model.Cal()
        self.st = jload(STATE)
        self.st.setdefault("site", dict(SITE0))
        for k, v in SITE0.items():
            self.st["site"].setdefault(k, v)
        self.st.setdefault("hold", {"left": None, "right": None})
        self.t0 = time.time()
        self._s = None
        # MR_DRY=1: nothing is sent to the robot. Moves are printed and remembered, so a whole verb can be walked
        # through from the robot's real present state (planning, reach and collision tests are the real ones).
        self.dry = os.environ.get("MR_DRY") == "1"
        self.sim = self.st.get("_sim", {}) if self.dry else {}      # a dry walk-through carries on from the last dry verb

    # ------------------------------------------------------------ state
    def save(self):
        if self.dry:
            self.st["_sim"] = self.sim
        jsave(self.st, STATE)

    def state(self, fresh=True):
        if fresh or self._s is None:
            self._s = self.c.state()
            if self.dry:
                for k, v in self.sim.items():
                    if k == "height":
                        self._s["height"] = v
                    elif k == "odom":
                        self._s["odom"] = v
                    else:
                        self._s["q_raw"][k] = list(np.atleast_1d(v)); self._s["q"][k] = list(np.atleast_1d(v))
        return self._s

    def q(self, side):
        return np.array(self.state()["q_raw"][side], float)

    @property
    def lift_now(self):
        return float(self.state()["height"])

    @property
    def waist(self):
        return float(self.state()["q_raw"]["waist"][0])

    def table_z(self, lift=None):
        return self.st["site"]["table_h"] - (PELVIS_Z0 + (self.lift_now if lift is None else lift) / 1000.0)

    def arms(self, clear_edge=True):
        """Arms geometry at the present lift / waist, with the table as it was last seen from this station."""
        e = (self.st.get("station") or {}).get("edge_x")
        return mrarm.Arms(self.cal, self.table_z(), e if clear_edge else None, self.waist)

    def grip(self, side):
        return float(self.state()["q_raw"]["grip_" + side][0])

    # ------------------------------------------------------------ narration / gates
    def note(self, title, detail="", level="act"):
        try:
            ev("进展", title, detail, level); ev_flush(2)
        except Exception:  # noqa: BLE001
            pass
        print("NOTE:", title, "|", detail, flush=True)

    def need_rec(self):
        if os.environ.get("MR_NO_REC") == "1" or self.dry:
            return
        try:
            r = sc.rec_status()
        except Exception as e:  # noqa: BLE001
            raise Fail(f"RECORDING NOT RUNNING - dashboard not reachable ({e})")
        if not r.get("recording"):
            raise Fail("RECORDING NOT RUNNING - refusing to move the robot")

    def faults(self):
        """motor faults, without the groups listed in the state's `fault_ok` (2026-11-24: the right wrist motor tripped
        after the hand-over; the left hand finished its delivery with the right arm frozen. `start` clears the list)"""
        s = self.state()
        ok = self.st.get("fault_ok") or []
        return {g: v for g, v in s["motorstate"].items() if any(int(x) != 0 for x in v) and g not in ok}

    # ------------------------------------------------------------ motion: upper body
    def move(self, T=None, tol=0.05, wait=True, contact=None, **targets):
        """joint move (min-jerk in the controller). Returns the seconds it took. Ends the verb when a commanded joint
        does not arrive or a motor reports a fault (that is how the program knows the move did not happen).
        contact=rad: stop and return "contact" when the tracking error passes it (used to feel a surface)."""
        tg = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in targets.items()}
        if self.dry:
            self.sim.update({k: (v if isinstance(v, list) else [v]) for k, v in tg.items()})
            print("  dry move T=%s %s" % (None if T is None else round(T, 2), {k: np.round(v, 2).tolist() for k, v in tg.items()}), flush=True)
            return T or 1.0
        Tm = self.c.move(T=T, wait=False, **tg)
        if not wait:
            return Tm
        t_end = time.time() + Tm + 6
        arm = [k for k in tg if k in ("left", "right")]
        while time.time() < t_end:
            if not self.c.call("busy")["arm"]:
                break
            if contact is not None and arm:
                st = self.c.state()
                if st.get("set_raw"):
                    e = max(float(np.abs(np.array(st["q_raw"][k]) - np.array(st["set_raw"][k])).max()) for k in arm)
                    self.err_peak = max(getattr(self, "err_peak", 0.0), e)      # largest tracking error seen (a caller resets it): what free motion looks like
                    if e > contact:
                        # stop where it is WITHOUT a hold event: d4run reads "hold, why=client" as the operator stop button and
                        # kills the whole verb (2026-11-23 20:00: a grasp descent tripped 0.114 rad of tracking lag at a joint
                        # limit and the pick reported STOPPED BY OPERATOR). Move to where the arm is: that cancels the move.
                        self.c.call("move", targets={k: st["q_raw"][k] for k in arm}, T=0.3)
                        return "contact"
            time.sleep(0.03)
        else:
            self.c.call("stop")
            raise Fail("move did not finish in time (stopped)")
        chk = {k: v for k, v in tg.items() if k in ("left", "right", "waist", "head")}
        t0 = time.time()
        while True:
            s = self.state()
            bad = self.faults()
            if bad:
                self.c.call("stop")
                raise Fail(f"MOTOR FAULT {bad} - stopped")
            err = {g: float(np.abs(np.atleast_1d(s["q_raw"][g]) - np.atleast_1d(chk[g])).max()) for g in chk}
            if not err or max(err.values()) < tol:
                return Tm
            if time.time() - t0 > 2.5:
                self.c.call("stop")
                raise Fail("joints did not arrive: " + ", ".join(f"{k} off {v:.2f} rad" for k, v in err.items() if v >= tol))
            time.sleep(0.08)

    def arm_T(self, side, q1, speed=0.7, tmin=0.9):
        """seconds for a calm arm move: the largest joint step at `speed` rad/s average"""
        d = float(np.abs(np.asarray(q1, float) - self.q(side)).max())
        return max(tmin, 1.875 * d / max(0.2, speed) * 0.75)

    def set_grip(self, side, reading, T=0.7, wait=0.0, rate=None):
        if self.dry:
            self.sim["grip_" + side] = [float(reading)]
            return
        want = float(np.clip(reading, 0.47, GRIP_MAX))
        # MEASURED 2026-11-20 16:00: with the controller's gripper speed cap gone, a full-open command over 0.3 s left
        # the jaws shut (0.51 -> 0.57 after 1 s) - the gripper does not follow a setpoint that jumps. The command is
        # therefore spread over the time the jaws need at GRIP_RATE readings / s (found by trying on the robot, 2026-11-20).
        T = max(float(T), abs(want - self.grip(side)) / GRIP_RATE) if rate is None else float(rate)
        Tm = self.c.move(T=T, wait=False, **{"grip_" + side: want})
        # the controller takes as long as the gripper's speed limit needs (0.5 -> 4.73 is 2 s), not the T asked; a move
        # sent before it ends freezes the gripper where it is. MEASURED 2026-11-20: every grasp of the day went in with
        # the jaws about 20 mm open instead of 66 because this slept only T.
        t_end = time.time() + max(float(T), float(Tm or 0.0)) + 2.5
        time.sleep(min(float(T), 0.15))
        last, still = None, 0
        while time.time() < t_end:                  # until the jaws are there, or have stopped on something
            got = self.grip(side)
            if abs(got - want) < 0.12:
                break
            still = still + 1 if (last is not None and abs(got - last) < 0.01) else 0
            if still >= 4 and time.time() > t_end - 2.5:
                break
            last = got
            time.sleep(0.05)
        time.sleep(wait)
        got = self.grip(side)
        if abs(got - want) > 0.25 and want > 0.6:
            print("  note: %s gripper asked %.2f (%.0f mm), reads %.2f (%.0f mm)" % (side, want, open_mm(side, want), got, open_mm(side, got)), flush=True)

    def close_on(self, side, squeeze=0.30, T=0.9):
        """close until the fingers stall on something. Returns (held, width_mm, reading). Keeps a constant squeeze:
        the command stays `squeeze` below where the fingers stopped."""
        if self.dry:
            self.sim["grip_" + side] = [2.2]
            return True, open_mm(side, 2.2), 2.2
        self.c.move(T=T, wait=False, **{"grip_" + side: 0.5})
        time.sleep(T + 0.15)
        last = None
        for _ in range(12):
            r = self.grip(side)
            if last is not None and abs(r - last) < 0.012:
                break
            last = r; time.sleep(0.12)
        r = self.grip(side)
        held = r > 0.62
        if held:
            self.c.move(T=0.2, wait=False, **{"grip_" + side: max(0.5, r - squeeze)})
            time.sleep(0.25)
        return held, max(0.0, open_mm(side, r)), r

    def still_held(self, side):
        return self.grip(side) > 0.60

    def closed_further(self, side, r0, by=0.24):
        """True when the jaws read more than `by` below r0, the reading at which they stopped on the thing. close_on leaves
        the command 0.30 below that reading: jaws with nothing between them go to that command (0.30 lower), jaws that
        still hold the thing cannot. `by` is set close to the 0.30 on purpose: a thing that only shifted between the fingers
        is NOT called lost (calling a held thing lost would open the jaws on it).
        MEASURED 2026-11-30 (controller 10 Hz log, 16 grasps of the day): pen and remote held: 0.04-0.06 lower a few seconds
        after the lift; full bottle by its body 0.11-0.13; empty lying bottle 0.22-0.23 (soft: do NOT use this for it);
        the remote that was reported held and was not in the hand (17:23): 2.67 at the stall, 2.36 from 0.6 s after the lift."""
        return (not self.dry) and self.grip(side) < float(r0) - float(by)

    # ------------------------------------------------------------ head
    def head_to(self, p, y):
        """measuring look: the yaw joint has ~50 mrad of play, always arrive with the yaw increasing (selfcal rule)"""
        p = float(np.clip(p, -0.09, 0.57)); y = float(np.clip(y, -1.9, 1.9))
        if self.dry:                              # the real head stays where it is, so pictures keep matching the readings
            return
        sc.head_to(self.c, p, y)
        time.sleep(0.25)

    def head_front(self, pitch=0.42):
        """head back to straight ahead. Operator 2026-11-19: after looking to a side the head goes back to the middle -
        it must not stay turned while the robot drives or stands; turned only while a look or a job needs it."""
        if self.dry:
            return
        s = self.state()
        yaw = float(s["q_raw"]["head"][1])
        if not s["active"] or abs(yaw) < 0.08:
            return
        T = max(0.8, abs(yaw) / 1.2)
        self.c.move(T=T, wait=False, head=[float(pitch), 0.0])
        time.sleep(T + 0.1)

    def aim(self, pt):
        """(pitch, yaw) that put the point pt (P) in the middle of the left eye"""
        from scipy.optimize import least_squares
        w = self.waist
        pt = np.asarray(pt, float)

        def res(v):
            T = self.cal.head_cam(v[0], v[1], w, eye="left")
            d = T[:3, :3].T @ (pt - T[:3, 3])
            return [d[0] / max(1e-6, d[2]), d[1] / max(1e-6, d[2])]
        r = least_squares(res, [0.4, 0.0], bounds=([-0.09, -1.9], [0.57, 1.9]))
        return float(r.x[0]), float(r.x[1])

    def gaze(self, pt, T=0.6):
        """look at a point - for the look of it (not a measurement): one quick head move, not waited for"""
        try:
            p, y = self.aim(pt)
            # operator 2026-11-20 evening: the head FACES the target of a grasp / a placement and is there before the
            # hand goes (was one quick move that was not waited for)
            self.head_to(p, y)
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------ base / lift
    def lift_to(self, z, rate=38.0):
        if self.dry:
            self.sim["height"] = float(z)
            return float(z)
        if abs(self.lift_now - z) > 4:
            self.c.lift(float(z), rate=rate)
            time.sleep(0.3)
        return self.lift_now

    def drive(self, m, v=None):
        """straight, true metres (+ forward). Returns the metres the odometry says it moved."""
        if abs(m) < 0.004:
            return 0.0
        if m < 0 and getattr(self, "rear_check", None) is not None and not self.dry:
            m = self.rear_check(m)                  # operator 2026-11-20: "后退的时候也得注意避障"
            if abs(m) < 0.004:
                return 0.0
        self.head_front()                           # never drive with the head turned
        o0 = np.array(self.state()["odom"], float)
        if self.dry:
            self.sim["odom"] = [o0[0] + m * math.cos(o0[2]), o0[1] + m * math.sin(o0[2]), o0[2]]
            print("  dry drive %+.3f" % m, flush=True)
            return m
        v = v or (0.16 if abs(m) > 0.25 else 0.08 if abs(m) > 0.06 else 0.04)
        self.c.drive(float(m), v=v)
        time.sleep(0.5)
        o1 = np.array(self.state()["odom"], float)
        d = float((o1[:2] - o0[:2]) @ np.array([math.cos(o0[2]), math.sin(o0[2])]))
        if abs(m) > 0.05 and abs(d) < 0.4 * abs(m):
            raise Fail(f"base did not move: asked {m:+.2f} m, odometry {d:+.3f} m")
        return d

    def turn(self, rad, w=None):
        """in place, + = left. Checked against the heading by r1c.turn (BaseStall); returns the radians turned."""
        if abs(rad) < 0.008:
            return 0.0
        self.head_front()
        y0 = self.state()["odom"][2]
        if self.dry:
            o = list(self.state()["odom"]); o[2] += rad; self.sim["odom"] = o
            print("  dry turn %+.3f" % rad, flush=True)
            return rad
        try:
            self.c.turn(float(rad), w=w or (0.35 if abs(rad) > 0.5 else 0.2))
        except r1c.BaseStall as e:
            raise Fail(f"turn did not happen: {e}")
        time.sleep(0.4)
        return float(self.state()["odom"][2] - y0)

    # ------------------------------------------------------------ cameras
    def view(self, n=2, yaw0=0.0):
        """mrsee.View of what the head sees now (raw stereo pair + head / waist / lift readings)"""
        import cams
        import mrsee
        s = self.state()
        L = cams.head_frames("left", n)[-1]; R = cams.head_frames("right", n)[-1]
        return mrsee.View(self.cal, L, R, s["q_raw"]["head"], s["q_raw"]["waist"][0], s["height"], yaw0=yaw0)

    def peek(self, name, img=None, src=None):
        """leave a picture for the laptop: a numpy image, or a dashboard snapshot (src = head / wrist_left / ...)"""
        import cv2
        try:
            if img is not None:
                cv2.imwrite(f"{PEEK}/{name}.jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])
            else:
                open(f"{PEEK}/{name}.jpg", "wb").write(sc.snap_bytes(src or "head"))
        except Exception as e:  # noqa: BLE001
            print("peek failed", name, e, flush=True)

    # ------------------------------------------------------------ postures
    def engage(self):
        s = self.state()
        if s["active"] or self.dry:
            return False
        if not (s["q"]["left"][3] > 1.2 and s["q"]["right"][3] > 1.2):
            raise Fail("arms are neither hanging nor under control - lower them by hand first")
        self.c.engage(); time.sleep(0.4)
        return True

    def to_init(self, T=None, sides=("left", "right")):
        """both arms to the operator's INIT posture, jaws closed"""
        tg = {s: mrarm.INIT[s] for s in sides}
        T = T or max(self.arm_T(s, mrarm.INIT[s], speed=0.6, tmin=1.2) for s in sides)
        tg.update({"grip_" + s: 0.5 for s in sides if not self.st["hold"].get(s)})
        return self.move(T=T, tol=0.06, **tg)

    def at_init(self, side, tol=0.08):
        return float(np.abs(self.q(side) - np.array(mrarm.INIT[side])).max()) < tol

    def arms_hanging(self):
        s = self.state()
        return s["q_raw"]["left"][3] > 1.1 and s["q_raw"]["right"][3] > 1.1


def run(verb, fn, argv):
    """wrap a verb: timing log, the one result line, exit code"""
    t0 = time.time()
    rec = {"t": t0, "verb": verb, "args": argv}
    try:
        out = fn()
        line = f"{verb.upper()} DONE {out or ''}".rstrip()
        rec["ok"] = True
    except Fail as e:
        line = f"{verb.upper()} FAILED: {e}"
        rec["ok"] = False
    except SystemExit as e:                     # stop button (d4run), controller refusals
        line = f"{verb.upper()} FAILED: {e}"
        rec["ok"] = False
    except Exception as e:  # noqa: BLE001
        if os.environ.get("MR_DRY") != "1":      # 2026-12-18: a dry walk-through prints the one result line only
            import traceback
            traceback.print_exc()
        line = f"{verb.upper()} FAILED: {type(e).__name__}: {str(e)[:200]}"
        rec["ok"] = False
    if "not engaged" in line:
        # 2026-11-30 20:06: the controller let go by itself (lowstate_stale_release, no fault); a sub-agent got this bare
        # line for its first command, did not know what it meant, and the robot stood for 6 minutes
        line += (" | THE CONTROLLER IS NOT HOLDING THE ROBOT - nothing was moved. It is released after park, after the dashboard stop, after a"
                 " controller restart - or it let go BY ITSELF because the robot's low-level data stopped for more than 1.5 s (2026-11-30 20:06:"
                 " the NX network port to the robot hung for 5 s; no fault). With FAULTS [] in status it is not a motor fault."
                 " A sub-agent: send nothing more and hand back NOW with this line. The main session: status, then start, then down, then the job again")
    rec.update(dt=round(time.time() - t0, 2), line=line)
    if os.environ.get("MR_DRY") != "1":          # dry walk-throughs stay out of the timing statistics
        try:
            with open(LOG, "a") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        except Exception:  # noqa: BLE001
            pass
    print(line, flush=True)
    return 0 if rec["ok"] else 1
