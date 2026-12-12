"""Real R1-D over Unitree DDS; every motion goes through `tick`, which enforces arming and stop.

  rt/cmd_vel        Twist in [-1, 1]: linear.x * gear vmax, linear.z * 0.08 m/s (lift), angular.z * 1.2 rad/s
  rt/state_vel      measured velocity on the same scales; dead zones 0.005 linear, 0.02 angular
  rt/height_state   lift z in mm; trusted only with height_alarm NotHomed clear and z != 0
  rt/height_alarm   source 200; bits NotHomed, Lower, Upper, Stall
  rt/secondary_imu  roll, pitch, yaw (rt/lowstate's own imu_state is all zeros)
  rt/lowstate       arm, waist, head and gripper joints
  rt/lowcmd         arms 15-28, waist 13, head 29-30, grippers 31/33 once vendor mode is off (rt/arm_sdk moves nothing)
"""
from __future__ import annotations

import math
import shutil
import subprocess
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterator, List, Optional, Sequence, Tuple

import numpy as np

from robot.clock import RealClock
from motion.drive import OVERSHOOT_MIN_M, OVERSHOOT_SPEED_MPS, wrap
from robot.hal import ArmMotion, Blocked, CameraFrame, GripState, LinkFault, Pose2D, Robot, Tick, TooClose
from robot.config import load_profile

CMD_HZ = 50.0
FULL_SPEED_MPS = 1.0       # linear.x = 1 in mid gear (m/s); profile base.gear_vmax_mps
FULL_TURN_RADPS = 1.2
TURN_SIGN = -1.0           # positive angular.z turns right on this robot, so the sign is flipped (base.turn_sign)
COLUMN_MPS = 0.08          # lift speed at linear.z = 1 (m/s)
LIFT_CMD = 0.4             # normalized lift command, about 3 cm/s
LIFT_TOL_M = 0.005
LIFT_MAX_M = 0.835         # just under the ~0.84 m soft limit (m)
ALARM_NOT_HOMED, ALARM_LOWER, ALARM_UPPER, ALARM_STALL = 1, 2, 4, 8
FEEDBACK_MAX_AGE = 0.3
ARM_TRACK_ERR = 0.15       # command-to-measured lag that stops a move (rad); not a force measurement
PATH_STEP_RAD = 0.03       # self-clearance check step along a joint move (rad)
SELF_CLEARANCE_M = 0.01    # closest an arm link may come to the robot's own body (m)
TILT_MAX_AGE = 1.0         # oldest roll and pitch used (s)
# The IMU heading drifts while standing, so only its change during one move or turn is used (R1dBase._by_imu).
IMU_MAX_AGE = 0.3          # oldest heading used (s)
IMU_CONFLICT_RAD = 0.10    # IMU turning against the wheels by this much is distrusted for the run (rad)
IMU_JUMP_RAD = 0.35        # change between two reads treated as a glitch (rad)
TURN_COAST_S = 0.3         # wait after a move or turn before reading its final IMU angle (s)
# A turn can stick with the casters across it; driving slowly the way of the last straight move swivels them free.
TURN_FOLLOW_RAD = math.radians(2.0)  # body turn that counts as still turning
TURN_STUCK_RAD = math.radians(20.0)  # wheel turn without body turn before the turn drives on
TURN_STALL_RAD = math.radians(35.0)  # wheel turn without body turn that stops a turn unable to drive on
ARC_MPS, ARC_RADPS = 0.05, 0.15      # driving on: speed (m/s, mid gear) and turn rate (rad/s)
ARC_MAX_M = 0.10                     # driving on: at most this far (m)
ARC_FREED_RAD = math.radians(5.0)    # driving on: until the body has turned this much further
# A straight move after a turn drifts that way (casters), so the IMU steers it back to its starting heading.
HEADING_HOLD = 2.0         # steering gain: rad/s per rad off the starting heading
HEADING_HOLD_MAX_RADPS = 0.3
HEADING_HOLD_MIN_RADIUS_M = 0.4  # tightest steering radius (m): a slow move steered harder stalls
# The casters drag the body round at a fast start: the first MOVE_START_M is driven at MOVE_START_MPS at most.
MOVE_START_MPS = 0.05
MOVE_START_M = 0.04
# go_to tolerances are tight: a degree off the bearing is 1.7 cm across a metre.
GO_TO_ARRIVE_M = 0.01       # closer than this, no leg is driven (m)
GO_TO_LEG_TOL_M = 0.003
GO_TO_TURN_TOL_RAD = math.radians(0.25)
GO_TO_BACK_MAX_M = 0.5      # a point behind is backed to only this close: nothing is seen behind (m)
HEAD_YAW_OVERSHOOT = 0.06  # rad, above the ~0.041 rad head yaw backlash
HEAD_PITCH_OVERSHOOT = 0.06  # rad; pitch backlash not measured
HEAD_MAX_LAG = 0.15  # rad a head joint's command may lead the joint (R1dJoints)
WAIST_SLOT = 13
WAIST_LIMIT = (-0.6109, 0.6109)  # rad, Unitree's documented waist yaw limit (the URDF's +-2.618 is wider)
# rt/lowcmd (kp, kd): arms and head per Unitree's example, grippers per the Dex1 test; waist stiff, more damping.
_ARM_KP, _ARM_KD = (100, 100, 100, 100, 50, 50, 50), (2, 2, 2, 2, 2, 2, 2)
LOWCMD_GAINS = {**{s: (_ARM_KP[i], _ARM_KD[i]) for i, s in enumerate(range(15, 22))},
                **{s: (_ARM_KP[i], _ARM_KD[i]) for i, s in enumerate(range(22, 29))},
                WAIST_SLOT: (100, 3), 29: (50, 2), 30: (10, 0.1), 31: (5, 0.05), 33: (5, 0.05)}
ARM_SLOTS7 = {"left": list(range(15, 22)), "right": list(range(22, 29))}
# Gravity feedforward (rt/lowcmd tau) cap per arm joint (N m), so a model error cannot command a large torque.
TAU_FF_MAX = (15.0, 15.0, 15.0, 15.0, 4.0, 4.0, 4.0)
# The real arm is heavier than the model, so R1dArm.settle learns a feedforward gain per arm.
GRAVITY_GAIN_RANGE = (0.6, 2.0)   # allowed learned gain
SETTLE_STEP_GAIN = 0.5            # max gain change per settle, bounding the push if the lag was a contact
SETTLE_MIN_TAU = 1.5              # N m; below this model torque a joint's lag is friction and is ignored
SETTLE_DONE_RAD = 0.006           # rad; a joint this close to its target needs no settling
FF_PERIOD_S = 0.05         # feedforward update period (s)
FF_STALE_S = 0.5           # feedforward older than this is dropped, tau 0 (s)


@dataclass
class Feedback:
    """Latest messages with arrival times. Filled by DDS callbacks, read by the parts."""
    values: Dict[str, object] = field(default_factory=dict)
    stamps: Dict[str, float] = field(default_factory=dict)
    lock: threading.Lock = field(default_factory=threading.Lock)

    def put(self, key: str, value: object) -> None:
        with self.lock:
            self.values[key] = value
            self.stamps[key] = time.monotonic()

    def get(self, key: str, max_age: float = FEEDBACK_MAX_AGE):
        with self.lock:
            if key not in self.values:
                raise RuntimeError(f"no {key} feedback")
            age = time.monotonic() - self.stamps[key]
            if age > max_age:
                raise RuntimeError(f"{key} feedback is {age:.2f} s old")
            return self.values[key]


class R1dBase:
    """Base with odometry from the wheel feedback (rt/state_vel), heading by the IMU during each move or turn.

    pose() starts at (0, 0, 0) and never jumps. Commands and odometry assume gear_vmax: keep the base in mid gear."""

    def __init__(self, fb: Feedback, send_twist: Callable[[float, float, float], None], limits: Tuple[float, float],
                 gear_vmax: float = FULL_SPEED_MPS, turn_sign: float = TURN_SIGN):
        self.fb = fb
        self.send = send_twist
        self.max_v, self.max_w = limits
        self.gear_vmax = gear_vmax
        self.turn_sign = turn_sign
        self.imu_heading = True      # False once the IMU contradicted the wheels
        self._imu_raw: Optional[float] = None
        self._imu_turned = 0.0       # the IMU's yaw, unwrapped
        self._imu_yaw = False        # odometry's heading currently comes from the IMU (_by_imu)
        self._wheels = 0.0           # turn counted by the wheel feedback (rad)
        self._along: Optional[float] = None  # last straight move: +1 forward, -1 backward
        self._pose = [0.0, 0.0, 0.0]
        self._lock = threading.Lock()
        self._last = time.monotonic()
        # Tilt calibration (calibration.load_base_tilt), None: level; waist_angle turns the IMU's frame into the base's.
        self.tilt_calibration: Optional[Dict[str, object]] = None
        self.waist_angle: Optional[Callable[[], float]] = None

    def imu(self, roll_rad: float, pitch_rad: float, yaw_rad: float) -> None:
        """One rt/secondary_imu reading (rad; yaw counterclockwise positive, wrapped)."""
        if self._imu_raw is not None:
            self._imu_turned += wrap(yaw_rad - self._imu_raw)
        self._imu_raw = yaw_rad
        self.fb.put("imu_tilt", (float(roll_rad), float(pitch_rad)))
        self.fb.put("imu_heading", self._imu_turned)

    def _imu_heading(self) -> Optional[float]:
        """The base's heading by the IMU (rad, unwrapped, arbitrary zero), or None if stale or distrusted.

        The IMU sits above the waist, so the waist angle is subtracted."""
        if not self.imu_heading:
            return None
        try:
            return float(self.fb.get("imu_heading", IMU_MAX_AGE)) - float(self.fb.get("lowstate").motor_state[WAIST_SLOT].q)
        except RuntimeError:
            return None

    def imu_tilt(self) -> Optional[Tuple[float, float]]:
        """The IMU's own roll and pitch (rad, torso frame above the waist), or None if stale."""
        try:
            return self.fb.get("imu_tilt", TILT_MAX_AGE)
        except RuntimeError:
            return None

    def tilt(self) -> Optional[Tuple[float, float]]:
        """The robot's tilt in the base frame (rad; roll left side up +, pitch forward down +), or None (model level).

        IMU tilt plus its mounting offset, turned by the waist angle into the base frame; or a fixed calibrated tilt."""
        cal = self.tilt_calibration
        if cal is None:
            return None
        if cal["mode"] == "fixed":
            return float(cal["roll"]), float(cal["pitch"])
        t = self.imu_tilt()
        if t is None or self.waist_angle is None:
            return None
        try:
            w = float(self.waist_angle())
        except Exception:   # no waist feedback: no tilt rather than a wrong one
            return None
        r, p = t[0] + float(cal["roll"]), t[1] + float(cal["pitch"])
        c, s = math.cos(w), math.sin(w)
        return c * r - s * p, s * r + c * p

    def _wheel_motors(self) -> Optional[Tuple[float, float]]:
        try:
            m = self.fb.get("lowstate").motor_state
            return float(m[0].q), float(m[1].q)
        except RuntimeError:
            return None

    def integrate(self) -> None:
        """Dead reckoning from rt/state_vel. Called on every velocity message."""
        now = time.monotonic()
        try:
            vx, wz = self.velocity()
        except RuntimeError:
            self._last = now
            return
        dt = min(0.1, now - self._last)
        self._last = now
        with self._lock:
            self._wheels += wz * dt
            if not self._imu_yaw:
                self._pose[2] += wz * dt
            self._pose[0] += vx * dt * math.cos(self._pose[2])
            self._pose[1] += vx * dt * math.sin(self._pose[2])

    def pose(self) -> Pose2D:
        with self._lock:
            return Pose2D(*self._pose)

    def velocity(self) -> Tuple[float, float]:
        """Physical estimate (m/s, rad/s, counterclockwise positive) from the normalized feedback."""
        nx, _, nz = self.fb.get("velocity")
        return nx * self.gear_vmax, self.turn_sign * nz * FULL_TURN_RADPS

    # No stop on measured overspeed: the operator may help a move along with the remote; commands stay within limits.
    def _run(self, target: float, measure: Callable[[], float], command: Callable[[float], Tuple[float, float, float]], rate: float,
             tick: Tick, floor: float, tol: float, more: Optional[List[float]] = None) -> None:
        """Drive `measure` to `target`, slowing near it but never below `floor`, under which the robot does not move.

        more[0]: extra seconds allowed, which `measure` may raise on the way (a turn that drives on)."""
        start = measure()
        rate = max(rate, floor)
        deadline = time.monotonic() + abs(target) / floor + 3.0
        try:
            while True:
                tick()
                done = measure() - start
                left = target - done
                if abs(left) < tol or (left * target < 0):
                    break
                if time.monotonic() > deadline + (more[0] if more else 0.0):
                    raise Blocked("the base did not reach the target in time")
                self.send(*command(math.copysign(min(rate, max(floor, abs(left) * 2)), left)))
                self.velocity()   # stale wheel feedback raises, and finally halts the base
                time.sleep(1.0 / CMD_HZ)
        finally:
            self.halt()

    @contextmanager
    def _by_imu(self) -> Iterator[Callable[[], Optional[float]]]:
        """For one move or turn, yield a function giving the body's turn so far by the IMU (rad), or None once stale.

        While it serves, odometry's heading follows the IMU, set once more after the base comes to rest."""
        yaw0, imu0 = self.pose().yaw, self._imu_heading()
        last = [0.0]
        self._imu_yaw = imu0 is not None

        def turned() -> Optional[float]:
            now = self._imu_heading() if self._imu_yaw else None
            if now is None or abs(now - imu0 - last[0]) > IMU_JUMP_RAD:
                self._imu_yaw = False    # the wheels' count for the rest of this motion
                return None
            last[0] = now - imu0
            with self._lock:
                self._pose[2] = yaw0 + last[0]
            return last[0]
        try:
            yield turned
        finally:
            if self._imu_yaw:
                time.sleep(TURN_COAST_S)
                turned()
            self._imu_yaw = False

    def move(self, distance_m: float, speed_mps: float, tick: Tick, tol: float = 0.01) -> None:
        """Drive straight distance_m (m, + forward) by odometry, steering by the IMU to hold the starting heading.

        The first MOVE_START_M is driven at MOVE_START_MPS at most; tol: how near counts as reached (m)."""
        p0 = self.pose()
        steer, gone = [0.0], [0.0]

        with self._by_imu() as by_imu:
            def travelled() -> float:
                body = by_imu()
                steer[0] = 0.0 if body is None else max(-HEADING_HOLD_MAX_RADPS, min(HEADING_HOLD_MAX_RADPS, -HEADING_HOLD * body))
                p = self.pose()
                d = (p.x - p0.x) * math.cos(p0.yaw) + (p.y - p0.y) * math.sin(p0.yaw)
                gone[0] = max(gone[0], d * math.copysign(1.0, distance_m))
                return d

            def command(v: float) -> Tuple[float, float, float]:
                if gone[0] < MOVE_START_M:
                    v = math.copysign(min(abs(v), MOVE_START_MPS), v)
                r = abs(v) / HEADING_HOLD_MIN_RADIUS_M
                return max(-1.0, min(1.0, v / self.gear_vmax)), 0.0, self.turn_sign * max(-r, min(r, steer[0])) / FULL_TURN_RADPS
            self._run(distance_m, travelled, command, min(speed_mps, self.max_v), tick, floor=0.04, tol=tol)
        if distance_m:
            self._along = math.copysign(1.0, distance_m)

    def turn(self, angle_rad: float, speed_radps: float, tick: Tick, arc: bool = True,
             tol: float = math.radians(1.0)) -> None:
        """Turn by angle_rad (rad, + left), closed on the IMU while it reports, else on the wheel feedback.

        A stuck turn first drives on the way of the last straight move (arc=True); one still stuck is stopped (Blocked).
        tol: how near counts as turned (rad)."""
        yaw0, wheels0, motors0 = self.pose().yaw, self._wheels, self._wheel_motors()
        way = math.copysign(1.0, angle_rad)
        # A turn that drives on also gets the time it stood stuck plus the time the driving takes.
        began, more = time.monotonic(), [0.0]
        mark = [0.0, 0.0]  # wheel count and body turn when the body last turned on
        # Driving on: speed now, start pose (None: not yet), body turn then, distance driven, whether it freed the turn
        on = {"v": 0.0, "at": None, "body": 0.0, "m": 0.0, "freed": False}

        def not_turning(wheels: float, body: float) -> Blocked:
            motors = self._wheel_motors()
            said = "" if motors0 is None or motors is None else (
                f"; the wheel motors have turned {motors[0] - motors0[0]:+.2f} rad (left) and {motors[1] - motors0[1]:+.2f} rad (right)")
            if on["at"] is not None:
                tried = (f"This turn drove on {on['m']:.2f} m {'forward' if self._along > 0 else 'backward'}, the way of the last straight "
                         f"move, {'which got it going, and it stuck again' if on['freed'] else 'and that did not free it'}")
            else:
                tried = "This turn did not drive on: " + ("it may not with a hand held out" if not arc else "there was no straight move before it")
            return Blocked(f"the base is not turning: the wheels are driven (their feedback counts {math.degrees(wheels):+.0f} degrees{said}), "
                           f"but the body has turned {math.degrees(body):+.0f} of the {math.degrees(angle_rad):+.0f} degrees asked (IMU). "
                           "The wheels turn on the floor while the casters stand across the turn; driving on the way of the last "
                           f"straight move while turning usually frees it. {tried}")

        with self._by_imu() as by_imu:
            def turned() -> float:
                wheels = self._wheels - wheels0
                body = by_imu()
                if body is None:
                    return wheels
                if on["at"] is None and abs(body) > IMU_CONFLICT_RAD and body * wheels < 0:
                    self.imu_heading = self._imu_yaw = False  # IMU contradicts the wheels: distrusted for this run
                    with self._lock:
                        self._pose[2] = yaw0 + wheels
                    return wheels
                if way * (body - mark[1]) >= TURN_FOLLOW_RAD:
                    mark[:] = wheels, body
                counted = abs(wheels - mark[0])
                if on["v"]:
                    p = self.pose()
                    on["m"], on["freed"] = math.hypot(p.x - on["at"].x, p.y - on["at"].y), way * (body - on["body"]) >= ARC_FREED_RAD
                    if on["freed"] or on["m"] * FULL_SPEED_MPS / self.gear_vmax >= ARC_MAX_M:
                        on["v"] = 0.0  # in place from here; a body still stuck is stopped below
                elif counted >= TURN_STUCK_RAD and arc and self._along is not None and on["at"] is None:
                    on.update(v=self._along * ARC_MPS, at=self.pose(), body=body)
                    more[0] = time.monotonic() - began + ARC_MAX_M / ARC_MPS
                elif counted >= TURN_STALL_RAD:
                    raise not_turning(wheels, body)
                return body
            self._run(angle_rad, turned,
                      lambda w: (on["v"] / FULL_SPEED_MPS, 0.0,
                                 max(-1.0, min(1.0, self.turn_sign * (math.copysign(min(abs(w), ARC_RADPS), w) if on["v"] else w) / FULL_TURN_RADPS))),
                      min(speed_radps, self.max_w), tick, floor=0.1, tol=tol, more=more)

    def turn_in_place(self, angle_rad: float, speed_radps: float, tick: Tick) -> None:
        """turn, never driving on: for a turn with a hand held out (motion/base_assist.py)."""
        self.turn(angle_rad, speed_radps, tick, arc=False)

    def go_to(self, x: float, y: float, yaw: Optional[float] = None, tick: Optional[Tick] = None,
              speed_mps: float = 0.2, turn_rate: float = 0.35) -> float:
        """Turn toward (x, y) in odometry's frame, drive straight to it, then turn to yaw (rad; None keeps the heading).

        A point over a quarter turn behind and within GO_TO_BACK_MAX_M is backed to; an overshot leg is driven back.
        Returns how far the last leg moved backward (m, 0.0 if forward)."""
        tick = tick or (lambda: None)
        last, p = 0.0, self.pose()
        dist = math.hypot(x - p.x, y - p.y)
        if dist > GO_TO_ARRIVE_M:
            way = wrap(math.atan2(y - p.y, x - p.x) - p.yaw)
            back = abs(way) > math.pi / 2 and dist <= GO_TO_BACK_MAX_M
            self.turn(wrap(way + math.pi) if back else way, turn_rate, tick, tol=GO_TO_TURN_TOL_RAD)
            p = self.pose()
            dist = math.hypot(x - p.x, y - p.y)
            self.move(-dist if back else dist, speed_mps, tick, tol=GO_TO_LEG_TOL_M)
            last = -dist if back else dist
            p = self.pose()
            along = (x - p.x) * math.cos(p.yaw) + (y - p.y) * math.sin(p.yaw)   # distance ahead along the heading
            if (along if back else -along) > OVERSHOOT_MIN_M:
                last = along
                self.move(along, min(speed_mps, OVERSHOOT_SPEED_MPS), tick, tol=GO_TO_LEG_TOL_M)
        if yaw is not None:
            self.turn_in_place(wrap(yaw - self.pose().yaw), turn_rate, tick)
        return max(0.0, -last)

    def halt(self) -> None:
        for _ in range(3):
            self.send(0.0, 0.0, 0.0)


class R1dLift:
    def __init__(self, fb: Feedback, send_twist: Callable[[float, float, float], None]):
        self.fb = fb
        self.send = send_twist

    def height(self) -> float:
        z = float(self.fb.get("height", 1.0))
        _, bits = self.fb.get("alarm", 1.0)
        if bits & ALARM_NOT_HOMED or z == 0.0:
            raise RuntimeError("lift height is not trustworthy: the column is not homed (height_alarm bit0) or reports 0")
        return z / 1000.0

    def limits(self) -> Tuple[float, float]:
        return (0.0, LIFT_MAX_M)

    def _alarm_ok(self, direction: float) -> None:
        source, bits = self.fb.get("alarm", 1.0)
        if source != 200:
            raise Blocked(f"lift alarm source {source}, expected 200")
        if bits & (ALARM_STALL | ALARM_NOT_HOMED):
            raise Blocked(f"lift alarm {bits}: stalled or not homed")
        if (bits & ALARM_LOWER and direction < 0) or (bits & ALARM_UPPER and direction > 0):
            raise Blocked("lift at its limit")

    def set_height(self, height_m: float, tick: Tick) -> None:
        start = self.height()
        deadline = time.monotonic() + abs(height_m - start) / 0.02 + 5.0
        try:
            while True:
                tick()
                err = height_m - self.height()
                if abs(err) < LIFT_TOL_M:
                    break
                if time.monotonic() > deadline:
                    raise Blocked("the lift did not reach the target in time")
                self._alarm_ok(err)
                speed = min(LIFT_CMD * COLUMN_MPS, max(0.008, abs(err) * 0.6))  # m/s, slowing near the target
                self.send(0.0, math.copysign(speed / COLUMN_MPS, err), 0.0)
                time.sleep(1.0 / CMD_HZ)
        finally:
            for _ in range(3):
                self.send(0.0, 0.0, 0.0)


class LowCmdLink:
    """Owns rt/lowcmd for arms, waist, head and grippers once the vendor motion mode is released.

    Engaging holds every slot at its measured position; the waist too, since left alone it turns under load.
    `feedforward` gives gravity torques per slot, sent as tau. On stale state or a mode_machine change the link
    stops publishing and hands control back to the vendor mode.
    """

    HZ = 200.0
    STALE_S = 0.2

    def __init__(self, fb: Feedback, write: Callable[[Dict[int, float], int, Dict[int, float]], None], switcher,
                 feedforward: Optional[Callable[[], Dict[int, float]]] = None):
        self.fb = fb
        self.write = write
        self.switcher = switcher
        self.feedforward = feedforward
        self.tau: Dict[int, float] = {}
        self.tau_stamp = 0.0
        self.tau_model: Dict[int, float] = {}     # slot -> model gravity torque (N m), before gain and cap
        self.gravity_gain: Dict[int, float] = {}  # slot -> gain on the model torque (R1dArm.settle); 1 if absent
        self.tau_cap: Dict[int, float] = {}       # slot -> feedforward torque cap (N m)
        self.targets: Dict[int, float] = {}
        self.max_lead: Dict[int, float] = {}  # slot -> max command lead over the measured position (rad)
        self.lock = threading.Lock()
        self.fault: Optional[str] = None
        self.fault_kind: Optional[str] = None  # "stale" (feedback stopped) or "other" (e.g. a mode change)
        self.vendor_mode: Optional[str] = None
        self.mode_machine: Optional[int] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()

    def q(self, slot: int) -> float:
        return float(self.fb.get("lowstate").motor_state[slot].q)

    @property
    def engaged(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def engage(self) -> None:
        if self.fault:
            self._recover()
        if self.engaged:
            return
        code, mode = self.switcher.CheckMode()
        if code != 0:  # it can time out once and work on retry
            code, mode = self.switcher.CheckMode()
        if code != 0:
            raise Blocked(f"CheckMode failed: {code}")
        self.vendor_mode = mode.get("name") or self.vendor_mode
        deadline = time.monotonic() + 10.0
        while mode.get("name"):
            self.switcher.ReleaseMode()
            time.sleep(0.05)
            code, mode = self.switcher.CheckMode()
            if time.monotonic() > deadline:
                raise Blocked("the vendor motion mode did not release within 10 s")
        state = self.fb.get("lowstate", self.STALE_S)
        with self.lock:
            self.targets = {s: float(state.motor_state[s].q) for s in LOWCMD_GAINS}
            self.mode_machine = int(state.mode_machine)
        self._stop.clear()
        self._update_feedforward()  # before the first command, so the arms do not drop on release
        self._thread = threading.Thread(target=self._loop, daemon=True, name="r1d_lowcmd")
        self._thread.start()
        if self.feedforward is not None:
            threading.Thread(target=self._ff_loop, daemon=True, name="r1d_lowcmd_ff").start()

    @property
    def compensating(self) -> bool:
        """True while a fresh gravity feedforward is being sent."""
        return bool(self.tau) and time.monotonic() - self.tau_stamp <= FF_STALE_S

    def _update_feedforward(self) -> None:
        if self.feedforward is None:
            return
        try:
            model = {int(k): float(v) for k, v in self.feedforward().items() if int(k) in LOWCMD_GAINS}
        except Exception:
            return  # keep the last value; the loop drops it once it is too old
        with self.lock:
            tau = {}
            for s, v in model.items():
                v *= self.gravity_gain.get(s, 1.0)
                cap = self.tau_cap.get(s)
                tau[s] = v if cap is None else min(max(v, -cap), cap)
            self.tau_model, self.tau, self.tau_stamp = model, tau, time.monotonic()

    def _ff_loop(self) -> None:
        while not self._stop.is_set():
            self._update_feedforward()
            time.sleep(FF_PERIOD_S)

    def set_targets(self, targets: Dict[int, float]) -> None:
        with self.lock:
            self.targets.update(targets)

    def commanded(self, slot: int) -> float:
        """The target being sent to a slot; its measured position while the link does not drive it yet."""
        with self.lock:
            t = self.targets.get(slot)
        return self.q(slot) if t is None or not self.engaged else float(t)

    def motor_faults(self, names: Dict[int, str]) -> List[str]:
        """Motors in fault protection among slots (slot -> joint name): motorstate != 0, or mode 0 while driven.

        Such a motor ignores commands until the robot restarts."""
        try:
            state = self.fb.get("lowstate", 1.0)
        except RuntimeError:
            return []
        out = []
        for slot, name in names.items():
            m = state.motor_state[slot]
            if int(m.motorstate) != 0 or (self.engaged and int(m.mode) == 0):
                out.append(f"{name} (motorstate {int(m.motorstate)}, mode {int(m.mode)})")
        return out

    def limit_lead(self, slot: int, lead: Optional[float]) -> None:
        """Keep this slot's command within `lead` rad of the measured position (push <= kp * lead); None: no limit."""
        with self.lock:
            if lead is None:
                self.max_lead.pop(slot, None)
            else:
                self.max_lead[slot] = lead

    def _loop(self) -> None:
        period = 1.0 / self.HZ
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                state = self.fb.get("lowstate", self.STALE_S)
                if int(state.mode_machine) != self.mode_machine:
                    raise RuntimeError(f"mode_machine changed {self.mode_machine} -> {state.mode_machine}")
                with self.lock:
                    targets = dict(self.targets)
                    for s, lead in self.max_lead.items():
                        q = float(state.motor_state[s].q)
                        targets[s] = min(max(targets[s], q - lead), q + lead)
                    tau = dict(self.tau) if time.monotonic() - self.tau_stamp <= FF_STALE_S else {}
                self.write(targets, self.mode_machine, tau)
            except Exception as e:  # stop publishing and give the robot back to its own controller
                self.fault = f"{type(e).__name__}: {e}"
                self.fault_kind = "stale" if "feedback is" in str(e) or "no lowstate" in str(e) else "other"
                self._restore()
                return
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
            next_t = max(next_t, time.monotonic() - period)

    def _recover(self) -> None:
        """Clear a stale-feedback fault once rt/lowstate is fresh, so engage can retake; other faults need a restart."""
        if self.fault_kind != "stale":
            raise LinkFault(f"arm link faulted: {self.fault}; restart the service")
        try:
            self.fb.get("lowstate", self.STALE_S)
        except RuntimeError:
            raise LinkFault(f"arm link faulted: {self.fault}; feedback has not come back yet") from None
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self.fault = self.fault_kind = None

    def _restore(self) -> None:
        if self.vendor_mode:
            try:
                self.switcher.SelectMode(self.vendor_mode)
            except Exception:
                pass

    def close(self) -> None:
        """Stop publishing and select the vendor mode again."""
        if self.engaged:
            self._stop.set()
            self._thread.join(timeout=1.0)
            self._restore()


class R1dArm:
    """One 7-joint arm over rt/lowcmd; tracking error stops a move but cannot prove contact.

    path_check (arm_path_check, set with a kinematic model) keeps the arm off the robot's own body."""

    limit_margin = 0.02  # rad inside limits() that targets are clamped to; IK plans within the same range

    RAW_LIMITS = [(-3.1, 2.1), (-2.4, 2.4), (-1.9, 1.9), (-0.97, 2.18), (-1.9, 1.9), (-0.52, 0.52), (-1.57, 1.57)]

    def __init__(self, side: str, link: LowCmdLink, offsets: Optional[Dict[str, float]] = None):
        """offsets (joint -> rad): true angle = encoder + offset; everything outside this class uses true angles."""
        self.name = self.side = side
        self.link = link
        self.slots = ARM_SLOTS7[side]
        self._names = [f"{side}_{k}_joint" for k in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]
        offsets = offsets or {}
        self.dq = np.array([float(offsets.get(n, 0.0)) for n in self._names])
        self.waist_dq = float(offsets.get("waist_yaw_joint", 0.0))
        self.kinematics_tcp: Optional[Callable[[], np.ndarray]] = None
        self.path_check: Optional[Callable[..., Optional[str]]] = None
        # Gravity torques (N m); without feedforward, contact is judged on the lag gravity does not explain.
        self.gravity: Optional[Callable[[], Sequence[float]]] = None

    def joint_names(self) -> List[str]:
        return list(self._names)

    def free_joints(self) -> List[str]:
        return list(self._names)

    def q(self) -> List[float]:
        return [self.link.q(s) + d for s, d in zip(self.slots, self.dq, strict=False)]

    def limits(self) -> List[Tuple[float, float]]:
        """The encoder ranges, in true angles."""
        return [(lo + d, hi + d) for (lo, hi), d in zip(R1dArm.RAW_LIMITS, self.dq, strict=False)]

    def _goal(self, q_target: Sequence[float], wrist_pitch_rad: Optional[float] = None) -> List[float]:
        """True-angle targets clamped inside limits() by limit_margin, as encoder angles (wrist_pitch_rad: together)."""
        out = [min(max(float(v), lo + self.limit_margin), hi - self.limit_margin) - d
               for v, (lo, hi), d in zip(q_target, self.limits(), self.dq, strict=False)]
        if wrist_pitch_rad is not None:
            out[5] = min(max(float(q_target[5]) - self.dq[5], -wrist_pitch_rad), wrist_pitch_rad)
        return out

    def tcp_world(self) -> np.ndarray:
        if self.kinematics_tcp is None:
            raise RuntimeError("no kinematic model attached")
        return self.kinematics_tcp()

    def q_commanded(self) -> List[float]:
        """The joint targets being sent (measured before the link drives the arm); gravity holds the arm below them."""
        return [self.link.commanded(s) + d for s, d in zip(self.slots, self.dq, strict=False)]

    def faults(self) -> List[str]:
        return self.link.motor_faults(dict(zip(self.slots, self._names, strict=False)))

    def _sag(self) -> np.ndarray:
        """How far gravity alone pulls each joint behind its target (rad): zero while the feedforward holds it."""
        if self.link.compensating or self.gravity is None:
            return np.zeros(7)
        try:
            return np.asarray(self.gravity(), dtype=float) / np.array([LOWCMD_GAINS[s][0] for s in self.slots], dtype=float)
        except Exception:
            return np.zeros(7)

    def settle(self, tick: Tick, rounds: int = 3) -> Optional[Dict[str, object]]:
        """Tune the arm's gravity feedforward gain while it holds still after a move, so the joints reach their targets.

        One least-squares gain per arm over joints with at least SETTLE_MIN_TAU; at most SETTLE_STEP_GAIN per call, so a
        light contact is not pushed hard. Returns the lag before and after and the gain, or None without feedforward."""
        link = self.link
        if not link.engaged or not link.compensating:
            return None
        kp = np.array([LOWCMD_GAINS[s][0] for s in self.slots], dtype=float)
        first = gain = float(link.gravity_gain.get(self.slots[0], 1.0))

        def lag() -> np.ndarray:  # averaged over 0.2 s
            acc = np.zeros(len(self.slots))
            for _ in range(10):
                tick()
                acc += np.array([link.commanded(s) - link.q(s) for s in self.slots])
                time.sleep(0.02)
            return acc / 10

        time.sleep(0.3)  # the move's own motion dies out first
        before = e = lag()
        for _ in range(rounds):
            with link.lock:
                model = np.array([link.tau_model.get(s, 0.0) for s in self.slots])
            heavy = np.abs(model) >= SETTLE_MIN_TAU
            if not heavy.any() or np.abs(e[heavy]).max() < SETTLE_DONE_RAD:
                break
            want = gain + 0.8 * float(np.sum(model[heavy] * kp[heavy] * e[heavy]) / np.sum(model[heavy] ** 2))
            want = min(max(want, GRAVITY_GAIN_RANGE[0], first - SETTLE_STEP_GAIN), GRAVITY_GAIN_RANGE[1], first + SETTLE_STEP_GAIN)
            if abs(want - gain) < 0.01:
                break
            for i in range(1, 7):  # ramped in over 0.3 s: a step of a few N m would jerk the arm
                tick()
                with link.lock:
                    link.gravity_gain.update({s: gain + (want - gain) * i / 6 for s in self.slots})
                time.sleep(0.05)
            gain = want
            time.sleep(0.4)
            e = lag()
        return {"lag_before_rad": [round(float(v), 4) for v in before], "lag_after_rad": [round(float(v), 4) for v in e],
                "gravity_gain": round(gain, 3)}

    def servo(self, q_target: Sequence[float]) -> Optional[str]:
        """Set joint targets now (see the HAL); on excess lag, hold and report a tracking fault, not contact."""
        goal = self._goal(q_target)
        self.link.engage()
        if self.link.fault:
            return f"arm link faulted: {self.link.fault}"
        previous = np.array([self.link.targets.get(s, self.link.q(s)) for s in self.slots])
        q = np.array([self.link.q(s) for s in self.slots])
        lag = previous - q
        unexplained = lag - self._sag()
        worst = int(np.argmax(np.abs(unexplained)))
        if abs(unexplained[worst]) > ARM_TRACK_ERR:
            self.link.set_targets({s: float(v) for s, v in zip(self.slots, q, strict=False)})
            return f"{self._names[worst]} {lag[worst]:+.3f} rad behind its command"
        self.link.set_targets(dict(zip(self.slots, goal, strict=False)))
        return None

    def path_problem(self, q_target: Sequence[float], waist_yaw: Optional[float] = None,
                     wrist_pitch_rad: Optional[float] = None) -> Optional[str]:
        """Why a straight move to q_target (waist to waist_yaw) nears the body too much; None if fine or no model."""
        if self.path_check is None:
            return None
        goal = [v + d for v, d in zip(self._goal(q_target, wrist_pitch_rad), self.dq, strict=False)]
        waist = None
        if waist_yaw is not None:
            waist = (self.link.commanded(WAIST_SLOT) + self.waist_dq,
                     min(max(float(waist_yaw) - self.waist_dq, WAIST_LIMIT[0]), WAIST_LIMIT[1]) + self.waist_dq)
        return self.path_check(self.side, self.q_commanded(), goal, waist)

    def move_joints(self, q_target: Sequence[float], duration_s: float, tick: Tick, force_limit_n: Optional[float] = None,
                    waist_yaw: Optional[float] = None) -> ArmMotion:
        if (why := self.path_problem(q_target, waist_yaw)) is not None:  # checked before anything moves
            raise TooClose(why)
        goal = self._goal(q_target)
        self.link.engage()
        start = {s: self.link.targets.get(s, self.link.q(s)) for s in self.slots}
        if waist_yaw is not None:  # in the same ramp as the arm, so that the hand follows the plan
            start[WAIST_SLOT] = self.link.targets.get(WAIST_SLOT, self.link.q(WAIST_SLOT))
            waist_goal = min(max(float(waist_yaw) - self.waist_dq, WAIST_LIMIT[0]), WAIST_LIMIT[1])
        kp = np.array([LOWCMD_GAINS[s][0] for s in self.slots], dtype=float)
        sag = np.zeros(7)
        n = max(1, int(duration_s / 0.01))
        for i in range(1, n + 1):
            tick()
            if self.link.fault:
                raise LinkFault(f"arm link faulted: {self.link.fault}")
            tgt = {s: start[s] + (goal[k] - start[s]) * i / n for k, s in enumerate(self.slots)}
            if waist_yaw is not None:
                tgt[WAIST_SLOT] = start[WAIST_SLOT] + (waist_goal - start[WAIST_SLOT]) * i / n
            self.link.set_targets(tgt)
            time.sleep(0.01)
            if self.link.compensating:
                sag = np.zeros(7)
            elif self.gravity is not None and i % 5 == 1:
                try:
                    sag = np.asarray(self.gravity(), dtype=float) / kp
                except Exception:
                    sag = np.zeros(7)
            q = np.array([self.link.q(s) for s in self.slots])
            lag = np.array([tgt[s] for s in self.slots]) - q
            unexplained = lag - sag
            worst = int(np.argmax(np.abs(unexplained)))
            if force_limit_n is not None and abs(unexplained[worst]) > ARM_TRACK_ERR and i > 20:
                self.link.set_targets({s: self.link.q(s) for s in tgt})  # hold where it stopped
                detail = (f"{self._names[worst]} {lag[worst]:+.3f} rad behind its command at step {i}/{n}, "
                          f"of which gravity explains {sag[worst]:+.3f}")
                return ArmMotion(q=self.q(), reason="tracking_error", detail=detail)
            if force_limit_n is not None and waist_yaw is not None and i > 20:
                waist_lag = tgt[WAIST_SLOT] - self.link.q(WAIST_SLOT)
                if abs(waist_lag) > ARM_TRACK_ERR:  # the waist carries the arm: a blocked waist pushes the hand on
                    self.link.set_targets({s: self.link.q(s) for s in tgt})
                    detail = f"waist_yaw_joint {waist_lag:+.3f} rad behind its command at step {i}/{n}"
                    return ArmMotion(q=self.q(), reason="tracking_error", detail=detail)
        return ArmMotion(q=self.q(), reason="reached")

    @classmethod
    def together(cls, arms: Sequence["R1dArm"], targets: Sequence[Sequence[float]], duration_s: float, tick: Tick,
                 track_rad: Optional[float] = None, waist_yaw: Optional[float] = None,
                 wrist_pitch_rad: Optional[float] = None) -> List[ArmMotion]:
        """Step several arms (and the waist, given waist_yaw) together, so an object held in both hands stays put.

        track_rad: from step 20 on, all arms hold once any joint lags its command by this much beyond gravity.
        wrist_pitch_rad: wrist pitch encoder range +-this instead of the URDF's +-0.52; the real joint reaches ~0.79."""
        for arm, q in zip(arms, targets, strict=False):
            if (why := arm.path_problem(q, waist_yaw, wrist_pitch_rad)) is not None:
                raise TooClose(why)
        link = arms[0].link
        goals = [arm._goal(q, wrist_pitch_rad) for arm, q in zip(arms, targets, strict=False)]
        link.engage()
        slots = [s for arm in arms for s in arm.slots]
        goal = {s: g for arm, gs in zip(arms, goals, strict=False) for s, g in zip(arm.slots, gs, strict=False)}
        if waist_yaw is not None:
            slots.append(WAIST_SLOT)
            goal[WAIST_SLOT] = min(max(float(waist_yaw) - arms[0].waist_dq, WAIST_LIMIT[0]), WAIST_LIMIT[1])
        start = {s: link.targets.get(s, link.q(s)) for s in slots}
        sag = {arm.side: np.zeros(7) for arm in arms}
        n = max(1, int(duration_s / 0.01))
        for i in range(1, n + 1):
            tick()
            if link.fault:
                raise LinkFault(f"arm link faulted: {link.fault}")
            tgt = {s: start[s] + (goal[s] - start[s]) * i / n for s in slots}
            link.set_targets(tgt)
            time.sleep(0.01)
            if track_rad is None:
                continue
            if i % 5 == 1:   # as move_joints: the gravity model every fifth step
                sag = {arm.side: arm._sag() for arm in arms}
            if i <= 20:
                continue
            for arm in arms:
                lag = np.array([tgt[s] - link.q(s) for s in arm.slots])
                unexplained = lag - sag[arm.side]
                worst = int(np.argmax(np.abs(unexplained)))
                if abs(unexplained[worst]) > track_rad:
                    link.set_targets({s: link.q(s) for s in slots})  # every arm holds where it stopped
                    detail = (f"{arm._names[worst]} {lag[worst]:+.3f} rad behind its command at step {i}/{n}, "
                              f"of which gravity explains {lag[worst] - unexplained[worst]:+.3f}")
                    return [ArmMotion(q=a.q(), reason="tracking_error", detail=detail) for a in arms]
        return [ArmMotion(q=a.q(), reason="reached") for a in arms]


class R1dJoints:
    """Head or waist joints over rt/lowcmd; a group given no limits is read-only.

    Head yaw has ~2.3 degrees of backlash after its encoder: `approach` ends each move in one direction so `last_dir`
    tells the camera's side. Head pitch moves end moving down, as in the camera calibration.
    max_lag (rad): a joint this far behind its command ends the move (Blocked), so no motor pushes on at an end stop."""

    def __init__(self, link: LowCmdLink, slots: Dict[str, int], limits: Dict[str, Tuple[float, float]],
                 approach: Optional[Dict[str, Tuple[int, float]]] = None, offsets: Optional[Dict[str, float]] = None,
                 max_lag: Optional[float] = None):
        """offsets ("<joint>_joint" -> rad): true angle = encoder + offset, as for R1dArm; limits are encoder ranges."""
        self.link, self.slots, self._limits, self.max_lag = link, slots, limits, max_lag
        self.dq = {k: float((offsets or {}).get(f"{k}_joint", 0.0)) for k in slots}
        self.approach = dict(approach or {})  # joint -> (final direction +1 or -1, overshoot in rad)
        self.last_dir: Dict[str, int] = {}

    def joints(self) -> Dict[str, float]:
        return {k: self.link.q(s) + self.dq[k] for k, s in self.slots.items()}

    def commanded(self) -> Dict[str, float]:
        """The targets being sent (measured before the link drives them); see R1dArm.q_commanded."""
        return {k: self.link.commanded(s) + self.dq[k] for k, s in self.slots.items()}

    def faults(self) -> List[str]:
        return self.link.motor_faults({s: f"{k}_joint" for k, s in self.slots.items()})

    def limits(self) -> Dict[str, Tuple[float, float]]:
        return {k: (lo + self.dq[k], hi + self.dq[k]) for k, (lo, hi) in self._limits.items()}

    def set_joints(self, targets: Dict[str, float], tick: Tick) -> None:
        if not self._limits:
            raise NotImplementedError("these joints are left to the robot and cannot be commanded yet")
        self.link.engage()
        # true angles in, encoder angles from here on
        targets = {k: min(max(float(v) - self.dq[k], self._limits[k][0]), self._limits[k][1]) for k, v in targets.items()}
        current = {k: self.link.targets.get(self.slots[k], self.link.q(self.slots[k])) for k in targets}
        first = {}
        for k, (direction, over) in self.approach.items():
            if k in targets and not (self.last_dir.get(k) == direction and (targets[k] - current[k]) * direction >= 0):
                lo, hi = self._limits[k]
                first[k] = min(max(targets[k] - direction * over, lo), hi)
        if first:
            self._ramp({**targets, **first}, tick)
        self._ramp(targets, tick)
        self._follows(targets, 0.5, 0.5)

    def _follows(self, targets: Dict[str, float], share: float = 1.0, wait_s: float = 0.0) -> None:
        """Raise Blocked if a joint is over share * max_lag off its command after wait_s, holding it where it stands."""
        if self.max_lag is None:
            return
        deadline = time.monotonic() + wait_s
        while True:
            if self.link.fault:  # nothing is sent, so the lag is not an obstacle
                raise LinkFault(f"arm link faulted: {self.link.fault}")
            q = {k: self.link.q(self.slots[k]) for k in targets}
            off = [k for k in targets if abs(self.link.targets[self.slots[k]] - q[k]) > share * self.max_lag]
            if not off:
                return
            if time.monotonic() >= deadline:
                break
            time.sleep(0.01)
        self.link.set_targets({self.slots[k]: v for k, v in q.items()})
        raise Blocked("; ".join(f"{k} stopped at {math.degrees(q[k] + self.dq[k]):.1f} deg" for k in off)
                      + " and did not follow its command any further: it is at the end of its travel or something holds it."
                        " It is no longer pushed")

    def _ramp(self, targets: Dict[str, float], tick: Tick) -> None:
        start = {k: self.link.targets.get(self.slots[k], self.link.q(self.slots[k])) for k in targets}
        span = max((abs(targets[k] - start[k]) for k in targets), default=0.0)
        n = max(1, int(span / 0.5 / 0.01))
        for i in range(1, n + 1):
            tick()
            self.link.set_targets({self.slots[k]: start[k] + (v - start[k]) * i / n for k, v in targets.items()})
            time.sleep(0.01)
            self._follows(targets)
        for k in targets:
            if abs(targets[k] - start[k]) > 0.01:
                self.last_dir[k] = 1 if targets[k] > start[k] else -1


class R1dGripper:
    """Dex1 gripper on the body bus over rt/lowcmd, q from 0 (closed) to about 5.41 (open); force_limit_n is unused.

    After a move the command stays within HOLD_Q of the fingers: a motor left pushing on an object shuts itself off."""
    kind = "gripper"
    Q_OPEN = 5.41
    MAX_OPENING = 0.082
    Q_SPEED = 0.8  # q per second
    HOLD_Q = 0.2   # max hold offset, 1 N m at kp 5

    def __init__(self, side: str, link: LowCmdLink, slot: int):
        self.name, self.link, self.slot = side, link, slot
        self.commanded: Optional[float] = None   # last commanded opening (m)

    def state(self) -> GripState:
        m = self.link.fb.get("lowstate").motor_state[self.slot]
        code = int(m.motorstate)
        return GripState(opening=max(0.0, float(m.q)) / self.Q_OPEN * self.MAX_OPENING,
                         fault=f"motorstate {code}" if code else None, temp_c=float(max(m.temperature)),
                         commanded=self.commanded)

    def set_opening(self, opening: float, force_limit_n: float, tick: Tick) -> GripState:
        return self.together([self], opening, force_limit_n, tick)[0]

    @classmethod
    def together(cls, parts: Sequence["R1dGripper"], opening: float, force_limit_n: float, tick: Tick) -> List[GripState]:
        """Step several grippers together: closing one side first tips an object held at both sides."""
        wanted = max(0.0, min(cls.MAX_OPENING, opening))
        goal = wanted / cls.MAX_OPENING * cls.Q_OPEN
        link = parts[0].link
        link.engage()
        start = {}
        for p in parts:
            p.commanded = wanted
            q = link.q(p.slot)
            # Start from the current command (within HOLD_Q of the fingers), not the old goal
            start[p.slot] = min(max(link.targets.get(p.slot, q), q - cls.HOLD_Q), q + cls.HOLD_Q)
        link.set_targets(start)
        for s in start:
            link.limit_lead(s, None)
        try:
            n = max(1, int(max(abs(goal - v) for v in start.values()) / cls.Q_SPEED / 0.02))
            for i in range(1, n + 1):
                tick()
                link.set_targets({s: v + (goal - v) * i / n for s, v in start.items()})
                time.sleep(0.02)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.0 and any(abs(link.q(s) - goal) > 0.05 for s in start):
                tick()
                time.sleep(0.05)
        finally:
            for s in start:
                link.limit_lead(s, cls.HOLD_Q)
        return [p.state() for p in parts]


class GstFrames:
    """Keep the latest JPEG from a gst-launch pipeline, restarting it on exit so a late stream is still picked up."""

    RESTART_S = 1.0

    def __init__(self, argv: List[str], frame_bytes: Optional[int] = None):
        self.argv, self.frame_bytes = argv, frame_bytes
        self.latest: Optional[bytes] = None
        self.stamp = 0.0
        self.proc: Optional[subprocess.Popen] = None
        self.lock = threading.Lock()
        self._closed = False

    def start(self) -> "GstFrames":
        if shutil.which(self.argv[0]) is None:
            raise RuntimeError(f"{self.argv[0]} not found")
        self._spawn()
        threading.Thread(target=self._supervise, daemon=True).start()
        return self

    def _spawn(self) -> None:
        # PR_SET_PDEATHSIG fires when the spawning thread exits, so spawn only from the supervisor or main thread.
        self.proc = subprocess.Popen(self.argv, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0,
                                     preexec_fn=_die_with_parent)

    def _supervise(self) -> None:
        while not self._closed:
            self._read()
            if self.proc is not None:
                self.proc.wait()
            if self._closed:
                return
            time.sleep(self.RESTART_S)
            self._spawn()

    def _read(self) -> None:
        buf = bytearray()
        out = self.proc.stdout
        while True:
            chunk = out.read(self.frame_bytes or 65536)
            if not chunk:
                return
            buf.extend(chunk)
            if self.frame_bytes:
                while len(buf) >= self.frame_bytes:
                    self._put(bytes(buf[:self.frame_bytes]))
                    del buf[:self.frame_bytes]
            else:
                while (end := buf.find(b"\xff\xd9")) >= 0:
                    start = buf.find(b"\xff\xd8")
                    if 0 <= start < end:
                        self._put(bytes(buf[start:end + 2]))
                    del buf[:end + 2]

    def _put(self, data: bytes) -> None:
        with self.lock:
            self.latest, self.stamp = data, time.monotonic()

    def get(self, max_age: float = 1.0) -> bytes:
        with self.lock:
            if self.latest is None or time.monotonic() - self.stamp > max_age:
                raise RuntimeError("no fresh frame from " + " ".join(self.argv[:4]))
            return self.latest

    def close(self) -> None:
        self._closed = True
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()


def _die_with_parent() -> None:
    """Linux: the receiver gets SIGTERM when the process that started it exits, so it never keeps the port."""
    import ctypes
    import signal
    try:
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGTERM)  # PR_SET_PDEATHSIG
    except OSError:
        pass


def rtp_jpeg_argv(port: int) -> List[str]:
    return ["gst-launch-1.0", "-q", "udpsrc", "address=0.0.0.0", f"port={port}", "buffer-size=2097152", "!",
            "application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96", "!", "rtpjitterbuffer", "latency=30",
            "drop-on-latency=true", "!", "rtph264depay", "!", "avdec_h264", "!", "videoconvert", "!", "jpegenc", "quality=85", "!", "fdsink", "fd=1", "sync=false"]


def usb_jpeg_argv(device: str) -> List[str]:
    return ["gst-launch-1.0", "-q", "v4l2src", f"device={device}", "!", "image/jpeg,width=640,height=480", "!", "fdsink", "fd=1", "sync=false"]


def video_device(name: str) -> Optional[str]:
    """Find /dev/videoN for a USB camera by its name, taking the first (capture) node."""
    import glob
    for path in sorted(glob.glob("/sys/class/video4linux/video*/name")):
        try:
            if open(path).read().strip().startswith(name):
                return "/dev/" + path.split("/")[-2]
        except OSError:
            continue
    return None


class R1dCameras:
    """Head camera (RTP on UDP 5002) and USB wrist cameras; calibrated frames carry intrinsics, distortion and pose."""

    def __init__(self, profile, calibration: Optional[Dict] = None, more: Optional[List[Dict]] = None):
        """calibration: the head camera's; more: the wrist cameras'. The factory sets pose_fn and pose_fns from FK."""
        self.calibration = calibration
        self.calibrations = {c.get("camera", "head"): c for c in [calibration, *(more or [])] if c is not None}
        self.pose_fn: Optional[Callable[[], np.ndarray]] = None
        self.pose_fns: Dict[str, Callable[[], np.ndarray]] = {}
        self.streams = {"head": GstFrames(rtp_jpeg_argv(5002)).start()}
        for side, name in (profile.get("cameras.wrist") or {}).items():
            dev = video_device(name)
            if dev:
                self.streams[f"{side}_wrist"] = GstFrames(usb_jpeg_argv(dev)).start()

    def names(self) -> List[str]:
        return list(self.streams)

    def capture(self, name: str) -> CameraFrame:
        import io
        from PIL import Image
        rgb = np.asarray(Image.open(io.BytesIO(self.streams[name].get())).convert("RGB"))
        K = T = dist = None
        cal = self.calibrations.get(name)
        if cal is not None:
            K = np.asarray(cal["K"], dtype=float)
            dist = {**cal["dist"], "depth": cal.get("depth", "z")}
            pose_fn = self.pose_fn if cal is self.calibration else self.pose_fns.get(name)
            if pose_fn is not None:
                try:
                    T = pose_fn()
                except Exception:  # no trustworthy joint state (e.g. lift not homed)
                    T = None
        return CameraFrame(rgb=rgb, depth_m=None, K=K, T_world_cam=T, meta={"source": name}, dist=dist)

    def close(self) -> None:
        for s in self.streams.values():
            s.close()


def head_backlash(calibration: Dict, head: "R1dJoints") -> Callable[[Dict[str, float]], None]:
    """Shift the measured head yaw by backlash * last direction / 2 (0 when unknown), as the calibration fits it."""
    backlash = float(calibration.get("head_yaw_backlash_rad", 0.0))

    def adjust(state: Dict[str, float]) -> None:
        if "head_yaw_joint" in state:
            state["head_yaw_joint"] += backlash * head.last_dir.get("head_yaw", 0) / 2
    return adjust


def arm_path_check(robot: Robot, kin, margin_m: float = SELF_CLEARANCE_M) -> Callable[..., Optional[str]]:
    """Build R1dArm.path_check: keep an arm's joint moves margin_m off the head, torso, lift column and base.

    kin must be its own model so gravity torques never wait on a check; the other arm is ignored (the hands may meet).
    Exceptions: a pair may come as close as at rest less SLACK_M (at rest an arm nears the column as the waist turns);
    a pair already too close may not come closer.
    Returns check(side, start, goal, waist=(from, to) or None): why the move is too close, or None."""
    from motion.manipulator import robot_joint_state
    from motion.self_clearance import SLACK_M, SelfClearance
    from robot.model import spec
    waist_joint = spec(robot.model).waist_yaw
    rest = (robot.profile.get("postures") or {}).get("rest") or {}
    checks = {side: SelfClearance(kin, side, margin_m=margin_m, skip=[f"{other}_" for other in robot.arms if other != side])
              for side in robot.arms}
    lock = threading.Lock()

    def check(side: str, start: Sequence[float], goal: Sequence[float], waist: Optional[Tuple[float, float]] = None) -> Optional[str]:
        clearance, names = checks[side], robot.arms[side].joint_names()
        start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
        with lock:
            state = robot_joint_state(robot)
            w0, w1 = waist if waist is not None else (state[waist_joint], state[waist_joint])
            steps = max(1, int(math.ceil(max(float(np.max(np.abs(goal - start))), abs(w1 - w0)) / PATH_STEP_RAD)))

            def at(q: Sequence[float], w: float) -> None:
                kin.set_state({**state, waist_joint: float(w), **{name: float(v) for name, v in zip(names, q, strict=False)}})

            def on_the_way() -> Optional[str]:
                for i in range(1, steps + 1):
                    at(start + (goal - start) * i / steps, w0 + (w1 - w0) * i / steps)
                    if (why := clearance.problem()) is not None:
                        return why
                return None
            clearance.baseline = {}
            if on_the_way() is None:  # the usual, cheap case: nothing comes within margin_m
                return None
            near: Dict = {}
            if side in rest:
                for w in {w0, w1}:
                    at(rest[side], w)
                    for pair, d in clearance.distances().items():
                        near[pair] = min(near.get(pair, math.inf), d)
            at(start, w0)
            for pair, d in clearance.distances().items():
                if d < min(margin_m, near.get(pair, math.inf) - SLACK_M):
                    near[pair] = d + SLACK_M - 1e-4  # as close as it is, plus a margin for rounding
            clearance.baseline = near
            return on_the_way()
    return check


def make_r1d_real(nic: str = "eth10") -> Robot:
    """Wire the parts to DDS. Needs unitree_sdk2py on the robot."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.default import geometry_msgs_msg_dds__Twist_, unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import Point32_, Twist_
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import Error_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import IMUState_, LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    ChannelFactoryInitialize(0, nic)
    profile = load_profile("r1d")
    fb = Feedback()
    crc = CRC()
    twist_pub = ChannelPublisher("rt/cmd_vel", Twist_)
    twist_pub.Init()
    lowcmd_pub = ChannelPublisher("rt/lowcmd", LowCmd_)
    lowcmd_pub.Init()

    def send_twist(forward: float, lift: float, turn: float) -> None:
        msg = geometry_msgs_msg_dds__Twist_()
        msg.linear.x, msg.linear.z, msg.angular.z = float(forward), float(lift), float(turn)
        twist_pub.Write(msg)

    low_msg = unitree_hg_msg_dds__LowCmd_()
    low_msg.mode_pr = 0

    def write_lowcmd(targets: Dict[int, float], mode_machine: int, tau: Optional[Dict[int, float]] = None) -> None:
        low_msg.mode_machine = mode_machine
        tau = tau or {}
        for slot, q in targets.items():
            kp, kd = LOWCMD_GAINS[slot]
            c = low_msg.motor_cmd[slot]
            c.mode, c.q, c.dq, c.tau, c.kp, c.kd = 1, float(q), 0.0, float(tau.get(slot, 0.0)), float(kp), float(kd)
        low_msg.crc = crc.Crc(low_msg)
        lowcmd_pub.Write(low_msg)

    limits = (float(profile.get("safety.base.max_speed_mps", 0.3)), float(profile.get("safety.base.max_turn_radps", 0.4)))
    base = R1dBase(fb, send_twist, limits, gear_vmax=float(profile.get("base.gear_vmax_mps", FULL_SPEED_MPS)),
                   turn_sign=float(profile.get("base.turn_sign", TURN_SIGN)))
    subs = []
    for topic, typ, key, conv in (
            ("rt/state_vel", Twist_, "velocity", lambda m: (float(m.linear.x), float(m.linear.z), float(m.angular.z))),
            ("rt/height_state", Point32_, "height", lambda m: float(m.z)),
            ("rt/height_alarm", Error_, "alarm", lambda m: (int(m.source), int(m.state))),
            ("rt/lowstate", LowState_, "lowstate", lambda m: m)):
        def cb(m, key=key, conv=conv):
            fb.put(key, conv(m))
            if key == "velocity":
                base.integrate()
        s = ChannelSubscriber(topic, typ)
        s.Init(cb, 10)
        subs.append(s)
    s = ChannelSubscriber("rt/secondary_imu", IMUState_)  # rt/lowstate's own imu_state is all zeros on this robot
    s.Init(lambda m: base.imu(float(m.rpy[0]), float(m.rpy[1]), float(m.rpy[2])), 10)
    subs.append(s)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0 and not all(k in fb.values for k in ("velocity", "height", "lowstate")):
        time.sleep(0.05)

    if profile.get("cameras.switch_services", True):
        # The head camera reaches UDP 5002 only with video_hub off and stereo_patch_pc1 on.
        import sys
        from robot.cameras import switch_camera_services
        res = switch_camera_services(timeout_s=20.0, confirm_s=15.0, log=lambda msg, *_: print(f"[r1d camera] {msg}", file=sys.stderr, flush=True))
        print(f"[r1d camera] services: ok={res['ok']} switched={res['switched']} error={res['error']}", file=sys.stderr, flush=True)

    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    switcher = MotionSwitcherClient()
    switcher.SetTimeout(5.0)
    switcher.Init()
    link = LowCmdLink(fb, write_lowcmd, switcher)
    from robot.calibration import load_base_tilt, load_calibration, load_joint_offsets
    calibration = load_calibration("r1d")
    base.tilt_calibration = load_base_tilt("r1d")
    wrist_calibrations = [c for c in (load_calibration("r1d", f"{side}_wrist") for side in ("left", "right")) if c is not None]
    offsets = load_joint_offsets("r1d")
    cameras = R1dCameras(profile, calibration, wrist_calibrations)
    kin = kin_fk = kin_path = None
    try:  # MuJoCo on the robot: IK, and the hand and camera poses
        from motion.kinematics import Kinematics
        from robot.model import build_xml
        xml = build_xml()
        kin, kin_fk, kin_path = Kinematics(xml), Kinematics(xml), Kinematics(xml)
    except Exception as e:
        import sys
        print(f"[r1d] no kinematic model ({type(e).__name__}: {e}); arm tools in space are off", file=sys.stderr, flush=True)
    robot = Robot(model="r1d", clock=RealClock(), profile=profile, backend="real", base=base, lift=R1dLift(fb, send_twist),
                  torso=R1dJoints(link, {"waist_yaw": 13}, {"waist_yaw": WAIST_LIMIT}, offsets=offsets),
                  head=R1dJoints(link, {"head_pitch": 29, "head_yaw": 30}, {"head_pitch": (-0.6, 0.6), "head_yaw": (-2.0, 2.0)}, offsets=offsets,
                                 approach={"head_yaw": (-1, HEAD_YAW_OVERSHOOT), "head_pitch": (1, HEAD_PITCH_OVERSHOOT)},
                                 max_lag=HEAD_MAX_LAG),
                  arms={s: R1dArm(s, link, offsets) for s in ("left", "right")},
                  effectors={s: R1dGripper(s, link, profile.get("gripper.slots")[s]) for s in ("left", "right")},
                  cameras=cameras, closers=[link.close, cameras.close], kinematics=kin)
    base.waist_angle = lambda: robot.torso.joints()["waist_yaw"]
    if kin_fk is not None:
        from motion.manipulator import robot_joint_state
        fk_lock = threading.Lock()

        def fk(query, adjust=None):
            with fk_lock:  # one MjData for these queries; inverse kinematics uses its own
                state = robot_joint_state(robot)
                if adjust is not None:
                    adjust(state)
                kin_fk.set_state(state)
                return query()
        path_check = arm_path_check(robot, kin_path, float(profile.get("safety.arm.self_clearance_m", SELF_CLEARANCE_M)))
        for side, arm in robot.arms.items():
            arm.kinematics_tcp = (lambda s=side: fk(lambda: kin_fk.site(f"{s}_tcp")))
            arm.gravity = (lambda a=arm: fk(lambda: kin_fk.gravity_torque(a.joint_names())))
            arm.path_check = path_check
        if profile.get("arm.gravity_feedforward", True):
            arms = list(robot.arms.values())
            names = [n for a in arms for n in a.joint_names()]
            slots = [s for a in arms for s in a.slots]
            cap = np.array(TAU_FF_MAX * len(arms))

            def feedforward() -> Dict[int, float]:  # model torques; the link applies gains and cap
                return dict(zip(slots, np.asarray(fk(lambda: kin_fk.gravity_torque(names)), dtype=float).tolist(), strict=False))
            link.tau_cap = dict(zip(slots, cap.tolist(), strict=False))
            # Starting gravity gain (R1dArm.settle): the arms are known to be heavier than the model.
            start = min(max(float(profile.get("arm.gravity_gain", 1.0)), GRAVITY_GAIN_RANGE[0]), GRAVITY_GAIN_RANGE[1])
            link.gravity_gain = {s: start for s in slots}
            link.feedforward = feedforward
        if calibration is not None:
            T_link_cam = np.asarray(calibration["T_link_cam"], dtype=float)
            cameras.pose_fn = lambda: fk(lambda: kin_fk.body_pose(calibration["link"]),
                                         adjust=head_backlash(calibration, robot.head)) @ T_link_cam
        for cal in wrist_calibrations:  # a wrist camera rides on its hand's end link
            T_wrist = np.asarray(cal["T_link_cam"], dtype=float)
            cameras.pose_fns[cal["camera"]] = lambda c=cal, T=T_wrist: fk(lambda: kin_fk.body_pose(c["link"])) @ T
    robot._keepalive = subs  # type: ignore[attr-defined]
    return robot
