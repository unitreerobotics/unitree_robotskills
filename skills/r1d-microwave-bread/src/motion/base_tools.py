"""Base tools: move, turn and go_to on the base's own pose (wheel odometry and IMU heading), and the keep-out from the
worktop behind the robot. Mixed into ToolBox."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from motion import results as R
from motion.drive import drive_to, extended_arms, wrap
from motion.results import ToolResult, failure, success
from robot.hal import Tick
from steps import scene as known

SETTLE_S = 0.5            # wait after a motion before its image (s)
DRIVEN_BASE = ("move", "turn", "go_to", "move_base_with_hand")   # the motions that drive the base
HEAD_AHEAD_TOL = math.radians(5.0)  # head yaw that already counts as looking ahead (rad)
# Keep-out: the base's box stays off the unseen worktop behind, placed from the measured microwave (a last resort).
BEHIND_KEEP_M = 0.01      # planned gap from every base corner to that worktop's edge (m)
BEHIND_STOP_M = 0.0       # a corner coming past this on the way stops the motion (m)
STOP_LAG_S = 0.25         # how long the base takes to stop once told to (s)
SWEEP_STEP_RAD = math.radians(2.0)


@dataclass(frozen=True)
class BaseLimits:
    """Per-call base limits (profile safety.base); a faster motion needs the operator's confirmation."""
    max_speed_mps: float = 0.3
    max_turn_radps: float = 0.4
    max_distance_m: float = 1.5
    max_turn_rad: float = 3.2

    @staticmethod
    def from_profile(profile) -> "BaseLimits":
        d = BaseLimits()
        return BaseLimits(*(float(profile.get(f"safety.base.{k}", getattr(d, k)))
                            for k in ("max_speed_mps", "max_turn_radps", "max_distance_m", "max_turn_rad")))


class BehindBlocked(RuntimeError):
    """A base motion stopped short of the worktop behind the robot."""


def _sweep(yaw: float, angle: float) -> List[float]:
    """The headings a turn in place by angle from yaw passes, SWEEP_STEP_RAD apart, both ends included."""
    n = max(1, math.ceil(abs(angle) / SWEEP_STEP_RAD))
    return [yaw + angle * i / n for i in range(n + 1)]


class BaseTools:
    """Mixed into ToolBox."""

    def _head_ahead(self, tick: Tick) -> None:
        """Turn the head yaw back to 0 (pitch unchanged) so a base motion's image shows where the base is heading."""
        head = self.robot.head
        if head is not None and "head_yaw" in head.limits() and abs(head.joints()["head_yaw"]) > HEAD_AHEAD_TOL:
            head.set_joints({"head_yaw": 0.0}, tick)

    def move(self, distance_m: float, speed_mps: float = 0.2) -> ToolResult:
        args = {"distance_m": distance_m, "speed_mps": speed_mps}

        def run() -> ToolResult:
            if self.robot.base is None:
                raise NotImplementedError("this robot has no base")
            if speed_mps <= 0:
                raise ValueError("speed_mps must be positive; use a negative distance_m to back up")
            if speed_mps > self.limits.max_speed_mps:
                return failure(R.NEEDS_CONFIRMATION, f"speed {speed_mps} m/s exceeds the low-speed limit of {self.limits.max_speed_mps} m/s; only the operator can allow this")
            if abs(distance_m) > self.limits.max_distance_m:
                return failure(R.LIMIT, f"distance limit is {self.limits.max_distance_m} m per call; observe and call again")
            if (busy := extended_arms(self.robot)):
                return failure(R.LIMIT, f"the base is locked while arm {busy} is extended; retract it first, or use move_base_with_hand to drive with the arm out")
            leg, held = self.behind_leg(distance_m, speed_mps)
            if held and abs(leg) < 0.01:
                return failure(R.LIMIT, f"not driven: {held}. Drive forward, away from it, or move along it", measured=self._state())

            def body(tick: Tick) -> ToolResult:
                self._head_ahead(tick)
                self.robot.base.move(leg, speed_mps, tick)
                said = [f"drove {abs(leg):.2f} m of the {abs(distance_m):.2f} m asked: {held}"] if held else []
                return success(reasons=said, commanded={"distance_m": distance_m}, measured=self._state())
            return self._motion("move", body)
        return self.call("move", args, run)

    def turn(self, angle_deg: float, speed_deg_s: float = 15.0) -> ToolResult:
        args = {"angle_deg": angle_deg, "speed_deg_s": speed_deg_s}

        def run() -> ToolResult:
            if self.robot.base is None:
                raise NotImplementedError("this robot has no base")
            rate, angle = math.radians(speed_deg_s), math.radians(angle_deg)
            if rate <= 0:
                raise ValueError("speed_deg_s must be positive; use a negative angle_deg to turn right")
            if rate > self.limits.max_turn_radps:
                return failure(R.NEEDS_CONFIRMATION, f"turn rate {speed_deg_s} deg/s exceeds the low-speed limit of {math.degrees(self.limits.max_turn_radps):.0f} deg/s; only the operator can allow this")
            if abs(angle) > self.limits.max_turn_rad:
                return failure(R.LIMIT, f"turn limit is {math.degrees(self.limits.max_turn_rad):.0f} deg per call")
            if (busy := extended_arms(self.robot)):
                return failure(R.LIMIT, f"the base is locked while arm {busy} is extended; retract it first, or use move_base_with_hand to drive with the arm out")
            p = self.robot.base.pose()
            if p is not None and (why := self.behind_turns(f"turning {angle_deg:+.0f} degrees here", [(p.x, p.y, p.yaw, angle)])):
                return failure(R.LIMIT, f"not turned: {why}", measured=self._state())

            def body(tick: Tick) -> ToolResult:
                self._head_ahead(tick)
                self.robot.base.turn(angle, rate, tick)
                return success(commanded={"angle_deg": angle_deg}, measured=self._state())
            return self._motion("turn", body)
        return self.call("turn", args, run)

    def go_to(self, x: float, y: float, yaw_deg: float) -> ToolResult:
        args = {"x": x, "y": y, "yaw_deg": yaw_deg}

        def run() -> ToolResult:
            p = self.robot.base.pose()
            if math.hypot(x - p.x, y - p.y) > self.limits.max_distance_m:
                return failure(R.LIMIT, f"go_to moves at most {self.limits.max_distance_m} m per call; pick a nearer waypoint")
            if (busy := extended_arms(self.robot)):
                return failure(R.LIMIT, f"the base is locked while arm {busy} is extended; use move_to_posture rest first, "
                                        "or move_base_with_hand to drive with the arm out")
            yaw = math.radians(yaw_deg)  # go_to turns toward the place, then to yaw there
            if math.hypot(x - p.x, y - p.y) > 0.01:
                way = math.atan2(y - p.y, x - p.x)
                turns = [(p.x, p.y, p.yaw, wrap(way - p.yaw)), (x, y, way, wrap(yaw - way))]
            else:
                turns = [(p.x, p.y, p.yaw, wrap(yaw - p.yaw))]
            if (why := self.behind_turns("this go_to", turns)):
                return failure(R.LIMIT, f"not driven: {why}", measured=self._state())

            def body(tick: Tick) -> ToolResult:
                speed, rate = min(0.25, self.limits.max_speed_mps), min(0.35, self.limits.max_turn_radps)
                go = getattr(self.robot.base, "go_to", None)   # the R1-D's own (R1dBase.go_to)
                if go is not None:
                    backed = go(x, y, yaw, tick=tick, speed_mps=speed, turn_rate=rate)
                else:
                    backed = drive_to(self.robot, x, y, yaw, tick, speed=speed, turn_rate=rate)
                q = self.robot.base.pose()
                return success(commanded={"x": x, "y": y, "yaw_deg": yaw_deg}, measured=self._state(),
                               audit_only={"heading_error_deg": round(math.degrees(wrap(q.yaw - yaw)), 2),
                                           "point_error_m": round(math.hypot(x - q.x, y - q.y), 3),
                                           "backed_m": round(backed, 3)})
            return self._motion("go_to", body)
        return self.call("go_to", args, run)

    # ---- the worktop behind the robot (BEHIND_KEEP_M) ----------------------------------------------------------------
    def _behind(self) -> Optional[tuple]:
        """The worktop behind, in the world: ((x, y) middle of its front edge, unit normal toward the microwave,
        base box (x_min, x_max, y_half about the turning centre), aisle width, worktop length); None before the
        microwave is measured or without the scene's aisle data or the profile's base box."""
        box = self.robot.profile.get("geometry.base_box_m")
        rec = self.world.get("microwave")
        if not box or rec is None or rec.yaw is None or self.robot.base is None or self.robot.base.pose() is None:
            return None
        scene = known.load()
        aisle, length = scene.measured.get("aisle_width"), scene.measured.get("worktop_behind_length")
        if aisle is None or length is None:
            return None
        n = (math.cos(rec.yaw), math.sin(rec.yaw))  # the microwave's x: into it, away from the worktop behind
        back = scene.microwave.worktop_front_x - aisle  # along the microwave's middle line
        return (rec.pos[0] + back * n[0], rec.pos[1] + back * n[1]), n, tuple(float(v) for v in box), aisle, length

    @staticmethod
    def _clearance(behind: tuple, x: float, y: float, yaws: Sequence[float]) -> float:
        """The base's least distance in front of that edge (m, negative past it) at (x, y) over each of yaws, counting
        only the part of the base within the worktop's length (inf if none is)."""
        (px, py), (nx, ny), (x0, x1, half), _, length = behind
        out = math.inf
        for yaw in yaws:
            c, s = math.cos(yaw), math.sin(yaw)
            corners = []   # round the box: (in front of the edge, along it from its middle)
            for ax, ay in ((x0, -half), (x1, -half), (x1, half), (x0, half)):
                dx, dy = x + ax * c - ay * s - px, y + ax * s + ay * c - py
                corners.append((dx * nx + dy * ny, dy * nx - dx * ny))
            for (f0, a0), (f1, a1) in zip(corners, corners[1:] + corners[:1], strict=False):
                # each side of the box cut to the worktop's length; a side is nearest at one of the ends of its cut part
                lo, hi = 0.0, 1.0
                if a1 != a0:
                    u, v = (-length / 2 - a0) / (a1 - a0), (length / 2 - a0) / (a1 - a0)
                    lo, hi = max(lo, min(u, v)), min(hi, max(u, v))
                elif abs(a0) > length / 2:
                    continue
                if lo <= hi:
                    out = min(out, f0 + (f1 - f0) * lo, f0 + (f1 - f0) * hi)
        return out

    @staticmethod
    def _behind_said(behind: tuple, now: float) -> str:
        where = (f"the base's nearest part is {now:.2f} m in front of it" if math.isfinite(now) else
                 "the base is beside it, past one of its ends")
        return (f"the worktop behind the robot (its edge {behind[3]:.2f} m from the microwave worktop's front edge, "
                f"{behind[4]:.2f} m long and centred on the microwave, placed by where the microwave was last measured): "
                f"{where}, and the base keeps {BEHIND_KEEP_M} m from it")

    def behind_leg(self, distance_m: float, speed_mps: float) -> Tuple[float, Optional[str]]:
        """A straight leg cut short to keep the corners BEHIND_KEEP_M plus the stopping lag off the worktop behind:
        (distance to drive (m), why it is shorter or None)."""
        behind = self._behind()
        if behind is None:
            return distance_m, None
        p = self.robot.base.pose()
        now = self._clearance(behind, p.x, p.y, [p.yaw])
        rate = math.cos(p.yaw) * behind[1][0] + math.sin(p.yaw) * behind[1][1]  # clearance gained per meter forward
        if distance_m * rate >= 0:
            return distance_m, None
        room = (now - BEHIND_KEEP_M - STOP_LAG_S * speed_mps) / abs(rate)
        if room >= abs(distance_m):
            return distance_m, None
        return math.copysign(max(room, 0.0), distance_m), self._behind_said(behind, now)

    def behind_turns(self, what: str, turns: Sequence[Tuple[float, float, float, float]]) -> Optional[str]:
        """Why turns in place, each (x, y, start yaw, angle; rad), with straight legs between them (checked at their
        ends), would bring a corner nearer than BEHIND_KEEP_M, and nearer than now, to the worktop behind, or None."""
        behind = self._behind()
        if behind is None:
            return None
        p = self.robot.base.pose()
        now = self._clearance(behind, p.x, p.y, [p.yaw])
        least = min(self._clearance(behind, x, y, _sweep(yaw, a)) for x, y, yaw, a in turns)
        if least >= min(BEHIND_KEEP_M, now - 0.005):
            return None
        rate = math.cos(p.yaw) * behind[1][0] + math.sin(p.yaw) * behind[1][1]
        then = (f"drive forward about {(BEHIND_KEEP_M - least) / rate + 0.02:.2f} m first" if rate > 0.3 else
                "drive the base away from it first")
        return (f"{what} would swing a corner of the base to {least:.2f} m from the edge of "
                f"{self._behind_said(behind, now)}; {then}")

    def behind_watch(self, tick: Tick) -> Tick:
        """Wrap tick to stop a base motion (BehindBlocked) once a corner comes nearer than BEHIND_STOP_M to the worktop
        behind, and nearer than at the start; tick unchanged when that worktop is not known."""
        behind = self._behind()
        if behind is None:
            return tick
        base = self.robot.base
        p = base.pose()
        start = self._clearance(behind, p.x, p.y, [p.yaw])

        def watched() -> None:
            tick()
            q = base.pose()
            now = self._clearance(behind, q.x, q.y, [q.yaw])
            if now < BEHIND_STOP_M and now < start - 0.005:
                raise BehindBlocked(f"stopped, {self._behind_said(behind, now)}. Drive forward, away from it, before you turn "
                                    "or back up here")
        return watched
