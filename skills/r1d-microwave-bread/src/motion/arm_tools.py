"""Arm tools in Cartesian space: the caller names a point and this code does the IK, joint and force limits; plans
expire once anything moves. Mixed into ToolBox."""
from __future__ import annotations

import math
import uuid
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from motion.base_assist import AssistStopped, drive_with_hand
from motion.drive import _known_posture, wrap
from motion.manipulator import Manipulator, Unreachable
from motion import results as R
from motion.results import ToolResult, failure, success
from robot.hal import Tick, TooClose
from robot.model import spec

APPROACHES = ("any", "down", "forward", "side", "under")
UNDER_IN_DEG = 30.0      # approach=under: fingers turned from the base heading toward the midline (deg)
UNDER_DOWN_DEG = 30.0    # approach=under: fingers below level, the tilt a held plate takes (deg)
HOLD_W_ROT = 0.3          # guarded_move: soft weight that keeps the hand's orientation along the line
MIN_PLAN_Z = 0.06        # lowest plan target, so a free move cannot drive the hand into the floor (m)
MAX_GUARDED_M = 0.30
MAX_ARC_DEG = 90.0        # arc_move: most per call (deg)
ARC_RADIUS_M = (0.05, 1.0)  # arc_move: allowed pivot distance from the fingertip (m)
# On an arm that does not measure contact, a hand that ends short of its command has met something.
SHORT_STOP_M = 0.008      # shortfall along the line that means contact (m),
SHORT_STOP_SHARE = 0.05   # plus this share of the move
# The shortfall is judged with the hand at rest: a moving hand trails its command.
REST_STEP_S = 0.1         # how often the hand is checked while it comes to rest (s)
REST_WINDOW_S = 0.3       # at rest: it moved less than REST_MOVE_M along the line over this long (s)
REST_MOVE_M = 0.002
REST_MAX_S = 1.5          # longest wait for it to come to rest (s)
SETTLE_MIN_MOVE_M = 0.03  # shortest move after which the arm is settled onto its command (m)
FREE_MOVE_FORCE_N = 40.0
PLAN_TTL_S = 120.0
LIFT_PROBE_M = 0.05       # plan_hand_move hint: spacing of the lift heights tried (m)
LIFT_PROBE_STEPS = 6      # most steps tried up and down, nearest first
LIFT_PROBE_MIN_M = 0.15   # lowest lift tried: lower, an arm move can dip the hand to the floor (m)
SELF_HINT = ("kept off its own body: a hand sent across the body's midline or close beside it ends up against the waist. "
             "Aim for a point on the hand's own side of the midline, or move the base so that the point stands more in "
             "front of it")
ASSIST_MAX_M = 0.5        # move_base_with_hand: most per call (m)
ASSIST_MAX_DEG = 30.0
ASSIST_MAX_MPS = 0.10     # slow, so the arm keeps up and contact is caught early (m/s)
ASSIST_MAX_DEG_S = 10.0
MAX_TWIST_DEG = 180.0     # twist_hand: most per call (deg)
MAX_TILT_DEG = 60.0       # tilt_hand: most per call (deg)
TILT_MIN_LEVEL_DEG = 10.0  # tilt_hand: least finger angle from vertical that still has a level line across (deg)
KEEP_CONFIG_MAX_RAD = 0.4  # plan_hand_move keep_config: most any joint may turn (rad)


class ArmTools:
    """Mixed into ToolBox. Needs robot.kinematics and arms that expose free_joints() and tcp_world()."""

    def _arm_setup(self) -> None:
        self.plans: Dict[str, Dict[str, Any]] = {}
        # Per arm left pressing: (command offset beyond the hand while free, world m; last_body_motion_end then).
        self._pressing: Dict[str, Tuple[np.ndarray, float]] = {}
        self._manipulators: Dict[str, Manipulator] = {}

    def _manipulator(self, arm: Optional[str]) -> Manipulator:
        arms = self.robot.arms
        key = arm or ("right" if "right" in arms else next(iter(arms)))
        if key not in arms:
            raise ValueError(f"unknown arm {key!r}; available: {sorted(arms)}")
        if key not in self._manipulators:
            seeds = {}
            # Not the front posture: from it, plans just ahead of the base put the upper arm against the body.
            for posture in ("ready", "tuck"):
                values = (self.robot.profile.get("postures") or {}).get(posture, {})
                if isinstance(values, dict) and key in values:
                    seeds[posture] = dict(zip(arms[key].joint_names(), values[key], strict=False))
            # Plans settle near the ready posture: elbow low, wrist straight, clear of the joint limits.
            self._manipulators[key] = Manipulator(self.robot, key, self.robot.kinematics, seeds=list(seeds.values()),
                                                  rest=seeds.get("ready"))
        return self._manipulators[key]

    def _waist_allowed(self, side: str) -> bool:
        """Whether a motion of this arm may turn the waist: only with every other arm at rest or tucked, since the
        waist swings both arms."""
        for name, arm in self.robot.arms.items():
            if name != side and _known_posture(self.robot, name, arm) not in ("rest", "tuck"):
                return False
        return True

    def _at_rest(self, man: Manipulator, tick: Tick, way: np.ndarray) -> np.ndarray:
        """The measured fingertip (world), the command held, once it moves less than REST_MOVE_M along `way` over
        REST_WINDOW_S, or after REST_MAX_S."""
        seen = [man.tip_world()]
        window = int(round(REST_WINDOW_S / REST_STEP_S))
        for _ in range(int(round(REST_MAX_S / REST_STEP_S))):
            tick()
            self.clock.sleep(REST_STEP_S)
            seen.append(man.tip_world())
            if len(seen) > window and abs(float((seen[-1] - seen[-1 - window]) @ way)) < REST_MOVE_M:
                break
        return seen[-1]

    def _approach(self, approach: str, side: str, in_deg: float = UNDER_IN_DEG, down_deg: float = UNDER_DOWN_DEG) -> Optional[np.ndarray]:
        if approach not in APPROACHES:
            raise ValueError(f"approach must be one of {APPROACHES}")
        if approach == "down":
            return np.array([0.0, 0.0, -1.0])
        if approach in ("forward", "side"):
            yaw = self.robot.base.pose().yaw
            return np.array([math.cos(yaw), math.sin(yaw), 0.0])
        if approach == "under":
            a, down = self._under_angles(side, in_deg, down_deg)
            return np.array([math.cos(down) * math.cos(a), math.cos(down) * math.sin(a), -math.sin(down)])
        return None

    def _under_angles(self, side: str, in_deg: float = UNDER_IN_DEG, down_deg: float = UNDER_DOWN_DEG) -> Tuple[float, float]:
        """approach=under: the fingers' world heading (turned toward the midline) and their angle below level (rad)."""
        return (self.robot.base.pose().yaw + math.radians(in_deg) * (-1.0 if side == "left" else 1.0),
                math.radians(down_deg))

    def _close_axis(self, approach: str, side: str, in_deg: float = UNDER_IN_DEG, down_deg: float = UNDER_DOWN_DEG) -> Optional[np.ndarray]:
        """The closing direction to hold (world), or None: for side, level across the base heading; for under, up-down
        square to the fingers, upward for the left hand and downward for the right, so each wrist camera sits on the
        plate's side and no joint ends at its limit."""
        if approach == "under":
            a, down = self._under_angles(side, in_deg, down_deg)
            up = np.array([math.sin(down) * math.cos(a), math.sin(down) * math.sin(a), math.cos(down)])
            return up if side == "left" else -up
        if approach != "side":
            return None
        yaw = self.robot.base.pose().yaw
        return np.array([-math.sin(yaw), math.cos(yaw), 0.0])

    def _in_base(self, xyz) -> list:
        p = self.robot.base.pose()
        dx, dy = xyz[0] - p.x, xyz[1] - p.y
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        return [round(c * dx + s * dy, 3), round(-s * dx + c * dy, 3), round(float(xyz[2]), 3)]

    def hand_state(self) -> Dict[str, Any]:
        out = {}
        for name in self.robot.arms:
            try:
                man = self._manipulator(name)
                tip = man.tip_world()
                finger, closing = man.hand_axes()
                out[name] = {"tip_world": [round(float(v), 3) for v in tip], "tip_in_base": self._in_base(tip),
                             # fingers above (+) or below (-) horizontal, and the closing direction away from level
                             "finger_pitch_deg": round(math.degrees(math.asin(max(-1.0, min(1.0, float(finger[2]))))), 1),
                             "roll_deg": round(self._roll_deg(closing), 1)}
            except Exception:  # a hand state must never break get_status
                continue
        return out

    # ---- tools --------------------------------------------------------------------------------
    def _lift_that_reaches(self, solve) -> Optional[float]:
        """The lift height (m) nearest the current one at which solve() succeeds, or None."""
        part = self.robot.lift
        if part is None:
            return None
        joints = spec(self.robot.model).lift
        lo, hi = part.limits()
        h0 = part.height()
        for k in sorted(range(-LIFT_PROBE_STEPS, LIFT_PROBE_STEPS + 1), key=lambda k: (abs(k), k)):
            h = round(h0 + k * LIFT_PROBE_M, 2)
            if k == 0 or not max(lo, LIFT_PROBE_MIN_M) <= h <= hi:
                continue
            try:
                solve(state_override={j: h / len(joints) for j in joints}, random_seeds=6)
                return h
            except Unreachable:
                continue
        return None

    def plan_hand_move(self, x: float, y: float, z: float, arm: Optional[str] = None, approach: str = "any",
                       close_deg: Optional[float] = None, keep_config: bool = False,
                       in_deg: Optional[float] = None, down_deg: Optional[float] = None, fixed_waist: bool = False) -> ToolResult:
        """Plan the fingertip to world (x, y, z) (m) and return a plan_id for execute_plan.
        in_deg/down_deg override the under angles (deg); fixed_waist keeps the waist still."""
        args = {"x": x, "y": y, "z": z, "arm": arm, "approach": approach, "close_deg": close_deg}
        if keep_config:
            args["keep_config"] = True
        if in_deg is not None or down_deg is not None:
            args.update(in_deg=in_deg, down_deg=down_deg)
        if fixed_waist:
            args["fixed_waist"] = True
        under = {"in_deg": UNDER_IN_DEG if in_deg is None else float(in_deg),
                 "down_deg": UNDER_DOWN_DEG if down_deg is None else float(down_deg)}

        def run() -> ToolResult:
            man = self._manipulator(arm)
            target = np.array([x, y, z], dtype=float)
            if z < MIN_PLAN_Z:
                return failure(R.LIMIT, f"z={z:.3f} m is too close to the floor for a free move (minimum {MIN_PLAN_Z} m); plan above it, then use guarded_move down")
            in_base = self._in_base(target)
            waist = not fixed_waist and self._waist_allowed(man.side)
            if approach != "under" and (in_deg is not None or down_deg is not None):
                return failure(R.BAD_ARGS, "in_deg and down_deg go with approach under")
            if not (0.0 <= under["in_deg"] <= 90.0 and 0.0 <= under["down_deg"] <= 70.0):
                return failure(R.BAD_ARGS, "in_deg between 0 and 90, down_deg between 0 and 70")
            appr, close = self._approach(approach, man.side, **under), self._close_axis(approach, man.side, **under)
            if close_deg is not None:
                if approach not in ("down", "forward", "side"):
                    return failure(R.BAD_ARGS, "close_deg goes with approach down, forward or side: it sets which way the fingers close, seen from above")
                if approach != "down" and abs(abs(wrap(math.radians(float(close_deg)))) - math.pi / 2) > math.radians(30):
                    return failure(R.BAD_ARGS, "with approach forward or side the fingers point along the base heading, so they close "
                                               "across it: close_deg near 90 (closing toward the left) or -90 (toward the right)")
                a = self.robot.base.pose().yaw + math.radians(float(close_deg))
                close = np.array([math.cos(a), math.sin(a), 0.0])
            start_state = man.commanded_state() if keep_config else None
            strict = close_deg is not None or approach == "under"

            def solve(**kw):
                # Loose tolerances: an exact orientation often has no solution, and pushing or grasping allow tilt.
                # strict: the closing sign sets the room left for a later twist and the wrist camera's side.
                if keep_config:  # from the commanded joints only, so the arm keeps its configuration
                    return man.solve(target, appr, use_waist=waist, multi_seed=False, pos_tol=0.015, tilt_tol=25.0, w_rot=0.15,
                                     close=close, strict_close=strict, state_override=start_state)
                return man.solve(target, appr, use_waist=waist, pos_tol=0.015, tilt_tol=25.0, w_rot=0.15, close=close,
                                 strict_close=strict, **kw)
            try:
                sol = solve()
            except Unreachable as e:
                if keep_config:
                    return failure(R.UNREACHABLE, str(e), "not reachable in the arm's current configuration: plan without keep_config "
                                                          "(the arm may change configuration on the way), or choose a nearer point",
                                   measured={"target_in_base": in_base})
                lift = self._lift_that_reaches(solve)
                hint = (f"the point is reachable with the lift at {lift:.2f} m: set_lift to {lift:.2f}, then plan again "
                        "(the lift raises the shoulders only; the table, the plate and what was measured do not move)"
                        if lift is not None else
                        "the point is outside the arm's reach from here; drive so that it is about 0.3 to 0.6 m ahead of the base, then plan again")
                return failure(R.UNREACHABLE, str(e), hint, measured={"target_in_base": in_base})
            if (why := self._path_problem(man, sol.q)) is not None:  # said now, not when the plan is run
                return failure(R.LIMIT, f"no plan: on the way there {why}",
                               "plan for a point farther ahead of the body, or on the hand's own side of its midline (a point "
                               "across it stays refused whatever posture the arm starts from), or move the base so that the "
                               "target is; an empty hand that hangs beside the body may first be brought out in front of it "
                               "(move_to_posture to a raised posture), never a hand that holds something",
                               measured={"target_in_base": in_base})
            now = start_state or man.commanded_state()
            change = max((abs(v - now[n]) for n, v in sol.q.items() if n in now), default=0.0)
            if keep_config and change > KEEP_CONFIG_MAX_RAD:
                return failure(R.LIMIT, f"no plan in the arm's current configuration: a joint would turn {change:.2f} rad",
                               "plan without keep_config, or reach the point in smaller steps", measured={"target_in_base": in_base})
            plan_id = "p" + uuid.uuid4().hex[:8]
            self.plans[plan_id] = {"arm": man.side, "q": dict(sol.q), "t": self.clock.now(), "target": target.tolist()}
            measured = {"plan_id": plan_id, "arm": man.side, "error_cm": round(sol.error_m * 100, 1),
                        "tilt_deg": None if sol.tilt_deg is None else round(sol.tilt_deg, 1), "target_in_base": in_base,
                        "max_joint_change_rad": round(change, 3), "joint_goal": {n: round(float(v), 3) for n, v in sol.q.items()}}
            if approach in ("side", "under"):
                measured["roll_deg"] = round(self._planned_roll(man, sol.q), 1)
            return success(measured=measured)
        return self.call("plan_hand_move", args, run)

    @staticmethod
    def _path_problem(man: Manipulator, q: Dict[str, float]) -> Optional[str]:
        """Why the arm cannot go straight to joint values q (Arm.path_problem), or None, also from an arm without that
        check."""
        check = getattr(man.arm, "path_problem", None)
        if check is None:
            return None
        names = man.arm.joint_names()
        current = dict(zip(names, man.arm.q(), strict=False))
        target = [q.get(name, current[name]) for name in names]
        waist = q.get(spec(man.robot.model).waist_yaw)  # a plan that turns the waist: checked with it, as it is run
        return check(target) if waist is None else check(target, waist_yaw=waist)

    @staticmethod
    def _roll_deg(close_axis: np.ndarray) -> float:
        """The closing direction's angle from horizontal, deg (0: the fingers close level)."""
        return math.degrees(math.asin(min(1.0, abs(float(close_axis[2])))))

    def _planned_roll(self, man: Manipulator, q: Dict[str, float]) -> float:
        import mujoco
        state = {**man.state(), **q}
        with man.kin.lock:  # Kinematics.lock
            man.kin.set_state(state)
            mujoco.mj_kinematics(man.kin.m, man.kin.d)
            R = man.kin.d.site_xmat[mujoco.mj_name2id(man.kin.m, mujoco.mjtObj.mjOBJ_SITE, man.tip)].reshape(3, 3).copy()
        return self._roll_deg(R[:, 1])

    def execute_plan(self, plan_id: str) -> ToolResult:
        args = {"plan_id": plan_id}

        def run() -> ToolResult:
            plan = self.plans.get(plan_id)
            if plan is None:
                return failure(R.BAD_ARGS, f"unknown plan {plan_id}; call plan_hand_move")
            if plan["t"] < self.last_body_motion_end or self.clock.now() - plan["t"] > PLAN_TTL_S:
                return failure(R.STALE_FRAME, "the robot moved or time passed since this plan; plan again")
            man = self._manipulator(plan["arm"])

            def body(tick: Tick) -> ToolResult:
                res = man.apply(plan["q"], tick, FREE_MOVE_FORCE_N)
                # Settle out the arm's gravity sag, so the hand ends where the plan put it.
                settled = man.settle(tick) if res.reason == "reached" else None
                tip = man.tip_world()
                err = float(np.linalg.norm(tip - np.array(plan["target"])))
                out = {"reason": res.reason, "tip_world": [round(float(v), 3) for v in tip], "error_cm": round(err * 100, 1)}
                if res.reason == "contact":
                    return failure(R.CONTACT, f"stopped on contact ({res.contact_force_n:.0f} N) before the target", measured=out)
                if res.reason == "tracking_error":
                    out["detail"] = res.detail
                    return failure(R.FAULT, "arm stopped because joint tracking feedback is abnormal; contact was not confirmed", measured=out)
                return success(measured=out, audit_only={"settle": settled} if settled else {})
            self.plans.pop(plan_id, None)
            return self._motion("execute_plan", body)
        return self.call("execute_plan", args, run)

    def guarded_move(self, dx: float, dy: float, dz: float, arm: Optional[str] = None,
                     max_force_n: float = 25.0, speed_mps: float = 0.05, fixed_waist: bool = False) -> ToolResult:
        """Move the fingertip in a straight line by (dx, dy, dz) (world, m), stopping on contact (max_force_n, N).
        fixed_waist keeps the waist still, since turning it swings the other arm."""
        args = {"dx": dx, "dy": dy, "dz": dz, "arm": arm, "max_force_n": max_force_n, "speed_mps": speed_mps}
        if fixed_waist:
            args["fixed_waist"] = True

        def run() -> ToolResult:
            limit = float(self.robot.profile.get("safety.arm.force_limit_n", 30.0))
            if not 1.0 <= max_force_n <= limit:
                return failure(R.LIMIT, f"max_force_n must be between 1 and {limit} N")
            if not 0.005 <= speed_mps <= 0.15:
                return failure(R.LIMIT, "speed_mps must be between 0.005 and 0.15")
            delta = np.array([dx, dy, dz], dtype=float)
            dist = float(np.linalg.norm(delta))
            if dist > MAX_GUARDED_M or dist < 1e-3:
                return failure(R.LIMIT, f"move between 1 mm and {MAX_GUARDED_M} m per call")
            man = self._manipulator(arm)
            start = man.tip_world()  # measured, for how far it moved
            # Start the line from the commanded tip: from the measured one a held arm first drops by its sag.
            aim = man.tip_world(commanded=True)
            floor_z = float(self.robot.profile.get("safety.guarded_floor_z_m", -0.005))
            if aim[2] + dz < floor_z:
                return failure(R.LIMIT, f"that would push the fingertip below {floor_z:.2f} m relative to the floor")

            # Hold the hand's orientation: solving for position alone lets the wrist droop.
            finger, closing = man.hand_axes(commanded=True)
            hold = {"approach": finger, "close": closing, "w_rot": HOLD_W_ROT}
            # A hand left pressing already trails its command: measure the shortfall from the free offset (_pressing).
            side = man.side
            held = self._pressing.get(side)
            pressing = held is not None and held[1] == self.last_body_motion_end
            free = held[0] if pressing else aim - start
            gap0 = (aim - start) - free if pressing else None
            left: List[np.ndarray] = []  # gets free when the move ends with the hand still pressing

            def body(tick: Tick) -> ToolResult:
                self._pressing.pop(side, None)
                try:
                    res = man.line_to(aim + delta, tick, speed=speed_mps, force_limit_n=max_force_n, pos_tol=0.02, tilt_tol=180.0,
                                      use_waist=not fixed_waist and self._waist_allowed(side), **hold)
                except (Unreachable, TooClose) as e:
                    # The hand may have met something before the line ended: check its shortfall as below.
                    end = man.tip_world()
                    out = {"moved_m": round(float(np.linalg.norm(end - start)), 3), "tip_world": [round(float(v), 3) for v in end]}
                    code, why = ((R.UNREACHABLE, f"stopped where the arm ran out of reach: {e}") if isinstance(e, Unreachable) else
                                 (R.LIMIT, f"stopped short of the robot's own body: {e}"))
                    hints = () if isinstance(e, Unreachable) else (SELF_HINT,)
                    went = man.tip_world(commanded=True) - aim
                    gap = went - (end - start)
                    if gap0 is not None:
                        gap = gap + gap0
                    short = float(gap @ delta) / dist
                    if short > SHORT_STOP_M + SHORT_STOP_SHARE * float(np.linalg.norm(went)):
                        end = self._at_rest(man, tick, delta / dist)
                        out.update(moved_m=round(float(np.linalg.norm(end - start)), 3), tip_world=[round(float(v), 3) for v in end])
                        gap = went - (end - start) + (gap0 if gap0 is not None else 0.0)
                        short = float(gap @ delta) / dist
                    if short > SHORT_STOP_M + SHORT_STOP_SHARE * float(np.linalg.norm(went)):
                        left.append(free)
                        out["short_m"] = round(short, 3)
                        return failure(code, why, f"before that the hand had met something: it is {short * 100:.1f} cm short of its "
                                                  f"command and presses on what stopped it. To stop pressing, move the hand back by at "
                                                  f"least {short * 100:.1f} cm", *hints, measured=out)
                    if gap0 is not None and float(np.linalg.norm(gap)) > SHORT_STOP_M:
                        left.append(free)         # it was pressing before this move and still is
                    return failure(code, why, *hints, measured=out)
                end = man.tip_world()
                out = {"reason": res.reason, "moved_m": round(float(np.linalg.norm(end - start)), 3),
                       "tip_world": [round(float(v), 3) for v in end]}
                if res.reason == "contact":
                    out["contact_n"] = round(res.contact_force_n, 1)
                    return failure(R.CONTACT, f"stopped on contact ({res.contact_force_n:.0f} N)", measured=out)
                if res.reason == "tracking_error":
                    out["detail"] = res.detail
                    return failure(R.FAULT, "arm stopped because joint tracking feedback is abnormal; contact was not confirmed", measured=out)
                # Short of where its command went (not of what was asked), once at rest, the hand is against something.
                gap = (man.tip_world(commanded=True) - aim) - (end - start)
                if gap0 is not None:
                    gap = gap + gap0
                short = float(gap @ delta) / dist
                if short > SHORT_STOP_M + SHORT_STOP_SHARE * dist:
                    end = self._at_rest(man, tick, delta / dist)
                    out.update(moved_m=round(float(np.linalg.norm(end - start)), 3), tip_world=[round(float(v), 3) for v in end])
                    gap = (man.tip_world(commanded=True) - aim) - (end - start) + (gap0 if gap0 is not None else 0.0)
                    short = float(gap @ delta) / dist
                if short > SHORT_STOP_M + SHORT_STOP_SHARE * dist:
                    left.append(free)
                    out.update(reason="stopped_short", short_m=round(short, 3))
                    how = (f"the hand stopped {short * 100:.1f} cm short of the {dist * 100:.1f} cm it was sent" if gap0 is None else
                           f"the hand is {short * 100:.1f} cm short of its command after these {dist * 100:.1f} cm (it was pressing before them)")
                    return failure(R.CONTACT, f"{how}: it is against something. This arm does not measure contact and is still "
                                              "commanded the whole way, so it presses on what stopped it",
                                   f"to stop pressing, move the hand back by at least {short * 100:.1f} cm", measured=out)
                if gap0 is not None and float(np.linalg.norm(gap)) > SHORT_STOP_M:
                    left.append(free)  # taken back only partly, or slid along what it presses on: still pressing
                # Settle out the changed sag after a long free move; not after a short correction or a pressing start.
                settled = man.settle(tick) if dist >= SETTLE_MIN_MOVE_M and gap0 is None else None
                if settled:
                    end = man.tip_world()
                    out.update(moved_m=round(float(np.linalg.norm(end - start)), 3), tip_world=[round(float(v), 3) for v in end])
                return success(measured=out, audit_only={"settle": settled} if settled else {})
            res = self._motion("guarded_move", body)
            if left:
                self._pressing[side] = (left[0], self.last_body_motion_end)
            return res
        return self.call("guarded_move", args, run)

    def arc_move(self, pivot_x: float, pivot_y: float, angle_deg: float, arm: Optional[str] = None,
                 max_force_n: float = 25.0, speed_mps: float = 0.03) -> ToolResult:
        """Move the fingertip along a level arc about the vertical line through world (pivot_x, pivot_y) (m), the hand
        keeping its direction, as round a door's hinge; positive angle_deg is counterclockwise seen from above."""
        args = {"pivot_x": pivot_x, "pivot_y": pivot_y, "angle_deg": angle_deg, "arm": arm, "max_force_n": max_force_n,
                "speed_mps": speed_mps}

        def run() -> ToolResult:
            limit = float(self.robot.profile.get("safety.arm.force_limit_n", 30.0))
            if not 1.0 <= max_force_n <= limit:
                return failure(R.LIMIT, f"max_force_n must be between 1 and {limit} N")
            if not 0.005 <= speed_mps <= 0.15:
                return failure(R.LIMIT, "speed_mps must be between 0.005 and 0.15")
            if not 1.0 <= abs(angle_deg) <= MAX_ARC_DEG:
                return failure(R.LIMIT, f"turn between 1 and {MAX_ARC_DEG:.0f} degrees per call (either sign)")
            man = self._manipulator(arm)
            radius = float(np.linalg.norm(man.tip_world(commanded=True)[:2] - np.array([pivot_x, pivot_y], dtype=float)))
            if not ARC_RADIUS_M[0] <= radius <= ARC_RADIUS_M[1]:
                return failure(R.LIMIT, f"the pivot is {radius:.2f} m from the fingertip; it must be between {ARC_RADIUS_M[0]} and "
                                        f"{ARC_RADIUS_M[1]} m away")
            finger, closing = man.hand_axes(commanded=True)

            def body(tick: Tick) -> ToolResult:
                got = man.arc_to([pivot_x, pivot_y], math.radians(angle_deg), tick, approach=finger, close=closing, speed=speed_mps,
                                 force_limit_n=max_force_n, use_waist=self._waist_allowed(man.side), tilt_tol=180.0,
                                 w_rot=HOLD_W_ROT, short_stop=(SHORT_STOP_M, SHORT_STOP_SHARE))
                turned, reason, detail = math.degrees(float(got["turned_rad"])), str(got["reason"]), got["detail"]
                went = f"{abs(turned):.0f} of {abs(angle_deg):.0f} degrees"
                out = {"reason": reason, "turned_deg": round(turned, 1), "asked_deg": angle_deg, "radius_m": round(radius, 3),
                       "tip_world": [round(float(v), 3) for v in man.tip_world()]}
                if detail:
                    out["detail"] = detail
                if reason == "reached":
                    return success(measured=out)
                if reason == "limit":
                    return failure(R.UNREACHABLE, f"stopped where the arm ran out of reach, after {went}: {detail}",
                                   measured=out)
                if reason == "too_close":
                    return failure(R.LIMIT, f"stopped short of the robot's own body after {went}: {detail}", SELF_HINT, measured=out)
                if reason == "stopped_short":
                    out["short_m"] = round(float(got["short_m"]), 3)
                    return failure(R.CONTACT, f"after {went} the hand was {out['short_m'] * 100:.1f} cm behind its command "
                                              "along the arc: it has met something, or what it holds does not turn about this pivot. "
                                              "The command was taken back to where the hand is, so it is not pulling now",
                                   "do not send this arc again: let go, or work out the pivot again", measured=out)
                if reason == "contact":
                    return failure(R.CONTACT, f"stopped on contact after {went} ({detail})", measured=out)
                return failure(R.FAULT, f"the arm stopped after {went} ({reason}): something held it back", measured=out)
            return self._motion("arc_move", body)
        return self.call("arc_move", args, run)

    def twist_hand(self, angle_deg: float, arm: Optional[str] = None, speed_deg_s: float = 20.0) -> ToolResult:
        """Turn the hand about its finger line through the tool point, which stays put; positive angle_deg is
        counterclockwise about the axis from the fingertips to the wrist (right-hand rule)."""
        args = {"angle_deg": angle_deg, "arm": arm, "speed_deg_s": speed_deg_s}

        def run() -> ToolResult:
            if not 1.0 <= abs(angle_deg) <= MAX_TWIST_DEG:
                return failure(R.LIMIT, f"turn between 1 and {MAX_TWIST_DEG:.0f} degrees per call (either sign)")
            if not 2.0 <= speed_deg_s <= 45.0:
                return failure(R.LIMIT, "speed_deg_s must be between 2 and 45")
            man = self._manipulator(arm)
            force = float(self.robot.profile.get("safety.arm.free_move_force_limit_n", FREE_MOVE_FORCE_N))

            def body(tick: Tick) -> ToolResult:
                centre = man.tip_world() - man.tip_offset()
                got = man.twist(math.radians(angle_deg), tick, speed_radps=math.radians(speed_deg_s), force_limit_n=force)
                turned, reason, detail = math.degrees(float(got["turned_rad"])), str(got["reason"]), got["detail"]
                out = {"turned_deg": round(turned, 1), "asked_deg": angle_deg, "reason": reason,
                       "tip_world": [round(float(v), 3) for v in man.tip_world()],
                       "tool_point_moved_m": round(float(np.linalg.norm(man.tip_world() - man.tip_offset() - centre)), 4)}
                if detail:
                    out["detail"] = detail
                if reason == "reached":
                    return success(measured=out)
                if reason == "limit":
                    return failure(R.UNREACHABLE, f"the arm cannot turn the hand further here: turned {turned:.0f} of {angle_deg:.0f} degrees",
                                   "open the hand a little, turn back, take hold again and turn again", measured=out)
                if reason == "too_close":
                    return failure(R.LIMIT, f"stopped short of the robot's own body after {turned:.0f} degrees: {detail}", measured=out)
                if reason == "contact":
                    return failure(R.CONTACT, f"stopped on contact after {turned:.0f} degrees", measured=out)
                return failure(R.FAULT, f"the arm stopped after {turned:.0f} degrees ({reason}): something held it back", measured=out)
            return self._motion("twist_hand", body)
        return self.call("twist_hand", args, run)

    def tilt_hand(self, angle_deg: float, arm: Optional[str] = None, speed_deg_s: float = 10.0) -> ToolResult:
        """Tip the hand up (positive angle_deg) or down about the level line across its fingers through the tool point,
        which stays put, with the gripper kept closed."""
        args = {"angle_deg": angle_deg, "arm": arm, "speed_deg_s": speed_deg_s}

        def run() -> ToolResult:
            if not 1.0 <= abs(angle_deg) <= MAX_TILT_DEG:
                return failure(R.LIMIT, f"tilt between 1 and {MAX_TILT_DEG:.0f} degrees per call (either sign)")
            if not 2.0 <= speed_deg_s <= 20.0:
                return failure(R.LIMIT, "speed_deg_s must be between 2 and 20")
            man = self._manipulator(arm)
            force = float(self.robot.profile.get("safety.arm.free_move_force_limit_n", FREE_MOVE_FORCE_N))

            def pitch_deg() -> float:
                return math.degrees(math.asin(max(-1.0, min(1.0, float(man.hand_axes()[0][2])))))

            def body(tick: Tick) -> ToolResult:
                finger = man.hand_axes()[0]
                if math.hypot(finger[0], finger[1]) < math.sin(math.radians(TILT_MIN_LEVEL_DEG)):
                    return failure(R.LIMIT, "the fingers point straight up or down, so there is no level line across them to tilt about",
                                   "to turn a hand that points down, use twist_hand")
                before = pitch_deg()
                centre = man.tip_world() - man.tip_offset()
                # Counterclockwise about finger x up raises the fingertips.
                got = man.twist(math.radians(angle_deg), tick, speed_radps=math.radians(speed_deg_s), force_limit_n=force,
                                axis=[finger[1], -finger[0], 0.0])
                turned, reason, detail = math.degrees(float(got["turned_rad"])), str(got["reason"]), got["detail"]
                out = {"turned_deg": round(turned, 1), "asked_deg": angle_deg, "reason": reason,
                       "finger_pitch_deg": round(pitch_deg(), 1), "finger_pitch_before_deg": round(before, 1),
                       "tip_world": [round(float(v), 3) for v in man.tip_world()],
                       "tool_point_moved_m": round(float(np.linalg.norm(man.tip_world() - man.tip_offset() - centre)), 4)}
                if detail:
                    out["detail"] = detail
                if reason == "reached":
                    return success(measured=out)
                if reason == "limit":
                    return failure(R.UNREACHABLE, f"the arm cannot tilt the hand further here: turned {turned:.0f} of {angle_deg:.0f} degrees",
                                   "a joint is at its limit in this posture. In the posture plan_hand_move with approach=under gives, "
                                   "0.42 to 0.58 m ahead, the hand tilts 26 degrees or more either way (the robot's model)", measured=out)
                if reason == "too_close":
                    return failure(R.LIMIT, f"stopped short of the robot's own body after {turned:.0f} degrees: {detail}", measured=out)
                if reason == "contact":
                    return failure(R.CONTACT, f"stopped on contact after {turned:.0f} degrees", measured=out)
                return failure(R.FAULT, f"the arm stopped after {turned:.0f} degrees ({reason}): something held it back", measured=out)
            return self._motion("tilt_hand", body)
        return self.call("tilt_hand", args, run)

    def _turn_waist_holding(self, arm: str, yaw_deg: Optional[float], pitch_deg: Optional[float]) -> ToolResult:
        """set_torso with hold_hand: turn the waist to yaw_deg while that arm keeps its hand where it is and pointing
        as it does (Manipulator.turn_waist)."""
        args = {"yaw_deg": yaw_deg, "hold_hand": arm}

        def run() -> ToolResult:
            torso = self.robot.torso
            if torso is None or "waist_yaw" not in torso.limits():
                raise NotImplementedError("this robot has no waist to turn")
            if yaw_deg is None or pitch_deg is not None:
                return failure(R.BAD_ARGS, "with hold_hand give yaw_deg only")
            lo, hi = torso.limits()["waist_yaw"]
            if not lo <= math.radians(yaw_deg) <= hi:
                return failure(R.LIMIT, f"waist_yaw range is {math.degrees(lo):.0f} to {math.degrees(hi):.0f} deg")
            man = self._manipulator(arm)
            force = float(self.robot.profile.get("safety.arm.free_move_force_limit_n", FREE_MOVE_FORCE_N))

            def body(tick: Tick) -> ToolResult:
                tip0, finger0 = man.tip_world(), man.hand_axes()[0]
                got = man.turn_waist(math.radians(yaw_deg), tick, force_limit_n=force)
                turned, reason, detail = math.degrees(float(got["turned_rad"])), str(got["reason"]), got["detail"]
                out = {"waist_deg": round(math.degrees(float(torso.joints()["waist_yaw"])), 1), "turned_deg": round(turned, 1),
                       "reason": reason, "tip_moved_m": round(float(np.linalg.norm(man.tip_world() - tip0)), 4),
                       "finger_turned_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, float(finger0 @ man.hand_axes()[0]))))), 1),
                       "tip_world": [round(float(v), 3) for v in man.tip_world()]}
                if detail:
                    out["detail"] = detail
                if reason == "reached":
                    return success(measured=out)
                if reason == "limit":
                    return failure(R.UNREACHABLE, f"the arm cannot keep the hand where it is with the waist turned further: turned {turned:.0f} degrees",
                                   measured=out)
                if reason == "too_close":
                    return failure(R.LIMIT, f"stopped short of the robot's own body after {turned:.0f} degrees: {detail}", measured=out)
                if reason == "contact":
                    return failure(R.CONTACT, f"stopped on contact after {turned:.0f} degrees", measured=out)
                return failure(R.FAULT, f"the arm stopped after {turned:.0f} degrees ({reason}): something held it back", measured=out)
            return self._motion("set_torso", body)
        return self.call("set_torso", args, run)

    def move_base_with_hand(self, distance_m: float = 0.0, turn_deg: float = 0.0, hand: str = "hold",
                            arm: Optional[str] = None, speed_mps: float = 0.05, speed_deg_s: float = 6.0) -> ToolResult:
        args = {"distance_m": distance_m, "turn_deg": turn_deg, "hand": hand, "arm": arm, "speed_mps": speed_mps,
                "speed_deg_s": speed_deg_s}

        def run() -> ToolResult:
            if self.robot.base is None:
                raise NotImplementedError("this robot has no base")
            if hand not in ("hold", "follow"):
                raise ValueError("hand must be hold (the fingertip stays where it is) or follow (it moves with the base)")
            if (distance_m == 0) == (turn_deg == 0):
                raise ValueError("give exactly one of distance_m and turn_deg")
            if hand == "follow" and turn_deg:
                raise ValueError("follow carries the hand along a straight line: use distance_m, or hand=hold to turn")
            if abs(distance_m) > ASSIST_MAX_M or abs(turn_deg) > ASSIST_MAX_DEG:
                return failure(R.LIMIT, f"at most {ASSIST_MAX_M} m or {ASSIST_MAX_DEG:.0f} deg per call; observe and call again")
            if not 0.01 <= speed_mps <= min(ASSIST_MAX_MPS, self.limits.max_speed_mps):
                return failure(R.LIMIT, f"speed_mps must be between 0.01 and {min(ASSIST_MAX_MPS, self.limits.max_speed_mps)}")
            if not 1.0 <= speed_deg_s <= min(ASSIST_MAX_DEG_S, math.degrees(self.limits.max_turn_radps)):
                return failure(R.LIMIT, f"speed_deg_s must be between 1 and {ASSIST_MAX_DEG_S:.0f}")
            man = self._manipulator(arm)
            # A hand that met something on the way is left pressing: the next guarded_move must know (_pressing).
            held = self._pressing.get(man.side)
            free = held[0] if held is not None and held[1] == self.last_body_motion_end else man.tip_world(commanded=True) - man.tip_world()

            def body(tick: Tick) -> ToolResult:
                try:
                    out = drive_with_hand(self.robot, man, tick, distance_m=distance_m, turn_rad=math.radians(turn_deg), mode=hand,
                                          speed_mps=speed_mps, turn_radps=math.radians(speed_deg_s))
                except AssistStopped as e:
                    self._halt_all()
                    code = {"reach": R.UNREACHABLE, "body": R.LIMIT}.get(e.kind, R.FAULT)
                    return failure(code, str(e), "the base stopped and the arm holds where it is; check the image before continuing",
                                   measured={**self._state(), "stopped_by": e.kind,
                                             "tip_world": [round(float(v), 3) for v in man.tip_world()]})
                return success(commanded={"distance_m": distance_m, "turn_deg": turn_deg, "hand": hand},
                               measured={**self._state(), **out})
            res = self._motion("move_base_with_hand", body)
            if float(np.linalg.norm(man.tip_world(commanded=True) - man.tip_world() - free)) > SHORT_STOP_M:
                self._pressing[man.side] = (free, self.last_body_motion_end)
            return res
        return self.call("move_base_with_hand", args, run)
