"""Base and arm motions the steps are built from, each a few tool calls with its own check.
Directions are world unit vectors unless a name says otherwise; a hand is named by its arm, "left" or "right"."""
from __future__ import annotations

import dataclasses
import math
from typing import Any, Dict, Optional, Sequence, Tuple

import numpy as np

from motion import results as R
from motion.results import ToolResult
from steps.runtime import Fail, SkillContext
from steps.world import from_base, in_base

LINK_DROP = "arm control link dropped"   # FAULT reason meaning nothing was touched: safe to repeat the move
MAX_LINE_M = 0.28                         # longest piece of a line, under guarded_move's 0.30 per call (m)
# Max line speed (m/s): faster, the arm's own stall stop cannot fire within a call and a blocked hand keeps pressing.
TRACKED_SPEED_MPS = 0.04
POSTURE_TOL_RAD = 0.15    # joint error above which a posture was not reached (rad)
LIFT_TOL_M = 0.006        # lift this near its target is not moved, just above the lift's own tolerance (m)


def unit(v: Sequence[float]) -> np.ndarray:
    v = np.asarray(v, float)
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        raise ValueError("a direction of no length")
    return v / n


def heading(yaw: float) -> np.ndarray:
    return np.array([math.cos(yaw), math.sin(yaw), 0.0])


def leftward(yaw: float) -> np.ndarray:
    return np.array([-math.sin(yaw), math.cos(yaw), 0.0])


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---- the base ---------------------------------------------------------------------------------------
def stand(ctx: SkillContext, x: float, y: float, yaw: float, tol_m: float = 0.03, tol_deg: float = 3.0,
          near_m: Optional[float] = None, facing: bool = False) -> Dict[str, Any]:
    """Bring the base to (x, y, yaw) within tol_m and tol_deg via approach; both arms must be in."""
    return approach(ctx, x, y, yaw, tol_along_m=tol_m, tol_side_m=tol_m, tol_deg=tol_deg,
                    near_m=NEAR_M if near_m is None else near_m, facing=facing)


def carry(ctx: SkillContext, arm: str, distance_m: float, step_m: float = 0.10, speed_mps: float = 0.05) -> ToolResult:
    """Carry the outstretched hand distance_m with the base, in steps; the last result gets measured.carried_m (m)."""
    x0, y0, yaw0 = ctx.pose()
    went = 0.0
    res = ToolResult(code=R.OK, ok=True, measured={})
    for _ in range(math.ceil(abs(distance_m) / step_m) + 1):   # one extra step to make up any shortfall
        left = float(distance_m) - went
        if abs(left) <= 0.004:
            break
        res = ctx.call("move_base_with_hand", distance_m=math.copysign(min(abs(left), step_m), left), hand="follow", arm=arm,
                       speed_mps=speed_mps)
        x, y, _ = ctx.pose()
        went = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
        if not res.ok:
            break
    return dataclasses.replace(res, measured={**res.measured, "carried_m": round(went, 3)})


# ---- an arm -----------------------------------------------------------------------------------------
def reach(ctx: SkillContext, arm: str, point: Sequence[float], approach: str, close_deg: Optional[float] = None,
          max_error_cm: float = 2.0, keep_config: bool = False, under: Optional[Tuple[float, float]] = None,
          fixed_waist: bool = False) -> Dict[str, Any]:
    """Plan the hand to a world point and go there; fails with no plan or if it ends over max_error_cm off."""
    args = {"x": float(point[0]), "y": float(point[1]), "z": float(point[2]), "arm": arm, "approach": approach}
    if close_deg is not None:
        args["close_deg"] = float(close_deg)
    if keep_config:
        args["keep_config"] = True
    if under is not None:
        args["in_deg"], args["down_deg"] = float(under[0]), float(under[1])
    if fixed_waist:
        args["fixed_waist"] = True
    plan = ctx.call("plan_hand_move", **args)
    if not plan.ok:
        raise Fail("unreachable" if plan.code == R.UNREACHABLE else f"plan_{plan.code.lower()}", "; ".join(plan.reasons)[:300],
                   target_in_base=plan.measured.get("target_in_base"), arm=arm)
    done = ctx.call("execute_plan", plan_id=plan.measured["plan_id"])
    if not done.ok and LINK_DROP in " ".join(done.reasons):   # replan from where the arm stopped
        plan = ctx.must("plan_hand_move", **args)
        done = ctx.call("execute_plan", plan_id=plan.measured["plan_id"])
    if not done.ok:
        raise Fail(f"reach_{done.code.lower()}", "; ".join(done.reasons)[:300], arm=arm,
                   **{k: done.measured[k] for k in ("tip_world", "error_cm") if k in done.measured})
    err = float(done.measured.get("error_cm", 0.0))
    # execute_plan says reached even when furniture holds the arm short.
    if err > max_error_cm:
        raise Fail("reach_off", f"the {arm} hand ended {err:.1f} cm from where it was sent: something holds the arm back", arm=arm,
                   error_cm=err)
    return {"error_cm": err, "tilt_deg": plan.measured.get("tilt_deg"), "roll_deg": plan.measured.get("roll_deg")}


def held_back(res: ToolResult) -> bool:
    """Return whether the arm stopped itself on tracking error: it no longer presses, and likely met something."""
    return res.code == R.FAULT and res.measured.get("reason") == "tracking_error"


def line(ctx: SkillContext, arm: str, delta: Sequence[float], speed: float = TRACKED_SPEED_MPS, force: float = 25.0,
         fixed_waist: bool = False) -> ToolResult:
    """Move the fingertip straight by delta (world, m), in pieces; returns the last result, with moved_m, direction."""
    delta = np.asarray(delta, float)
    dist = float(np.linalg.norm(delta))
    if dist < 0.0015:
        return ToolResult(code=R.OK, ok=True, measured={"reason": "reached", "moved_m": 0.0})
    speed = min(float(speed), TRACKED_SPEED_MPS)
    pieces = max(1, math.ceil(dist / MAX_LINE_M))
    start = np.asarray(ctx.tip(arm), float)

    def go(d: np.ndarray) -> ToolResult:
        return ctx.call("guarded_move", dx=float(d[0]), dy=float(d[1]), dz=float(d[2]), arm=arm, speed_mps=speed,
                        max_force_n=float(force), **({"fixed_waist": True} if fixed_waist else {}))
    res: Optional[ToolResult] = None
    for _ in range(pieces):
        d = delta / pieces
        end = np.asarray(ctx.tip(arm, commanded=True), float) + d   # guarded_move's line runs from the command
        res = go(d)
        if not res.ok and LINK_DROP in " ".join(res.reasons):
            # The arm holds where the link dropped: send only the rest.
            left = end - np.asarray(ctx.tip(arm, commanded=True), float)
            res = go(left) if float(np.linalg.norm(left)) >= 0.0015 else ToolResult(code=R.OK, ok=True, measured={"reason": "reached"})
        if not res.ok:
            break
    assert res is not None
    moved = float(np.linalg.norm(np.asarray(ctx.tip(arm), float) - start))
    return dataclasses.replace(res, measured={**res.measured, "moved_m": round(moved, 3),
                                              "direction": [round(float(v), 4) for v in delta / dist]})


def release_pressure(ctx: SkillContext, arm: str, res: ToolResult, direction: Optional[Sequence[float]] = None) -> bool:
    """Take the command back by short_m along the line so the arm stops pressing; returns whether that worked."""
    short = float(res.measured.get("short_m") or 0.0)
    if short <= 0.0:
        return True
    way = res.measured.get("direction", direction)
    if way is None:
        return False
    return line(ctx, arm, -unit(way) * short, speed=0.03).ok


def unpress(ctx: SkillContext, arm: str, tol_m: float = 0.003) -> float:
    """Take back any lead of the command over the hand, even after a "reached" line; returns the lead it had (m)."""
    gap = np.asarray(ctx.tip(arm, commanded=True), float) - np.asarray(ctx.tip(arm), float)
    was = float(np.linalg.norm(gap))
    for _ in range(6):
        gap = np.asarray(ctx.tip(arm, commanded=True), float) - np.asarray(ctx.tip(arm), float)
        n = float(np.linalg.norm(gap))
        if n < tol_m:
            break
        if not line(ctx, arm, -gap / n * min(n, 0.006), speed=0.03).ok:   # pieces under guarded_move's 8 mm stop
            break
    return was


def must_line(ctx: SkillContext, arm: str, delta: Sequence[float], reason: str, speed: float = TRACKED_SPEED_MPS,
              force: float = 25.0, fixed_waist: bool = False) -> ToolResult:
    """line through free space: anything short of the end releases any press and fails the step with reason."""
    res = line(ctx, arm, delta, speed, force, **({"fixed_waist": True} if fixed_waist else {}))
    if not res.ok:
        why = "; ".join(res.reasons)[:300]
        ev = {k: res.measured[k] for k in ("short_m", "moved_m", "tip_world", "direction") if k in res.measured}
        if res.measured.get("short_m"):
            ev["released"] = release_pressure(ctx, arm, res)
            if ev["released"]:
                why = (res.reasons[0] + ". The command was then taken back to the hand, so it no longer presses")[:300]
        raise Fail(reason, why, arm=arm, code=res.code, **ev)
    return res


def touch(ctx: SkillContext, arm: str, direction: Sequence[float], max_m: float, speed: float = 0.02, force: float = 8.0) -> Optional[np.ndarray]:
    """Go along direction up to max_m until the hand meets something; returns the contact point (world) or None."""
    d = unit(direction)

    def lead() -> float:   # command's lead over the hand along d
        return float((np.asarray(ctx.tip(arm, commanded=True), float) - np.asarray(ctx.tip(arm), float)) @ d)
    before = lead()
    res = line(ctx, arm, d * float(max_m), speed=speed, force=force)
    if res.ok:
        # A contact near the line's end still reads "reached": None is not proof of free space. Undo any press.
        for _ in range(5):
            back = lead() - before
            if back < 0.002:
                break
            # pieces under guarded_move's 8 mm stop, or the unmoving hand reads as stopped short
            line(ctx, arm, -d * min(back, 0.006), speed=0.03)
        return None
    if res.code != R.CONTACT and not held_back(res) and not res.measured.get("short_m"):
        raise Fail(f"touch_{res.code.lower()}", "; ".join(res.reasons)[:300], arm=arm,
                   **{k: res.measured[k] for k in ("moved_m", "tip_world") if k in res.measured})
    if not release_pressure(ctx, arm, res, d):
        raise Fail("release_failed", "the hand met something and still presses on it: the move back was refused", arm=arm,
                   short_m=res.measured.get("short_m"))
    return np.asarray(ctx.tip(arm), float)


def grip(ctx: SkillContext, arm: str, opening: float, force: float = 10.0) -> float:
    """Set a gripper's opening; returns what it then measures (what is between the pads, when it was closed)."""
    res = ctx.must("set_gripper", opening=float(opening), effector=arm, force_n=float(force))
    return float(res.measured["opening"])


def grip_both(ctx: SkillContext, opening: float, force: float = 10.0) -> Dict[str, float]:
    """Both grippers to one opening in one motion; returns what each then measures, by arm."""
    res = ctx.must("set_gripper", opening=float(opening), effector="both", force_n=float(force))
    return {a: float(res.measured[a]["opening"]) for a in ("left", "right")}


def posture(ctx: SkillContext, arm: str, name: str) -> None:
    """Move an arm to a named posture and check it got there: move_to_posture says reached even when held back."""
    ctx.must("move_to_posture", posture=name, arm=arm)
    want = (ctx.profile("postures") or {}).get(name)
    if want is None:
        return
    want = want[arm] if isinstance(want, dict) else want
    off = max(abs(float(a) - float(b)) for a, b in zip(ctx._box.robot.arms[arm].q(), want, strict=False))
    if off > POSTURE_TOL_RAD:
        raise Fail("posture_not_reached", f"the {arm} arm ended {off:.2f} rad from {name}: something holds it, and its command "
                                          "still stands at the posture, so it goes on pressing there", arm=arm, posture=name,
                   off_rad=round(off, 3))


HELD_MIN_M = 0.0018   # closed gripper reading above this holds something (m)
UNASKED_MAX_M = 0.006  # max reading that counts as holding when the commanded opening is unknown (m)


def closed_on(st: Any, least: float = HELD_MIN_M) -> bool:
    """Return whether a gripper (GripState) is closed on something rim-sized: held wider than it was commanded."""
    if not least <= st.opening < 0.02:
        return False
    if st.commanded is None:
        return st.opening < UNASKED_MAX_M
    return st.commanded < st.opening - 0.001


def holding_arm(ctx: SkillContext) -> Optional[str]:
    """Return the arm the task remembers holding the plate if its gripper is still closed on it, else None."""
    hold = ctx.memory.get("plate_hold") or {}
    arm = hold.get("arm")
    return arm if arm in ctx._box.robot.arms and closed_on(ctx.grip_state(arm)) else None


def straighten_waist(ctx: SkillContext, tol_deg: float = 1.0) -> None:
    """Turn the waist back straight (plans leave it turned) once both arms are in and no hand holds anything."""
    torso = getattr(ctx._box.robot, "torso", None)
    if torso is None:
        return
    yaw = float(torso.joints().get("waist_yaw", 0.0))
    if (abs(math.degrees(yaw)) > tol_deg and all(math.hypot(*tip_in_base(ctx, a)[:2]) < 0.45 for a in ctx._box.robot.arms)
            and holding_arm(ctx) is None):
        ctx.must("set_torso", yaw_deg=0.0)


def lift_to(ctx: SkillContext, height_m: float) -> None:
    if abs(ctx.lift() - height_m) > LIFT_TOL_M:
        ctx.must("set_lift", height_m=float(height_m))


def tip_in_base(ctx: SkillContext, arm: str) -> Tuple[float, float, float]:
    tip = ctx.tip(arm)
    ahead, side = in_base(tip, ctx.pose())
    return ahead, side, float(tip[2])


def point_ahead(ctx: SkillContext, ahead: float, side: float, z: float) -> np.ndarray:
    """The world point that lies ahead and to the side (left positive) of the base as it stands, at height z."""
    x, y = from_base(ahead, side, ctx.pose())
    return np.array([x, y, z])


# ---- standing somewhere, as the real base can do it --------------------------------------------------
NOT_TURNING = "the base is not turning"             # base reason: a turn stayed stuck
NOT_IN_TIME = "did not reach the target in time"    # base reason: a turn or move ran out of time
MAX_BEARING_DEG = 35.0    # largest turn toward a near place before driving to it (deg)
NEAR_M = 0.35             # nearer places are shifted to carefully; farther ones use go_to (m)
NUDGE_M = 0.10            # straight move that frees a stuck turn by lining up the casters (m)
DRIVE_ON_M = 0.17         # how far a sticking turn may drift along the last straight move (m)


def approach(ctx: SkillContext, x: float, y: float, yaw: float, tol_along_m: float = 0.03, tol_side_m: float = 0.04,
             tol_deg: float = 3.0, max_back_m: float = 0.30, back_speed_mps: float = 0.08, tries: int = 8,
             near_m: float = NEAR_M, facing: bool = False) -> Dict[str, Any]:
    """Bring the base to (x, y, yaw) by odometry, avoiding big turns near furniture; returns how it ended."""
    h, l = heading(yaw)[:2], leftward(yaw)[:2]
    x0, y0, yaw0 = ctx.pose()
    h0 = heading(yaw0)[:2]
    legs, stuck = 0, 0
    backed = 0.0
    back_last = True          # the last straight move went backward, or it is not known
    need_tan = math.tan(math.radians(MAX_BEARING_DEG))

    def where() -> Tuple[float, float, float]:
        p = ctx.pose()
        d = np.array([p[0] - x, p[1] - y])
        return float(-(d @ h)), float(d @ l), math.degrees(wrap(yaw - p[2]))

    def ended(behind: float, side: float, off: float) -> Dict[str, Any]:
        return {"place_ahead_m": round(behind, 3), "side_m": round(side, 3), "off_deg": round(off, 1), "legs": legs,
                "backed_m": round(backed, 3), "stuck": stuck, "drove": legs > 0, "by": "odometry"}

    def count() -> None:
        """Track the farthest the base has backed, along its starting heading."""
        nonlocal backed
        p = ctx.pose()
        backed = max(backed, -float(np.array([p[0] - x0, p[1] - y0]) @ h0))

    # Nothing senses behind the robot: all backing, plus a turn's possible drift, stays within max_back_m.
    def room(back: float, then_turn: bool) -> bool:
        return backed + back + (DRIVE_ON_M if then_turn else 0.0) <= max_back_m + 1e-6

    def drive(tool: str, **args: Any) -> None:
        """Run one base motion; a stuck turn gets one straight nudge before it fails."""
        nonlocal legs, stuck, back_last
        turns = tool in ("turn", "go_to")
        if turns and back_last and not room(0.0, True):
            raise Fail("no_room_to_line_up", "a turn here may drive on backward, and there is no room left behind the robot",
                       **ended(*where()))
        res = ctx.call(tool, **args)
        legs += 1
        count()
        if res.ok:
            if tool == "move":
                back_last = args["distance_m"] < 0
            elif tool == "go_to":
                back_last = bool(res.audit_only.get("backed_m"))   # forward, unless go_to backed off an overshoot
            return
        said = " ".join(res.reasons)
        stuck_turn = res.code == R.CONTACT and (NOT_TURNING in said and turns or tool == "turn" and NOT_IN_TIME in said)
        if not stuck_turn:
            raise Fail(f"{tool}_{res.code.lower()}", said[:300], tool=tool, code=res.code, **ended(*where()))
        stuck += 1
        if stuck > 1:
            raise Fail("turn_stuck", f"a turn of the base stuck, and stuck again after a straight move of {NUDGE_M:.2f} m: the base is "
                                     "not to be turned at this spot. " + said[:200], **ended(*where()))
        behind = where()[0]
        if behind > NUDGE_M + 0.05:
            step = NUDGE_M
        elif room(NUDGE_M, True):
            step = -NUDGE_M
        else:
            raise Fail("turn_stuck", "a turn of the base stuck and there is no room left to free it by a straight move", **ended(*where()))
        nudge = ctx.call("move", distance_m=step, speed_mps=back_speed_mps if step < 0 else 0.1)
        legs += 1
        count()
        if not nudge.ok:
            raise Fail(f"move_{nudge.code.lower()}", " ".join(nudge.reasons)[:300], **ended(*where()))
        back_last = step < 0

    for _ in range(tries):
        behind, side, off = where()
        if abs(behind) <= tol_along_m and abs(side) <= tol_side_m and abs(off) <= tol_deg:
            return ended(behind, side, off)
        if abs(side) <= tol_side_m:                         # on the line: face along it, then straight in, or out
            if abs(off) > tol_deg:
                drive("turn", angle_deg=off)
            elif behind < 0 and not room(-behind, False):
                raise Fail("no_room_to_line_up", f"the base stands {-behind:.2f} m past the place and may not back that far unseen",
                           **ended(behind, side, off))
            else:
                drive("move", distance_m=behind, speed_mps=0.2 if behind > 0 else back_speed_mps)
            continue
        need = abs(side) / need_tan                         # how far behind the place the leg to it has to begin
        if behind < need - 0.02 and math.hypot(behind, side) < near_m:
            back = need - behind
            if not room(back, True):
                raise Fail("no_room_to_line_up", f"to come to the place without a large turn beside the furniture the base would have to "
                                                 f"back {back:.2f} m, more than it may unseen: bring it to about {need + 0.2:.1f} m "
                                                 "in front of the place, facing it", need_behind_m=round(need, 2), **ended(behind, side, off))
            if abs(off) > tol_deg:                          # backing runs along the final heading: face it first
                drive("turn", angle_deg=off)
                continue
            drive("move", distance_m=-back, speed_mps=back_speed_mps)
            continue
        if facing and behind < 0 and room(-behind, True):   # a place behind: back up to it rather than turn away
            p = ctx.pose()
            away = math.degrees(wrap(math.atan2(p[1] - y, p[0] - x) - p[2]))
            if abs(away) > tol_deg:
                drive("turn", angle_deg=away)
            else:
                drive("move", distance_m=-math.hypot(p[0] - x, p[1] - y), speed_mps=back_speed_mps)
            continue
        drive("go_to", x=float(x), y=float(y), yaw_deg=math.degrees(yaw))
    behind, side, off = where()
    if abs(behind) <= tol_along_m and abs(side) <= tol_side_m and abs(off) <= tol_deg:
        return ended(behind, side, off)
    raise Fail("stance_not_reached", f"after {legs} moves the base still stands {behind:+.2f} m behind, {side:+.2f} m beside and "
                                     f"{off:+.0f} degrees off the place it was to stand at", **ended(behind, side, off))
