"""Plate steps: take the plate from the worktop by its rim, put it into the microwave and take it out again, and lower
it beside the body for a long drive."""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from motion import results as R
from motion.arm_tools import UNDER_IN_DEG
from steps import microwave
from steps import moves as M
from steps import scene as known
from steps.runtime import Fail, Outcome, SkillContext, step
from steps.world import in_base

SCENE = "microwave_worktop"
TAKE, INSERT = "take-plate", "insert-plate"   # config sections the sub-steps read, whichever step runs them
DOWN = (0.0, 0.0, -1.0)


def scene() -> known.Scene:
    return known.load(SCENE)


def _t(ctx: SkillContext, name: str) -> Any:
    return ctx.param(name, skill=TAKE)


def _i(ctx: SkillContext, name: str) -> Any:
    return ctx.param(name, skill=INSERT)


def _side(arm: str) -> float:
    """+1 for the right hand, -1 for the left."""
    return 1.0 if arm == "right" else -1.0


def level(ctx: SkillContext, arm: str) -> np.ndarray:
    """The hand's finger direction seen from above (unit vector)."""
    f = np.asarray(ctx.finger(arm), float)
    return M.unit([f[0], f[1], 0.0])


# ---- where it is ------------------------------------------------------------------------------------
def locate(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None, support_z: Optional[float] = None, again: bool = False) -> np.ndarray:
    """The standing plate's rim centre: the world record while fresh (unless again), else measured from a head image."""
    rec = ctx.world.get("plate")
    if not again and pixels is None and rec is not None and ctx.world.stale(rec) is None:
        return np.asarray(rec.pos, float)
    from perception import measure
    return np.asarray(measure.plate(ctx, pixels, support_z), float)


def _measure_again(ctx: SkillContext) -> Tuple[np.ndarray, Any]:
    """Measure the plate again from where the base stands, else keep the record; returns (centre, True or why not)."""
    try:
        return locate(ctx, again=True), True
    except Fail as e:
        return locate(ctx), e.reason


def _believed(ctx: SkillContext) -> np.ndarray:
    """The plate as measured from the stand, used once the arm is over it and it can no longer be measured again."""
    rec = ctx.world.get("plate")
    if rec is None or ctx.world.stale(rec, drove_m=0.6, turned_deg=4.0) is not None:
        raise Fail("plate_unknown", "where the plate stands is not known from where the robot stands now")
    return np.asarray(rec.pos, float)


def _mw_rough(ctx: SkillContext) -> Tuple[float, float, float]:
    """The microwave's last measured pose, however far the base has moved since: good enough for driving."""
    if ctx.world.get("microwave") is None:
        return microwave.locate(ctx)
    return microwave.pose(ctx, drove_m=1e9, turned_deg=1e9)


def _gap(ctx: SkillContext, at: Sequence[float], centre: np.ndarray, along: np.ndarray, cavity: bool = False) -> float:
    """How far short of the rim (m, along the fingers) the fingertips come down, kept behind the worktop's or oven
    floor's front edge; fails when the plate stands too near that edge."""
    sc = scene()
    edge, margin = ((sc.microwave.opening_x, _i(ctx, "cavity_edge_margin_m")) if cavity
                    else (sc.microwave.worktop_front_x, _t(ctx, "edge_margin_m")))
    what, onto = ("the oven floor's front edge", "the oven's floor") if cavity else ("the worktop's front edge", "the worktop")
    c = known.to_object(at, centre)
    way = float(known.to_object(at, np.asarray(centre, float) + along)[0] - c[0])   # into the worktop per meter along the fingers
    gap = min(_t(ctx, "short_of_rim_m"), (c[0] - edge - margin) / way - sc.plate_radius)
    if gap < _t(ctx, "short_of_rim_min_m"):
        need = margin + (sc.plate_radius + _t(ctx, "short_of_rim_min_m")) * way
        raise Fail("plate_near_edge", f"the plate's centre stands {c[0] - edge:.2f} m behind {what}: too near it "
                   f"for the hand, which comes down in front of the plate with its fingers {UNDER_IN_DEG:.0f} degrees in, to come down "
                   f"on {onto}. It has to stand {need:.2f} m or more behind the edge",
                   behind_edge_m=float(c[0] - edge), need_m=need)
    return gap


def _base_in(ctx: SkillContext, at: Sequence[float]) -> Tuple[np.ndarray, float]:
    """The base's position in the microwave's frame and its heading relative to the microwave's (rad)."""
    p = ctx.pose()
    return known.to_object(at, [p[0], p[1], 0.0]), M.wrap(p[2] - at[2])


def holding(ctx: SkillContext, arm: str) -> float:
    """The closed gripper's opening on the rim (m); fails when it is below lost_below_m (the plate is gone)."""
    got = ctx.opening(arm)
    if got < _t(ctx, "lost_below_m"):
        ctx.memory.pop("plate_hold", None)
        raise Fail("plate_lost", "the closed gripper measures nothing: the plate is no longer in the hand", closed_to_m=got)
    return got


def _closed_on(ctx: SkillContext, arm: str) -> bool:
    """Whether the gripper is shut on something about a rim's width, whatever the task remembers."""
    return M.closed_on(ctx.grip_state(arm), _t(ctx, "lost_below_m"))


def in_hand(ctx: SkillContext, arm: str) -> bool:
    return ctx.memory.get("plate_hold") is not None and _closed_on(ctx, arm)


def centre_held(ctx: SkillContext, arm: str) -> np.ndarray:
    """The held plate's centre, offset from the fingertip by the stored hold (memory "plate_hold")."""
    hold = ctx.memory["plate_hold"]
    lv = level(ctx, arm)
    return np.asarray(ctx.tip(arm), float) + lv * hold["centre_ahead_m"] + np.array([-lv[1], lv[0], 0.0]) * hold.get("centre_side_m", 0.0)


# ---- taking it from a worktop -----------------------------------------------------------------------
@step
def stand_for_plate(ctx: SkillContext, arm: str, pixels: Optional[Dict[str, Any]] = None) -> Outcome:
    """Stand facing the worktop with the plate a little to the hand's side, then measure the plate again from there."""
    sc = scene()
    mw = sc.microwave
    at = _mw_rough(ctx)
    plate = locate(ctx, pixels)
    c = known.to_object(at, plate)
    behind = float(c[0] - mw.worktop_front_x)
    if behind > _t(ctx, "plate_in_max_m"):
        raise Fail("plate_out_of_reach", "the plate does not stand on the worktop where a hand reaches it from in front",
                   behind_edge_m=behind)
    a = at[2] + _side(arm) * math.radians(UNDER_IN_DEG)     # the fingers' heading from the stand
    _gap(ctx, at, plate, np.array([math.cos(a), math.sin(a), 0.0]))     # fail on a plate too near the edge before the base moves
    spot = known.to_world(at, [mw.worktop_front_x - _t(ctx, "stand_edge_ahead_m"), c[1] + _side(arm) * _t(ctx, "stand_side_m"), 0.0])
    for other in ("left", "right"):  # go_to is refused while a hand is out
        if math.hypot(*M.tip_in_base(ctx, other)[:2]) > _i(ctx, "carry_radius_m"):
            M.posture(ctx, other, "rest")
    M.straighten_waist(ctx)
    moved = M.stand(ctx, float(spot[0]), float(spot[1]), at[2], tol_m=_t(ctx, "stand_tol_m"), tol_deg=_t(ctx, "stand_tol_deg"),
                    near_m=microwave.turn_room(ctx, at, spot), facing=True)   # back up rather than turn the base's back to the worktop
    now, remeasured = _measure_again(ctx)
    ahead, side = in_base(now, ctx.pose())
    if abs(-_side(arm) * side - _t(ctx, "stand_side_m")) > 2 * _t(ctx, "stand_tol_m"):
        raise Fail("stance_off", "the base did not end where the plate is taken from", plate_ahead_m=ahead, plate_side_m=side)
    return Outcome.success(drove=moved["drove"], plate_ahead_m=ahead, plate_side_m=side, behind_edge_m=behind,
                           remeasured=remeasured, plate_moved_m=round(float(np.linalg.norm((now - plate)[:2])), 3))


@step
def reach_over(ctx: SkillContext, arm: str) -> Outcome:
    """Bring the open hand over the worktop, short of the plate's rim: the arm swings out in front of the worktop's
    edge, where its arc meets nothing, and the base carries the hand the rest of the way."""
    sc = scene()
    centre = _believed(ctx)
    at = _mw_rough(ctx)
    a = ctx.pose()[2] + _side(arm) * math.radians(UNDER_IN_DEG)
    way = np.array([math.cos(a), math.sin(a), 0.0])
    start = centre - way * (sc.plate_radius + _gap(ctx, at, centre, way))
    ahead, side = in_base(start, ctx.pose())
    M.lift_to(ctx, sc.worktop_z - _t(ctx, "lift_below_top_m"))
    M.grip(ctx, arm, _t(ctx, "open_m"))
    got = M.reach(ctx, arm, M.point_ahead(ctx, _t(ctx, "reach_ahead_m"), side, sc.worktop_z + _t(ctx, "reach_above_top_m")), "under")
    edge = in_base(known.to_world(_mw_rough(ctx), [sc.microwave.worktop_front_x, 0.0, 0.0]), ctx.pose())[0]
    drive = left = max(0.0, min(ahead - _t(ctx, "reach_ahead_m"), edge - _t(ctx, "edge_min_ahead_m")))
    while left > 0.004:
        d = min(left, 0.15)
        _move(ctx, d, 0.05)
        left -= d
    # Measure again after the drive, so the hand's place and the plate's come from the same base pose.
    again, moved = True, 0.0
    if drive > 0.004:
        was = centre
        centre, again = _measure_again(ctx)
        moved = float(np.linalg.norm((centre - was)[:2]))
    # The hand covers what the base did not, including any sideways offset.
    along = level(ctx, arm)
    off = centre - along * (sc.plate_radius + _gap(ctx, at, centre, along)) - np.asarray(ctx.tip(arm, commanded=True), float)
    off[2] = 0.0
    if np.linalg.norm(off) > 0.005:
        M.must_line(ctx, arm, off, "reach_blocked", speed=0.03)
    return Outcome.success(drove_m=drive, hand_moved_m=float(np.linalg.norm(off)), remeasured=again, plate_moved_m=round(moved, 3), **got)


@step
def find_surface(ctx: SkillContext, arm: str, surface_z: float) -> Outcome:
    """Lower the open hand by touch until its lower finger lies on the surface; fails if the touch is not confirmed or
    is not at the surface's known height."""
    M.lift_to(ctx, ctx.lift() - _t(ctx, "lower_m"))
    tip = None
    # A second touch confirms the first: a hand lagging its command can read as stopped above the surface.
    for _ in range(2):
        met = M.touch(ctx, arm, DOWN, _t(ctx, "touch_max_m"), speed=0.02, force=5.0)
        if met is None:
            continue
        again = M.touch(ctx, arm, DOWN, _t(ctx, "confirm_m"), speed=0.02, force=5.0)
        if again is not None and float(met[2] - again[2]) <= _t(ctx, "confirm_tol_m"):
            tip = again
            break

    def behind_edge() -> float:
        """How far behind the worktop's front edge the fingertip is (m, negative in front of it)."""
        return float(known.to_object(_mw_rough(ctx), ctx.tip(arm))[0] - scene().microwave.worktop_front_x)
    if tip is None:
        raise Fail("no_surface", "the hand went down twice and met nothing that a second touch found at once", tip_z=float(ctx.tip(arm)[2]),
                   tip_behind_edge_m=behind_edge())
    above = float(tip[2] - surface_z)
    if abs(above - _t(ctx, "finger_below_tip_m")) > _t(ctx, "surface_tol_m"):
        M.line(ctx, arm, [0.0, 0.0, _t(ctx, "touch_max_m")], speed=0.03)
        raise Fail("surface_off", "the hand came down on something that is not the surface the plate stands on", tip_above_surface_m=above,
                   tip_behind_edge_m=behind_edge())
    return Outcome.success(tip_above_surface_m=above)


@step
def grasp_rim(ctx: SkillContext, arm: str) -> Outcome:
    """Slide the lower finger under the rim, tip the hand down, close fully and lift a little to check the plate comes
    along, retrying further in; fails if the gripper stops wider than a rim or never comes up with the plate."""
    sc = scene()
    centre = _believed(ctx)
    tried = []

    def inside(along: np.ndarray) -> float:
        """How far the fingertip is past the plate's measured rim (m)."""
        return float((np.asarray(ctx.tip(arm), float) - centre)[:2] @ along[:2]) + sc.plate_radius

    for n in range(int(_t(ctx, "tries"))):
        along = level(ctx, arm)
        want = _t(ctx, "under_rim_m") + n * _t(ctx, "retry_more_m")
        now = inside(along)
        ended, sent = None, []
        # Top up the slide before closing: a dragging finger stops short, and closing there takes only the rim's edge.
        while want - now > (0.002 if not sent else _t(ctx, "slide_short_m")) and len(sent) <= _t(ctx, "slide_top_ups"):
            sent.append(round(want - now, 4))
            res = M.line(ctx, arm, along * (want - now), speed=_t(ctx, "slide_speed_mps"), force=8.0)
            ended = res.measured.get("reason") or res.code
            if res.code == R.CONTACT:        # as far in as it goes: the plate is against something
                M.release_pressure(ctx, arm, res, along)
                break
            if not res.ok:
                raise Fail("slide_blocked", "; ".join(res.reasons)[:300], code=res.code, tries=tried)
            was, now = now, inside(along)
            if now - was < 0.002:            # held where it is: sending it on would only press
                break
        now = inside(along)
        # Tip the hand down before closing: closed at the approach slope, the pads tip the plate and the bread slides.
        tipped = 0.0
        if _t(ctx, "close_tip_deg") >= 1.0:
            res = ctx.call("tilt_hand", angle_deg=-float(_t(ctx, "close_tip_deg")), arm=arm, speed_deg_s=float(_t(ctx, "level_speed_deg_s")))
            tipped = -float(res.measured.get("turned_deg") or 0.0)
        closed = M.grip(ctx, arm, 0.0, force=_t(ctx, "close_force_n"))
        tried.append({"in_m": round(now, 3), "closed_to_m": round(closed, 4), "slide": ended, "sent_m": sent, "tipped_deg": round(tipped, 1)})
        if closed >= _t(ctx, "held_max_m"):
            raise Fail("closed_too_wide", f"the gripper stopped {closed * 1000:.0f} mm open where the rim should be: its upper "
                       "finger came down on something that lies on the plate, not on the rim", tries=tried)
        if closed >= _t(ctx, "held_min_m"):
            M.lift_to(ctx, ctx.lift() + _t(ctx, "check_rise_m"))
            if ctx.opening(arm) >= _t(ctx, "held_min_m"):
                # Later steps go by this hold record; the plate is no longer on the worktop.
                ctx.memory["plate_hold"] = {"arm": arm, "closed_to_m": round(ctx.opening(arm), 4),
                                            "centre_ahead_m": sc.plate_radius - _t(ctx, "rim_in_m"),
                                            "tipped_before_close_deg": round(tipped, 1)}
                ctx.world.forget("plate")
                return Outcome.success(closed_to_m=ctx.opening(arm), tries=len(tried), in_m=tried[-1]["in_m"], tip_z=float(ctx.tip(arm)[2]),
                                       tipped_before_close_deg=round(tipped, 1))
            tried[-1]["stayed_behind"] = True
            M.lift_to(ctx, ctx.lift() - _t(ctx, "check_rise_m"))
        M.grip(ctx, arm, _t(ctx, "open_m"))
        if tipped >= 1.0:     # back to the slide's slope for the next try
            ctx.must("tilt_hand", angle_deg=tipped, arm=arm, speed_deg_s=float(_t(ctx, "level_speed_deg_s")))
    raise Fail("plate_not_taken", f"the gripper closed {len(tried)} times where the rim should be and never came up with it", tries=tried)


@step
def draw_in(ctx: SkillContext, arm: str) -> Outcome:
    """Raise the plate to carry height and draw the hand back within carry_radius_m of the turning centre, so the base
    may drive."""
    took = M.tip_in_base(ctx, arm)
    top = float(ctx.profile("lift.soft_limit_m", [0.0, 0.84])[1]) - 0.01
    M.lift_to(ctx, min(top, ctx.lift() + _t(ctx, "carry_tip_z_m") - took[2]))
    _to_carry(ctx, arm, "draw_in_blocked")
    closed = holding(ctx, arm)
    now = M.tip_in_base(ctx, arm)
    ctx.memory["plate_hold"].update({"closed_to_m": round(closed, 4), "finger_pitch_deg": ctx.hand(arm)["finger_pitch_deg"]})
    return Outcome.success(closed_to_m=closed, tip_in_base=list(now), tip_from_centre_m=math.hypot(now[0], now[1]),
                           finger_pitch_deg=ctx.hand(arm)["finger_pitch_deg"])


@step
def tip_plate(ctx: SkillContext, arm: str) -> Outcome:
    """Tip the hand down by level_first_deg without looking, so a freshly taken plate stops hanging far side up."""
    hold = ctx.memory.get("plate_hold") or {}
    if hold.get("arm") != arm:
        return Outcome.success(tipped=False, why="no plate was taken with this hand")
    first = float(_t(ctx, "level_first_deg")) - float(hold.get("tipped_before_close_deg", 0.0))
    if first < 1.0:     # tilt_hand takes 1 degree or more
        return Outcome.success(tipped=True, finger_pitch_deg=ctx.hand(arm)["finger_pitch_deg"])
    top = float(ctx.profile("lift.soft_limit_m", [0.0, 0.84])[1]) - 0.01
    if top - ctx.lift() > 0.005:   # rise first: tipping the hand down takes the plate down toward the worktop
        M.lift_to(ctx, min(top, ctx.lift() + _t(ctx, "level_clear_m")))
    try:
        ctx.must("tilt_hand", angle_deg=-first, arm=arm, speed_deg_s=float(_t(ctx, "level_speed_deg_s")))
    except Fail as e:
        return Outcome.success(tipped=False, why=f"the hand could not be tipped here: {e.why[:200]}")
    return Outcome.success(tipped=True, finger_pitch_deg=ctx.hand(arm)["finger_pitch_deg"])


@step
def level_plate(ctx: SkillContext, arm: str) -> Outcome:
    """Level the held plate by tipping the hand by the tilt the head camera measures, re-measuring each time; falls back
    to a fixed finger pitch (_by_pitch) when the plate is not seen or does not come level."""
    from perception import measure
    hold = ctx.memory.get("plate_hold") or {}
    if hold.get("arm") != arm:
        return Outcome.success(levelled=False, why="no plate was taken with this hand, so nothing was levelled")
    seen = []
    for _ in range(int(_t(ctx, "level_tries"))):
        try:
            fit, _, frame_id = measure.held_plate(ctx, arm, centre_held(ctx, arm), float(hold["centre_ahead_m"]))
        except Fail as e:
            return _by_pitch(ctx, arm, f"the plate in the hand was not seen ({e.reason}): {e.why[:200]}", seen)
        tilt, roll = math.degrees(float(fit.p[2])), float(fit.p[3])
        seen.append(round(tilt, 1))
        if abs(tilt) <= _t(ctx, "level_tol_deg") and abs(roll) <= _t(ctx, "level_tol_deg"):
            hold["tilt_deg"], hold["roll_deg"], hold["seen_frame"] = round(tilt, 1), round(roll, 1), frame_id
            return Outcome.success(levelled=True, tilt_deg=round(tilt, 1), roll_deg=round(roll, 1),
                                   tried_deg=seen, frame_id=frame_id)
        most = float(_t(ctx, "level_max_tilt_deg"))
        try:
            if abs(tilt) > _t(ctx, "level_tol_deg"):     # far side up: tip the hand down by that much
                ctx.must("tilt_hand", angle_deg=float(max(-most, min(most, -tilt))), arm=arm, speed_deg_s=float(_t(ctx, "level_speed_deg_s")))
            else:                                        # standing level, but rolled about the fingers
                ctx.must("twist_hand", angle_deg=float(max(-most, min(most, roll))), arm=arm,
                         speed_deg_s=float(_t(ctx, "level_speed_deg_s")))
        except Fail as e:
            return Outcome.success(levelled=False, tilt_deg=round(tilt, 1), roll_deg=round(roll, 1), tried_deg=seen, why=e.why[:200])
    return _by_pitch(ctx, arm, f"the plate was seen {len(seen)} times and still hangs {seen[-1]:.0f} degrees over level", seen)


def _by_pitch(ctx: SkillContext, arm: str, why: str, seen: List[float]) -> Outcome:
    """Set the fingers to level_pitch_deg without looking, where a rim-held plate mostly stands level."""
    want = float(_t(ctx, "level_pitch_deg"))
    turn = want - float(ctx.hand(arm)["finger_pitch_deg"])
    if abs(turn) >= 1.0:     # tilt_hand takes 1 degree or more
        most = float(_t(ctx, "level_max_tilt_deg"))
        try:
            ctx.must("tilt_hand", angle_deg=float(max(-most, min(most, turn))), arm=arm, speed_deg_s=float(_t(ctx, "level_speed_deg_s")))
        except Fail as e:
            return Outcome.success(levelled=False, tried_deg=seen, why=f"{why}; nor could the fingers be set to {want:.0f} degrees: {e.why[:150]}")
    return Outcome.success(levelled=False, by_pitch=True, tried_deg=seen, finger_pitch_deg=round(float(ctx.hand(arm)["finger_pitch_deg"]), 1),
                           why=f"{why}; the fingers were set to {want:.0f} degrees instead, where a plate held by its rim mostly "
                               "stands level (not measured)")


@step
def set_down(ctx: SkillContext, arm: str, surface_z: float, back_m: float, rise_m: float = 0.0) -> Outcome:
    """Set the held plate down on a level surface by lift and touch, open the gripper and back the hand out along its
    fingers; a plate resting above the surface's known height is not let go."""
    holding(ctx, arm)
    drop = float(ctx.tip(arm)[2]) - surface_z - _t(ctx, "set_above_m")
    if drop > 0.005:
        M.lift_to(ctx, ctx.lift() - drop)
    tip = M.touch(ctx, arm, DOWN, _t(ctx, "set_touch_max_m"), speed=0.02, force=5.0)
    if tip is None:   # touch once more: a surface met in a touch's last millimeters reads as reached, not as contact
        tip = M.touch(ctx, arm, DOWN, _t(ctx, "confirm_m"), speed=0.02, force=5.0)
    if tip is None:
        raise Fail("no_surface", "the plate went down and met nothing, nor did a second touch", tip_above_surface_m=float(ctx.tip(arm)[2]) - surface_z)
    above = float(tip[2] - surface_z)
    if above - _t(ctx, "held_tip_above_m") > _t(ctx, "surface_tol_m"):
        raise Fail("surface_off", "the plate came to rest above the surface it was to stand on, on something else", tip_above_surface_m=above)
    opened = M.grip(ctx, arm, _t(ctx, "open_m"))
    ctx.memory.pop("plate_hold", None)
    res = M.line(ctx, arm, -level(ctx, arm) * back_m, speed=0.03)
    if not res.ok and res.code != R.CONTACT:
        raise Fail("back_out_blocked", "; ".join(res.reasons)[:300], code=res.code, let_go=True)
    if rise_m:
        M.lift_to(ctx, ctx.lift() + rise_m)
    return Outcome.success(tip_above_surface_m=above, opened_to_m=opened)


def _back_from_worktop(ctx: SkillContext, arm: str) -> None:
    """Back the base off until the worktop's edge is as far ahead as when the arm swung out, then rest the arm: only
    from there is its arc down clear."""
    edge = in_base(known.to_world(_mw_rough(ctx), [scene().microwave.worktop_front_x, 0.0, 0.0]), ctx.pose())[0]
    if edge < _t(ctx, "stand_edge_ahead_m") - 0.02:
        ctx.must("move", distance_m=edge - _t(ctx, "stand_edge_ahead_m"), speed_mps=0.05)
    M.grip(ctx, arm, 0.0)
    M.posture(ctx, arm, "rest")


def _leave_worktop(ctx: SkillContext, arm: str, failed: Outcome) -> Outcome:
    """Clean up after a failed take: set down what the hand holds, withdraw it, rest the arm, and report the original
    failure with how things were left."""
    ctx.finishing()   # a timeout now does not cut the cleanup short
    left = {"plate": "on_worktop", "arm": "rest"}
    try:
        sc = scene()
        over = ctx.world.get("microwave") is not None and known.to_object(_mw_rough(ctx), ctx.tip(arm))[0] > sc.microwave.worktop_front_x - 0.03
        if over:
            down = None
            if _t(ctx, "lost_below_m") <= ctx.opening(arm) < 0.5 * _t(ctx, "open_m"):     # closed on the rim
                down = set_down(ctx, arm, sc.worktop_z, _t(ctx, "set_back_m"), _t(ctx, "set_rise_m"))
            if not down:
                M.grip(ctx, arm, _t(ctx, "open_m"))
                M.line(ctx, arm, -level(ctx, arm) * _t(ctx, "set_back_m"), speed=0.03)
                if ctx.lift() < sc.worktop_z - _t(ctx, "lift_below_top_m"):       # back up to the swing-out height
                    M.lift_to(ctx, sc.worktop_z - _t(ctx, "lift_below_top_m"))
        _back_from_worktop(ctx, arm)
    except Fail as e:
        left = {"plate": "unknown", "arm": "out", "leaving_failed": e.reason}
    ctx.memory.pop("plate_hold", None)
    return Outcome.fail(failed.reason, failed.why, **{**failed.evidence, **left})


def take_plate(ctx: SkillContext, arm: str = "right", pixels: Optional[Dict[str, Any]] = None) -> Outcome:
    """Take the plate from the worktop by its rim with one hand and hold it level in front of the body, ready to carry.
    pixels: a rough head-image point of the plate, {"centre": [u, v]}, where the image search does not find it."""
    busy = _hand_not_free(ctx, arm)
    if busy is not None:
        return busy
    out = stand_for_plate(ctx, arm, pixels)
    if not out:
        return Outcome.fail(out.reason, out.why, **{**out.evidence, "plate": "on_worktop", "arm": "rest"})
    got = {}
    for part in (lambda: reach_over(ctx, arm), lambda: find_surface(ctx, arm, scene().worktop_z), lambda: grasp_rim(ctx, arm),
                 lambda: tip_plate(ctx, arm), lambda: draw_in(ctx, arm), lambda: level_plate(ctx, arm)):
        out = part()
        if not out:
            return _leave_worktop(ctx, arm, out)
        got.update(out.evidence)
    # tilt_deg and roll_deg come from level_plate only: reach_over's are the hand's.
    return Outcome.success(plate="in_hand", **{k: got[k] for k in ("closed_to_m", "tip_in_base", "tip_from_centre_m", "tipped", "levelled",
                                                                    "by_pitch", "tried_deg", "why") if k in got},
                           **{k: out.evidence[k] for k in ("tilt_deg", "roll_deg") if k in out.evidence})


def _hand_not_free(ctx: SkillContext, arm: str) -> Optional[Outcome]:
    """None when the hand is free, else the answer: done if it still holds the plate, refused if it holds something
    else (taking the plate opens the gripper first)."""
    if not _closed_on(ctx, arm):
        return None
    opening = round(float(ctx.opening(arm)), 4)
    if (ctx.memory.get("plate_hold") or {}).get("arm") == arm:
        return Outcome.success(plate="in_hand", already=True, closed_to_m=opening, tip_in_base=list(M.tip_in_base(ctx, arm)),
                               why="the plate taken before is still in this hand: nothing was done")
    return Outcome.fail("hand_not_empty", f"the {arm} gripper is already closed on something {opening * 1000:.1f} mm wide, and "
                        f"taking the plate would open it first: nothing was done. Look at the {arm}_wrist camera; if the hand "
                        "holds nothing, have the gripper opened and run the step again", opening_m=opening)


# ---- carried low, for a long drive ------------------------------------------------------------------
@step
def carry_low(ctx: SkillContext, arm: str) -> Outcome:
    """Bring the held plate down beside the body: back at carry height, then straight down as far as the arm reaches,
    remembering the carry pose (memory "plate_low") for carry_up."""
    if ctx.memory.get("plate_low") is not None:
        return Outcome.success(already=True, tip_in_base=list(M.tip_in_base(ctx, arm)))
    holding(ctx, arm)
    ahead, side, z = M.tip_in_base(ctx, arm)
    ctx.memory["plate_low"] = {"arm": arm, "ahead_m": ahead, "side_m": side, "above_lift_m": z - ctx.lift()}
    goal = M.point_ahead(ctx, _t(ctx, "low_ahead_m"), -_side(arm) * _t(ctx, "low_side_m"), z)
    M.must_line(ctx, arm, goal - np.asarray(ctx.tip(arm), float), "lower_blocked")
    # Down until the arm runs out of reach; any other stop fails.
    res = M.line(ctx, arm, [0.0, 0.0, ctx.lift() - _t(ctx, "low_below_lift_m") - float(ctx.tip(arm)[2])])
    if not res.ok and (res.code != R.UNREACHABLE or res.measured.get("short_m")):
        M.release_pressure(ctx, arm, res)
        raise Fail("lower_blocked", "; ".join(res.reasons)[:300], code=res.code, moved_m=res.measured.get("moved_m"))
    holding(ctx, arm)
    return Outcome.success(tip_in_base=list(M.tip_in_base(ctx, arm)), dropped_m=z - float(ctx.tip(arm)[2]))


@step
def carry_up(ctx: SkillContext, arm: str) -> Outcome:
    """Bring a plate that carry_low lowered back to the carry pose: straight up beside the body, then forward."""
    low = ctx.memory.get("plate_low")
    if low is None or low["arm"] != arm:
        return Outcome.success(raised=False, tip_in_base=list(M.tip_in_base(ctx, arm)))
    holding(ctx, arm)
    M.must_line(ctx, arm, [0.0, 0.0, ctx.lift() + low["above_lift_m"] - float(ctx.tip(arm)[2])], "raise_blocked")
    goal = M.point_ahead(ctx, low["ahead_m"], low["side_m"], float(ctx.tip(arm)[2]))
    M.must_line(ctx, arm, goal - np.asarray(ctx.tip(arm), float), "raise_blocked")
    holding(ctx, arm)
    ctx.memory.pop("plate_low")
    return Outcome.success(raised=True, tip_in_base=list(M.tip_in_base(ctx, arm)))


def lower_plate(ctx: SkillContext, arm: str = "right") -> Outcome:
    """Lower the held plate beside the body for a long drive; on failure, bring it back to the carry pose."""
    if not in_hand(ctx, arm):
        return Outcome.fail("plate_not_held", "no plate taken with this hand is in it", plate="unknown",
                            opening_m=round(float(ctx.opening(arm)), 4))
    out = carry_low(ctx, arm)
    if not out:
        back = carry_up(ctx, arm)
        return Outcome.fail(out.reason, out.why, **{**out.evidence, "plate": "in_hand" if in_hand(ctx, arm) else "lost",
                                                    "arm": "carry" if back else "out"})
    return Outcome.success(plate="in_hand", **out.evidence)


def straighten_waist(ctx: SkillContext, arm: str = "right") -> Outcome:
    """Turn the waist back to straight ahead while the arm holds the hand's place and direction (set_torso hold_hand),
    so the plate is not carried round with the body."""
    before = math.degrees(float(ctx._box.robot.torso.joints().get("waist_yaw", 0.0)))
    if abs(before) <= 1.0:
        return Outcome.success(already=True, waist_deg=round(before, 1))
    res = ctx.call("set_torso", yaw_deg=0.0, hold_hand=arm)
    ev = {"waist_deg_before": round(before, 1), **{k: res.measured[k] for k in ("waist_deg", "tip_moved_m", "finger_turned_deg") if k in res.measured},
          "tip_in_base": list(M.tip_in_base(ctx, arm))}
    if not res.ok:
        return Outcome.fail("waist_blocked", "; ".join(res.reasons)[:300], code=res.code, **ev)
    return Outcome.success(**ev)


# ---- carrying it, and into the microwave ------------------------------------------------------------
def _to_carry(ctx: SkillContext, arm: str, reason: str) -> None:
    """Draw the held plate straight back to carry_ahead_m, then sideways toward the body's middle until it is within
    carry_radius_m of the turning centre; back first, to clear the worktop and microwave before moving sideways."""
    ahead, side, _ = M.tip_in_base(ctx, arm)
    back = ahead - _t(ctx, "carry_ahead_m")
    if back > 0.005:
        M.must_line(ctx, arm, -M.heading(ctx.pose()[2]) * back, reason, speed=_i(ctx, "in_speed_mps"))
        ahead, side, _ = M.tip_in_base(ctx, arm)
    r = _i(ctx, "carry_radius_m") - 0.03   # margin: the real arm ends a straight line a few millimeters short
    over = abs(side) - math.sqrt(max(0.0, r * r - ahead * ahead))
    if over > 0.005:
        M.must_line(ctx, arm, M.leftward(ctx.pose()[2]) * -math.copysign(over, side), reason, speed=_i(ctx, "in_speed_mps"))


def _draw_back(ctx: SkillContext, arm: str, reason: str) -> None:
    """Bring the held plate in with _to_carry unless it is already within reach of the turning centre."""
    ahead, side, _ = M.tip_in_base(ctx, arm)
    if math.hypot(ahead, side) > _i(ctx, "carry_radius_m") - 0.02:
        _to_carry(ctx, arm, reason)


def _move(ctx: SkillContext, distance_m: float, speed_mps: float, run: Optional[Any] = None) -> None:
    """Drive the base straight by distance_m, driving the rest once more if it stopped short on CONTACT. run: the
    drive call (tool, **args), ctx.must by default."""
    run = run or (lambda tool, **kw: ctx.must(tool, **kw))
    x0, y0, yaw0 = ctx.pose()
    to = np.array([x0 + distance_m * math.cos(yaw0), y0 + distance_m * math.sin(yaw0)])
    try:
        run("move", distance_m=float(distance_m), speed_mps=float(speed_mps))
    except Fail as e:
        if e.reason != "move_contact":
            raise
        x, y, yaw = ctx.pose()
        rest = float((to - np.array([x, y])) @ np.array([math.cos(yaw), math.sin(yaw)]))
        if abs(rest) > 0.01 and rest * distance_m > 0:
            run("move", distance_m=rest, speed_mps=float(speed_mps))


def _drive_free(ctx: SkillContext, tool: str, **args: Any) -> None:
    """One base move or turn with both hands empty, remembering the leg's direction (memory "go_before")."""
    ctx.must(tool, **args)
    d = float(args.get("distance_m", 0.0))
    ctx.memory["go_before"] = "back" if tool == "move" and d < 0 else ("fwd" if tool == "move" else "turn")


def _drive(ctx: SkillContext, arm: str, tool: str, **args: Any) -> None:
    """One base move or turn with the plate in the hand, after checking the grip, the carry radius and the carry
    height."""
    holding(ctx, arm)
    ahead, side, z = M.tip_in_base(ctx, arm)
    floor = scene().microwave.floor_z
    if math.hypot(ahead, side) > _i(ctx, "carry_radius_m") or not floor + _i(ctx, "tip_above_floor_min_m") - 0.005 <= z <= floor + _i(ctx, "tip_above_floor_max_m"):
        raise Fail("hand_not_in", "the hand with the plate is not where the base may drive with it", tip_in_base=[ahead, side, z])
    ctx.must(tool, **args)
    holding(ctx, arm)


def _go(ctx: SkillContext, at: Sequence[float], x: float, y: float) -> Dict[str, float]:
    """Drive the empty-handed base to (x, y) in the microwave's frame, facing it, via a turning line out front; returns
    the straight and sideways distances driven (m)."""
    sc, mw = scene(), scene().microwave
    face_x = mw.worktop_front_x + sc.measured["worktop_overhang"]
    x0, x1, hy = (float(v) for v in ctx.profile("geometry.base_box_m", [-0.265, 0.265, 0.242]))
    corners = np.array([[x0, -hy], [x0, hy], [x1, -hy], [x1, hy]])
    b0, off0 = _base_in(ctx, at)
    speed, side_speed = _i(ctx, "back_speed_mps"), _i(ctx, "side_speed_mps")
    did: Dict[str, float] = {"straight_m": 0.0, "sideways_m": 0.0}

    attempt = int(ctx.memory.get("go_legs", 0))
    ctx.memory["go_legs"] = attempt + 1

    def face_room(bx: float, by: float, o: float) -> float:
        """How far the base's box is from the cabinet face under the worktop (m)."""
        co, si = math.cos(o), math.sin(o)
        cx = bx + corners[:, 0] * co - corners[:, 1] * si
        return face_x - float(cx.max())

    keep_f = min(_i(ctx, "go_face_keep_m"), face_room(b0[0], b0[1], off0))

    def fwd(d: float) -> float:
        """How much of forward leg d may be driven before the base comes within keep_f of the cabinet face."""
        b, off = _base_in(ctx, at)
        n = max(1, int(abs(d) / 0.01))
        for i in range(1, n + 1):
            f = d * i / n
            if face_room(b[0] + f * math.cos(off), b[1] + f * math.sin(off), off) < keep_f:
                return d * (i - 1) / n
        return d

    def drive(tool: str, **kw: Any) -> None:
        if tool == "move":
            _move(ctx, kw["distance_m"], kw["speed_mps"], lambda t, **k: _drive_free(ctx, t, **k))
        else:
            _drive_free(ctx, tool, **kw)
        d = float(kw.get("distance_m", 0.0))
        ctx.memory["go_before"] = "back" if tool == "move" and d < 0 else ("fwd" if tool == "move" else "turn")

    def forward(d: float) -> None:
        m = fwd(d)
        if m > 0.005:
            drive("move", distance_m=float(m), speed_mps=speed)
            did["straight_m"] = float(m)

    def turn_to(heading: float, tol_deg: float) -> None:
        """Turn to heading (rad, off the microwave's front), stepping forward first if a turn sticks."""
        for _ in range(4):
            off = _base_in(ctx, at)[1]
            d = math.degrees(float(M.wrap(heading - off)))
            if abs(d) <= tol_deg:
                return
            # A big turn right after a backward leg tends to stick: step forward first.
            if _i(ctx, "go_nudge_m") > 0 and abs(d) >= _i(ctx, "go_big_deg") and ctx.memory.get("go_before") == "back":
                forward(_i(ctx, "go_nudge_m"))
            for release in range(2):
                off = _base_in(ctx, at)[1]
                d = math.degrees(float(M.wrap(heading - off)))
                if abs(d) <= tol_deg:
                    return
                try:
                    drive("turn", angle_deg=float(d), speed_deg_s=_i(ctx, "turn_speed_deg_s"))
                    break
                except Fail:
                    if release:
                        raise
                    before = ctx.pose()[2]
                    forward(_i(ctx, "go_free_m"))
                    if abs(ctx.pose()[2] - before) < 1e-6:
                        raise

    ctx.memory["go_before"] = ctx.memory.get("go_before") or "back"   # not known: as after a backward leg
    dy = y - b0[1]
    turn_x = -_i(ctx, "go_turn_behind_m")   # turn out here: near the stand the rear corners would touch the worktop behind
    if abs(dy) > _i(ctx, "stand_tol_m"):
        if b0[0] < turn_x - 0.02:                       # further in than the turning line: out to it first
            forward((turn_x - b0[0]) / math.cos(off0))
        elif b0[0] > turn_x + 0.01:
            drive("move", distance_m=(turn_x - b0[0]) / math.cos(off0), speed_mps=speed)
            did["straight_m"] = (turn_x - b0[0]) / math.cos(off0)
        b, off = _base_in(ctx, at)
        deg = _i(ctx, "go_max_deg" if attempt == 0 else "go_fix_deg")
        if dy > 0:                                      # left: back along a heading turned right, onto the line
            gap = dy / math.tan(math.radians(deg))
            if b[0] - (x + _i(ctx, "go_line_short_m")) < gap:
                forward((x + _i(ctx, "go_line_short_m") + gap - b[0]) / math.cos(off))
            b, off = _base_in(ctx, at)
            heading = math.atan2(b[1] - y, b[0] - (x + _i(ctx, "go_line_short_m")))
        else:                                           # right: forward along a heading turned right
            heading = -math.radians(deg)
        turn_to(heading, _i(ctx, "go_turn_tol_deg"))
        b, off = _base_in(ctx, at)
        if abs(math.sin(off)) > 0.2:
            d = (y - b[1]) / math.sin(off)
            if d < -0.01:
                if abs(math.degrees(off)) >= _i(ctx, "go_big_deg") and _i(ctx, "go_nudge_m") > 0:
                    d -= _i(ctx, "go_nudge_m")          # overshoot by the forward step the turn back will take
                drive("move", distance_m=float(d), speed_mps=side_speed)
                did["sideways_m"] = float(y - b[1])
            elif d > 0.01:
                forward(d)
    turn_to(0.0, _i(ctx, "go_turn_tol_deg"))
    b = _base_in(ctx, at)[0]
    d = (x - b[0]) / math.cos(_base_in(ctx, at)[1])
    if d < -0.02:
        drive("move", distance_m=float(d), speed_mps=speed)
        did["straight_m"] = float(d)
    elif d > 0.02:
        forward(d)
    return did


def door_deg(ctx: SkillContext, at: Sequence[float]) -> Optional[float]:
    """How far open the door stands (degrees): measured from here when possible, since it may have been moved, else as
    remembered."""
    from perception import measure
    deg = measure.door_deg(ctx, at)
    if deg is None:
        return microwave.door_deg(ctx)
    ctx.memory["door"] = {"deg": round(float(deg), 1), "source": "image"}
    return float(deg)


@step
def stand_before_opening(ctx: SkillContext, arm: str) -> Outcome:
    """Bring the empty-handed base in front of the opening, facing the microwave with the opening's middle a little to
    the left, re-measuring the microwave there and checking that the door is open and clear."""
    mw = scene().microwave
    s = _side(arm)
    x, y = -_i(ctx, "stand_front_ahead_m"), mw.opening_mid - s * _i(ctx, "stand_mid_left_m")
    at, here = _mw_rough(ctx), False       # here: measured from where the base stands
    # Up to stand_left_tol_m toward the door is near enough: the door_clear_m check below still applies.
    on_line = lambda b: -_i(ctx, "stand_tol_m") <= s * (b[1] - y) <= _i(ctx, "stand_left_tol_m")
    ctx.memory.pop("go_before", None)      # the base may have been driven since
    legs = []
    for _ in range(3):
        b, off = _base_in(ctx, at)
        if abs(math.degrees(off)) > _i(ctx, "face_max_deg"):
            raise Fail("not_facing", "the base does not face the microwave: the way to the opening is worked out from a stand that does",
                       facing_off_deg=math.degrees(off))
        near = on_line(b) and x - 0.15 <= b[0] <= x + 0.05
        if (near and here) or (not near and len(legs) == 2):
            break
        if not near:
            legs.append(_go(ctx, at, x, y))
        at, here = microwave.pose(ctx), True
    if abs(math.degrees(off)) > _i(ctx, "stand_tol_deg"):
        # A turn right after a backward leg (or an unknown one) tends to stick: step forward first.
        if ctx.memory.get("go_before", "back") == "back" and _i(ctx, "go_nudge_m") > 0:
            _drive_free(ctx, "move", distance_m=float(_i(ctx, "go_nudge_m")), speed_mps=_i(ctx, "back_speed_mps"))
        _drive_free(ctx, "turn", angle_deg=-math.degrees(off), speed_deg_s=_i(ctx, "turn_speed_deg_s"))
        at = microwave.pose(ctx)
        b, off = _base_in(ctx, at)
    ev = {"front_ahead_m": -float(b[0]), "mid_left_m": s * float(mw.opening_mid - b[1]), "facing_off_deg": math.degrees(off), "legs": legs}
    tol_m, tol_deg = _i(ctx, "stand_tol_m"), 2 * _i(ctx, "stand_tol_deg")
    if not on_line(b) or abs(math.degrees(off)) > tol_deg:
        side, ahead = float(y - b[1]), float(x - b[0])
        raise Fail("stance_off", f"the base did not end in front of the opening where the plate is taken from: the opening's middle is "
                                 f"{abs(ev['mid_left_m']):.2f} m to the {'left' if ev['mid_left_m'] >= 0 else 'right'} of straight ahead "
                                 f"where {_i(ctx, 'stand_mid_left_m'):.2f} is wanted, from {_i(ctx, 'stand_mid_left_m') - _i(ctx, 'stand_left_tol_m'):.2f} "
                                 f"to {_i(ctx, 'stand_mid_left_m') + tol_m:.2f}, and the base faces "
                                 f"{abs(ev['facing_off_deg']):.1f} degrees {'left' if ev['facing_off_deg'] >= 0 else 'right'} of square "
                                 f"to it, within {tol_deg:.0f}. To stand there, the base goes {abs(side):.2f} m to the "
                                 f"{'left' if side >= 0 else 'right'} and {abs(ahead):.2f} m {'forward' if ahead >= 0 else 'back'}, "
                                 f"along and across the microwave's front, and turns {math.degrees(-off):+.1f} degrees",
                   want_mid_left_m=_i(ctx, "stand_mid_left_m"), want_front_ahead_m=-x, tol_m=tol_m, tol_deg=tol_deg,
                   go_left_m=side, go_ahead_m=ahead, turn_deg=math.degrees(-off), **ev)
    deg = door_deg(ctx, at)
    if deg is None or deg < _i(ctx, "door_min_deg"):
        raise Fail("door_not_open", "the door does not stand open far enough for the plate to pass its edge" if deg is not None else
                   "how far the door stands open is not known", door_deg=deg, **ev)
    edge = mw.on_door([mw.door_thickness, mw.door_right], deg)       # the free edge's inner corner
    if s * (edge[1] - b[1]) < _i(ctx, "door_clear_m"):
        raise Fail("door_in_the_way", "the open door's edge is too near the line the base goes in along", door_deg=deg,
                   door_edge_left_m=s * float(edge[1] - b[1]), **ev)
    return Outcome.success(door_deg=deg, **ev)


def _turned(v: Sequence[float], a: float) -> np.ndarray:
    """A vector seen from above, turned counterclockwise by a (radians)."""
    co, si = math.cos(a), math.sin(a)
    return np.array([co * v[0] - si * v[1], si * v[0] + co * v[1]])


def _slant_stand(ctx: SkillContext, arm: str, at: Sequence[float], th: float) -> np.ndarray:
    """Where the slanted way in ends, (x, y) in the microwave's frame for base heading th: the held plate in front of
    its place with its far rim mouth_gap_m short of the microwave's front."""
    mw = scene().microwave
    b, off = _base_in(ctx, at)
    c = _turned(known.to_object(at, centre_held(ctx, arm))[:2] - b[:2], th - off)
    return np.array([-_i(ctx, "mouth_gap_m") - scene().plate_radius - c[0], mw.opening_mid + _i(ctx, "aim_left_of_mid_m") - c[1]])


def _hand_across(ctx: SkillContext, arm: str, at: Sequence[float]) -> Dict[str, float]:
    """Turn the hand about the plate's centre until its fingers point UNDER_IN_DEG across the way in again: the slanted
    base turned them so far across that the hand would meet the opening's side."""
    lv = level(ctx, arm)
    want = at[2] + _side(arm) * math.radians(UNDER_IN_DEG)
    turn = M.wrap(want - math.atan2(lv[1], lv[0]))
    if abs(math.degrees(turn)) < 3.0:
        return {"hand_turned_deg": 0.0}
    c, tip = centre_held(ctx, arm), np.asarray(ctx.tip(arm), float)
    d = _turned(tip[:2] - c[:2], turn)
    in_deg = max(0.0, _side(arm) * math.degrees(M.wrap(want - ctx.pose()[2])))   # fingers' angle in from the base heading
    M.reach(ctx, arm, [c[0] + d[0], c[1] + d[1], tip[2]], "under", under=(in_deg, -float(ctx.hand(arm)["finger_pitch_deg"])), fixed_waist=True)
    holding(ctx, arm)
    return {"hand_turned_deg": math.degrees(turn), "plate_moved_m": float(np.linalg.norm((centre_held(ctx, arm) - c)[:2]))}


def _door_deg(ctx: SkillContext) -> float:
    door = (ctx.memory.get("door") or {}).get("deg")
    return float(door if door is not None else scene().microwave.stop_deg)


def _other_arm(ctx: SkillContext, arm: str) -> np.ndarray:
    """Sample points (box corners, edge and face middles) of the other arm's collision shapes from the robot model, in
    the base's frame (x ahead, y left, z up)."""
    import mujoco
    box = ctx._box
    other = next((a for a in box.robot.arms if a != arm), None)
    if other is None:
        return np.zeros((0, 3))
    man = box._manipulator(other)
    kin, state = man.kin, man.state()
    grid = np.array([(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)], float)
    pts = []
    with kin.lock:
        kin.set_state(state)
        mujoco.mj_kinematics(kin.m, kin.d)
        m, d = kin.m, kin.d
        for g in range(m.ngeom):
            name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[g])) or ""
            if name.startswith(other + "_") and (m.geom_contype[g] or m.geom_conaffinity[g]):
                rot = d.geom_xmat[g].reshape(3, 3)
                pts.append(d.geom_xpos[g] + (m.geom_aabb[g][:3] + grid * m.geom_aabb[g][3:]) @ rot.T)
    if not pts:
        return np.zeros((0, 3))
    v = np.vstack(pts) - [state["base_x"], state["base_y"], 0.0]
    c, s = math.cos(state["base_yaw"]), math.sin(state["base_yaw"])
    return np.column_stack([c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1], v[:, 2]])


def _arm_door_gap(ctx: SkillContext, at: Sequence[float], pts: np.ndarray, door: float, ahead: float = 0.0,
                  turn: float = 0.0) -> float:
    """The other arm's clearance (m) from the open door's slab and bar, with the base turned by turn (rad) and then
    moved ahead (m)."""
    if not len(pts):
        return math.inf
    sc, mw = scene(), scene().microwave
    lo, hi = sc.carry_blocks(door)[1]
    bar = mw.on_door(mw.bar, door)
    x, y, yaw = ctx.pose()
    yaw += turn
    x, y = x + ahead * math.cos(yaw), y + ahead * math.sin(yaw)
    a = yaw - at[2]                                  # the base's heading in the microwave's frame
    o0 = known.to_object(at, [x, y, 0.0])[:2]
    q = o0 + np.column_stack([math.cos(a) * pts[:, 0] - math.sin(a) * pts[:, 1], math.sin(a) * pts[:, 0] + math.cos(a) * pts[:, 1]])
    z = pts[:, 2]
    slab = np.hypot(*np.maximum(np.maximum(lo - q, 0.0), q - hi).T)
    rod = np.hypot(*(q - bar).T) - mw.bar_radius
    g = np.minimum(np.where((z >= mw.door_bottom_z) & (z <= mw.door_top_z), slab, math.inf),
                   np.where((z >= mw.bar_z[0]) & (z <= mw.bar_z[1]), rod, math.inf))
    return float(g.min())


def _arm_room(ctx: SkillContext, at: Sequence[float], pts: np.ndarray, door: float, distance: float) -> float:
    """How far (m, up to distance) the base may go before the other arm is within slant_arm_door_keep_m of the door."""
    keep = _i(ctx, "slant_arm_door_keep_m")
    while distance > 0.0 and _arm_door_gap(ctx, at, pts, door, ahead=distance) < keep:
        distance -= 0.01
    return max(distance, 0.0)


def _slant_leg(ctx: SkillContext, arm: str, at: Sequence[float], distance: float, speed: float) -> List[List[Any]]:
    """Drive forward along the slanted way in slant_step_m steps, holding the heading and keeping the plate and the
    other arm off the open door; returns the moves made, ending ["arm_at_door_m", gap] if cut short."""
    sc, mw = scene(), scene().microwave
    door = _door_deg(ctx)
    lo, hi = sc.carry_blocks(door)[1]     # the open door's slab
    hi = np.array([mw.back_x, hi[1]])          # extended in along the opening's side
    keep, step = _i(ctx, "slant_door_keep_m"), _i(ctx, "slant_step_m")
    pts = _other_arm(ctx, arm)
    th = _base_in(ctx, at)[1]
    done: List[List[Any]] = []
    left = float(distance)

    def straighten() -> float:
        off = _base_in(ctx, at)[1]
        turn = M.wrap(th - off)
        if abs(math.degrees(turn)) > _i(ctx, "slant_yaw_tol_deg") and _arm_door_gap(ctx, at, pts, door, turn=turn) >= _i(ctx, "slant_arm_door_keep_m"):
            _drive(ctx, arm, "turn", angle_deg=math.degrees(turn), speed_deg_s=_i(ctx, "turn_speed_deg_s"))
            done.append(["turn", round(math.degrees(turn), 1)])
            off = _base_in(ctx, at)[1]
        return off

    # Short steps: each takes the plate toward the door, and a leg driven whole veers and pushes the door shut.
    for _ in range(int(math.ceil(left / step)) + 2):
        if left <= 0.005:
            break
        off = straighten()
        pts = _other_arm(ctx, arm)
        want = min(step, left)
        d = _arm_room(ctx, at, pts, door, want)
        if d < min(want, 0.01):
            done.append(["arm_at_door_m", round(_arm_door_gap(ctx, at, pts, door), 3)])
            return done
        q = known.to_object(at, centre_held(ctx, arm))[:2] + d * np.array([math.cos(off), math.sin(off)])
        gap = float(np.hypot(*np.maximum(np.maximum(lo - q, 0.0), q - hi))) - sc.plate_radius
        if gap < keep:
            M.must_line(ctx, arm, -_side(arm) * M.leftward(at[2]) * (keep - gap), "plate_meets_door", speed=_i(ctx, "in_speed_mps"),
                        fixed_waist=True)    # a turned waist swings the other arm toward the door
            done.append(["plate_away_m", round(keep - gap, 3)])
        _drive(ctx, arm, "move", distance_m=float(d), speed_mps=speed)
        done.append(["move", round(d, 3)])
        left -= d
    straighten()                                   # the last step veers too
    return done


@step
def stand_slanted(ctx: SkillContext, arm: str) -> Outcome:
    """Carry the plate to in front of the opening along a slanted line (base turned slant_deg toward the door), keeping
    its rim go_plate_keep_m off the door and the microwave, then turn the hand back across and check the door."""
    sc, mw = scene(), scene().microwave
    s = _side(arm)
    th = s * math.radians(_i(ctx, "slant_deg"))
    tol, speed = _i(ctx, "go_turn_tol_deg"), _i(ctx, "back_speed_mps")
    at = _mw_rough(ctx)
    b, off = _base_in(ctx, at)
    face = math.radians(_i(ctx, "face_max_deg"))
    if abs(off) > face and abs(M.wrap(off - th)) > face:
        raise Fail("not_facing", "the base faces neither the microwave nor along the slanted way in: the way to the opening is worked "
                   "out from a base that does", facing_off_deg=math.degrees(off))
    legs: List[List[Any]] = []
    door = (ctx.memory.get("door") or {}).get("deg")
    blocks = sc.carry_blocks(float(door if door is not None else mw.stop_deg))
    c = _turned(known.to_object(at, centre_held(ctx, arm))[:2] - b[:2], -off)   # the plate from the turning centre, in the base's frame

    def room(p: np.ndarray, h: float) -> float:
        """The plate rim's clearance (m) from the microwave and open door, with the base at p and heading h."""
        q = p + _turned(c, h)
        return min(float(np.hypot(*np.maximum(np.maximum(lo - q, 0.0), q - hi))) - sc.plate_radius for lo, hi in blocks)

    def swept(p: np.ndarray, h0: float, h1: float) -> float:
        return min(room(p, h0 + (h1 - h0) * f) for f in np.linspace(0.0, 1.0, max(2, int(abs(math.degrees(h1 - h0)) / 3) + 1)))

    keep = min(_i(ctx, "go_plate_keep_m"), room(b[:2], off))

    def drive(tool: str, value: float) -> None:
        if tool == "move":
            _move(ctx, value, speed, lambda t, **k: _drive(ctx, arm, t, **k))
        else:
            _drive(ctx, arm, "turn", angle_deg=float(value), speed_deg_s=_i(ctx, "turn_speed_deg_s"))
        legs.append([tool, round(float(value), 3)])

    def turn_to(heading: float) -> None:
        """Turn to heading; a turn that sticks is retried once after go_free_m forward, if the plate keeps its room."""
        for again in (False, True):
            d = math.degrees(M.wrap(heading - _base_in(ctx, at)[1]))
            if abs(d) <= tol:
                return
            try:
                drive("turn", d)
                return
            except Fail:
                b, off = _base_in(ctx, at)
                on = b[:2] + _i(ctx, "go_free_m") * np.array([math.cos(off), math.sin(off)])
                if again or min(room(on, off), swept(on, off, heading)) < keep:
                    raise
                drive("move", _i(ctx, "go_free_m"))

    def ahead(p: np.ndarray) -> float:
        """How far forward along the base's heading the point p (microwave's frame) lies."""
        b, off = _base_in(ctx, at)
        return float((p - b[:2]) @ np.array([math.cos(off), math.sin(off)]))

    stand = _slant_stand(ctx, arm, at, th)
    along = np.array([math.cos(th), math.sin(th)])
    if abs(float((b[:2] - stand) @ np.array([-along[1], along[0]]))) > _i(ctx, "stand_tol_m") or abs(math.degrees(M.wrap(off - th))) > tol:
        nudge = _i(ctx, "go_nudge_m")
        p = b[:2] + nudge * np.array([math.cos(off), math.sin(off)])     # where the base stands after the step forward
        most = math.radians(_i(ctx, "slant_turn_max_deg"))
        plan = None
        # Join the line at the point nearest the microwave whose turns and leg keep the plate's room.
        for jx in np.arange(_i(ctx, "slant_join_m"), _i(ctx, "slant_back_m") + 0.005, 0.01):
            j = stand + along * ((-jx - stand[0]) / along[0])
            face_it = math.atan2(j[1] - p[1], j[0] - p[0])
            h = min((face_it, M.wrap(face_it + math.pi)), key=lambda a: abs(M.wrap(a - off)))   # facing it, or its back to it
            if abs(M.wrap(h - off)) > most or abs(M.wrap(th - h)) > most:
                continue
            if min(swept(p, off, h), min(room(p + (j - p) * f, h) for f in np.linspace(0.1, 1.0, 10)), swept(j, h, th)) >= keep:
                plan = (j, h, abs(M.wrap(h - face_it)) > 1.0)
                break
        if plan is None:
            raise Fail("no_slanted_way", f"from where the base stands there is no way onto the slanted line in from "
                       f"{_i(ctx, 'slant_join_m'):.2f} to {_i(ctx, 'slant_back_m'):.2f} m behind the microwave's front with turns of no more "
                       f"than {_i(ctx, 'slant_turn_max_deg'):.0f} degrees that keeps the plate {keep:.2f} m off the open door and the "
                       f"microwave", front_ahead_m=-float(b[0]), right_of_mid_m=float(mw.opening_mid - b[1]), facing_off_deg=math.degrees(off))
        join, h, backward = plan
        if nudge > 0:
            drive("move", nudge)
        turn_to(h)
        d = ahead(join)
        if backward and d < -0.01:
            drive("move", d - nudge)                     # overshoot by the forward step the next turn takes
            drive("move", nudge)
        elif d > 0.01:
            drive("move", d)
        turn_to(th)
    at = microwave.pose(ctx)
    turned = _hand_across(ctx, arm, at)
    deg = door_deg(ctx, at)
    if deg is None or deg < _i(ctx, "door_min_deg"):
        raise Fail("door_not_open", "the door does not stand open far enough for the plate to pass its edge" if deg is not None else
                   "how far the door stands open is not known", door_deg=deg, legs=legs)
    d = ahead(_slant_stand(ctx, arm, at, th))
    if d > 0.02:
        legs += _slant_leg(ctx, arm, at, d, _i(ctx, "back_speed_mps"))
    elif d < -0.02:
        drive("move", d)                                 # back along the slant: the plate goes away from the door
    b, off = _base_in(ctx, at)
    stand = _slant_stand(ctx, arm, at, th)
    ev = {"front_ahead_m": -float(b[0]), "off_line_m": float((b[:2] - stand) @ np.array([-along[1], along[0]])),
          "facing_off_deg": math.degrees(off), "legs": legs, **turned}
    return Outcome.success(door_deg=deg, **ev)


@step
def see_plate_in_hand(ctx: SkillContext, arm: str) -> Outcome:
    """Measure where the plate hangs in the hand from a head image and update the hold to it; when not seen, the hold
    stays as it was and the step says why."""
    hold = ctx.memory["plate_hold"]
    from perception import measure
    before = centre_held(ctx, arm)
    try:
        fit, centre, frame_id = measure.held_plate(ctx, arm, before, float(hold["centre_ahead_m"]))
    except Fail as e:
        return Outcome.success(seen=False, reason=e.reason, why=e.why[:200], **{k: v for k, v in e.evidence.items() if k in ("err_m", "points", "share", "rms_px")})
    tip, lv = np.asarray(ctx.tip(arm), float), level(ctx, arm)
    d = centre - tip
    hold["centre_ahead_m"] = float(d @ lv)
    hold["centre_side_m"] = float(d @ np.array([-lv[1], lv[0], 0.0]))
    hold["tilt_deg"], hold["roll_deg"] = round(math.degrees(float(fit.p[2])), 1), round(float(fit.p[3]), 1)
    hold["seen_frame"] = frame_id
    moved = (centre_held(ctx, arm) - before)[:2]
    return Outcome.success(seen=True, moved_m=float(np.linalg.norm(moved)), ahead_m=hold["centre_ahead_m"], side_m=hold["centre_side_m"],
                           tilt_deg=hold["tilt_deg"], roll_deg=hold["roll_deg"], err_m=fit.err_m, frame_id=frame_id)


def _aim(ctx: SkillContext, arm: str, at: Sequence[float]) -> float:
    """How far left (m, microwave's frame) the held plate must move to be in front of its place in the opening."""
    mw = scene().microwave
    return float(mw.opening_mid + _i(ctx, "aim_left_of_mid_m") - known.to_object(at, centre_held(ctx, arm))[1])


@step
def line_up(ctx: SkillContext, arm: str) -> Outcome:
    """Bring the plate to the entry height and in front of its place in the opening, by the microwave's pose measured
    from where the robot stands now."""
    mw = scene().microwave
    at = microwave.pose(ctx)
    holding(ctx, arm)
    up = mw.floor_z + _i(ctx, "enter_above_floor_m") - float(ctx.tip(arm, commanded=True)[2])
    if abs(up) > 0.004:
        M.must_line(ctx, arm, [0.0, 0.0, up], "line_up_blocked", speed=_i(ctx, "in_speed_mps"))
    was = _aim(ctx, arm, at)
    res = M.line(ctx, arm, M.leftward(at[2]) * was, speed=_i(ctx, "in_speed_mps"))
    off = _aim(ctx, arm, at)
    if abs(off) > _i(ctx, "line_up_tol_m"):
        raise Fail("line_up_out_of_reach", "the hand cannot bring the plate in front of the opening's middle from where the base stands: "
                   + "; ".join(res.reasons)[:200], code=res.code, off_m=off, was_off_m=was)
    return Outcome.success(off_m=off, moved_left_m=was - off, tip_in_base=list(M.tip_in_base(ctx, arm)))


@step
def carry_in(ctx: SkillContext, arm: str) -> Outcome:
    """Carry the plate into the opening by base then arm, until its near rim is well past the oven floor's front edge
    and its far rim short of the back wall; a plate that is not in is not let go."""
    sc = scene()
    mw = sc.microwave
    hold = ctx.memory["plate_hold"]
    at = microwave.pose(ctx)
    # Stop at the mouth, then close; at each stop re-measure the microwave and bring the plate back onto its line.
    far = float(known.to_object(at, centre_held(ctx, arm))[0] - _base_in(ctx, at)[0][0]) + sc.plate_radius
    for stop in (far + _i(ctx, "mouth_gap_m"), _i(ctx, "slant_front_ahead_m")):
        b, off = _base_in(ctx, at)
        forward = (-stop - b[0]) / math.cos(off)
        if forward > 0.02:
            _slant_leg(ctx, arm, at, forward, _i(ctx, "carry_speed_mps"))    # the plate kept off the door
            at = microwave.pose(ctx)
        side = _aim(ctx, arm, at)
        if abs(side) > 2 * _i(ctx, "line_up_tol_m"):
            raise Fail("line_up_off", "the plate is not in front of the opening after the base carried it up", off_m=side)
        if abs(side) > 0.005:
            M.must_line(ctx, arm, M.leftward(at[2]) * side, "line_up_blocked", speed=_i(ctx, "in_speed_mps"))
    # The base may have stopped short for the other arm: from too far back the plate falls as the hand comes out.
    ahead = -float(_base_in(ctx, at)[0][0])
    if ahead > _i(ctx, "slant_reach_ahead_max_m"):
        raise Fail("arm_meets_door", "the other arm would come to the open door before the base is near enough to set the plate down",
                   front_ahead_m=ahead, arm_door_gap_m=_arm_door_gap(ctx, at, _other_arm(ctx, arm), _door_deg(ctx)))
    # Tip up so the hand's back clears the opening's top; only now, so the plate does not hide the last measurement.
    want = _i(ctx, "in_finger_pitch_deg")
    for _ in range(2):                                     # tilt_hand takes at most 60 degrees a call
        up = min(60.0, want - float(ctx.hand(arm)["finger_pitch_deg"]))
        if up < 1.0:
            break
        ctx.must("tilt_hand", angle_deg=float(up), arm=arm, speed_deg_s=10.0)   # as level_speed_deg_s in take-plate
    side = _aim(ctx, arm, at)
    fwd, left = M.heading(at[2]), M.leftward(at[2])
    reach = lambda: mw.opening_x + _i(ctx, "near_rim_in_m") + sc.plate_radius - float(known.to_object(at, centre_held(ctx, arm))[0])
    # The hand follows the plate in at an angle: where it crosses the front edge it must clear the opening's side.
    f = known.to_object(at, np.asarray(ctx.tip(arm), float) + level(ctx, arm))[:2] - known.to_object(at, ctx.tip(arm))[:2]
    tip = known.to_object(at, ctx.tip(arm))
    cross = tip[1] + side - (tip[0] + reach() - mw.opening_x) * f[1] / f[0] - _side(arm) * _i(ctx, "hand_half_width_m") / abs(f[0])
    room = (cross - mw.opening_right) if arm == "right" else (mw.opening_left - cross)
    if room < _i(ctx, "side_clear_m"):
        raise Fail("hand_meets_side", "the hand that follows the plate in would meet the opening's side", side_room_m=room)
    res = M.line(ctx, arm, fwd * reach() + left * side, speed=_i(ctx, "in_speed_mps"), force=8.0)
    if res.code == R.CONTACT:
        M.release_pressure(ctx, arm, res, fwd)
    nearer = 0.0
    if res.code in (R.UNREACHABLE, R.LIMIT) and reach() > 0.01:
        b, off = _base_in(ctx, at)
        nearer = _arm_room(ctx, at, _other_arm(ctx, arm), _door_deg(ctx), min(reach() + 0.02, -_i(ctx, "front_min_ahead_m") - b[0]))
        if nearer > 0.01:
            holding(ctx, arm)
            got = M.carry(ctx, arm, nearer, step_m=_i(ctx, "carry_step_m"), speed_mps=_i(ctx, "carry_speed_mps"))
            at = microwave.pose(ctx)
            if got is not None and got.ok:
                res = M.line(ctx, arm, fwd * reach() + left * _aim(ctx, arm, at), speed=_i(ctx, "in_speed_mps"), force=8.0)
                if res.code == R.CONTACT:
                    M.release_pressure(ctx, arm, res, fwd)
    closed = holding(ctx, arm)
    c = known.to_object(at, centre_held(ctx, arm))
    ev = {"near_rim_in_m": float(c[0] - sc.plate_radius - mw.opening_x), "far_rim_short_m": float(mw.back_x - c[0] - sc.plate_radius),
          "off_mid_m": float(c[1] - mw.opening_mid), "side_room_m": float(room), "base_came_nearer_m": float(max(nearer, 0.0)),
          "ended": res.measured.get("reason") or res.code, "closed_to_m": closed, "tip_in_base": list(M.tip_in_base(ctx, arm))}
    if ev["near_rim_in_m"] < _i(ctx, "near_rim_min_m") or ev["far_rim_short_m"] < 0.0 or abs(c[1] - mw.opening_mid) > mw.opening_width / 2 - sc.plate_radius:
        raise Fail("opening_out_of_reach", "the plate could not be brought far enough into the opening: " + "; ".join(res.reasons)[:200], **ev)
    hold["finger_pitch_deg"] = ctx.hand(arm)["finger_pitch_deg"]
    return Outcome.success(**ev)


@step
def leave_opening(ctx: SkillContext, arm: str) -> Outcome:
    """Back the base out of the opening until the arm can swing down clear of the worktop's edge, then rest the arm;
    the lift does not move while the hand is inside."""
    b, off = _base_in(ctx, _mw_rough(ctx))
    back = (scene().microwave.worktop_front_x - _i(ctx, "leave_edge_ahead_m") - b[0]) / math.cos(off)
    if back < -0.02:
        res = M.carry(ctx, arm, back, step_m=_i(ctx, "carry_step_m"), speed_mps=_i(ctx, "carry_speed_mps"))
        if res is not None and not res.ok:
            raise Fail("leave_blocked", "; ".join(res.reasons)[:300], code=res.code, stopped_by=res.measured.get("stopped_by"))
    M.grip(ctx, arm, 0.0)
    M.posture(ctx, arm, "rest")
    return Outcome.success(backed_m=-back)


def _hand_to_opening(ctx: SkillContext, arm: str, at: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
    """Raise the open hand to the take-out height, reach_ahead_m ahead and on the line it goes in along; returns the
    plate's centre and the point the fingertips go in from."""
    sc, mw = scene(), scene().microwave
    r = sc.plate_radius
    # Point the fingers at the plate's centre and go in along them: entered straight, the pads close on nothing.
    centre = locate(ctx, support_z=mw.floor_z)
    a = ctx.pose()[2] + _side(arm) * math.radians(UNDER_IN_DEG)
    way = np.array([math.cos(a), math.sin(a), 0.0])
    start = centre - way * (r + _gap(ctx, at, centre, way, cavity=True))
    ahead, side = in_base(start, ctx.pose())
    top = float(ctx.profile("lift.soft_limit_m", [0.0, 0.84])[1]) - 0.01
    M.lift_to(ctx, min(top, ctx.lift() + _t(ctx, "carry_tip_z_m") - float(ctx.tip(arm)[2])))
    M.grip(ctx, arm, _t(ctx, "open_m"))
    # Enter at enter_above_floor_m: off that height the hand meets the opening's frame and pushes the microwave.
    M.reach(ctx, arm, M.point_ahead(ctx, _t(ctx, "reach_ahead_m"), side, mw.floor_z + _i(ctx, "enter_above_floor_m")), "under")
    return centre, start


@step
def take_from_cavity(ctx: SkillContext, arm: str) -> Outcome:
    """Take the plate off the oven's floor by its rim, draw it out level through the opening, and stand it level
    outside, where the hand has room to tip and the head camera can see it."""
    sc, mw = scene(), scene().microwave
    at = microwave.pose(ctx)
    c = known.to_object(at, locate(ctx, support_z=mw.floor_z))        # the plate's centre in the microwave's frame
    r = sc.plate_radius
    if not (mw.opening_x + r - 0.01 <= c[0] <= mw.back_x - r + 0.01
            and mw.opening_right + r - 0.01 <= c[1] <= mw.opening_left - r + 0.01):
        raise Fail("plate_not_in_opening", "the plate does not stand wholly inside the opening",
                   plate_in_microwave_frame=[float(v) for v in c])
    centre, start = _hand_to_opening(ctx, arm, at)      # aim again from where the base now stands
    top = float(ctx.profile("lift.soft_limit_m", [0.0, 0.84])[1]) - 0.01
    along = level(ctx, arm)
    off = start - np.asarray(ctx.tip(arm, commanded=True), float)
    off[2] = 0.0
    if np.linalg.norm(off) > 0.005:
        M.must_line(ctx, arm, off, "way_in_blocked", speed=_i(ctx, "in_speed_mps"))
    # Lower finger onto the oven's floor by touch; cavity_lower_m 0 skips this and trusts the measured floor.
    if _i(ctx, "cavity_lower_m") > 0.001:
        M.lift_to(ctx, ctx.lift() - _i(ctx, "cavity_lower_m"))
        met = M.touch(ctx, arm, DOWN, _t(ctx, "touch_max_m"), speed=0.02, force=5.0)
        again = M.touch(ctx, arm, DOWN, _t(ctx, "confirm_m"), speed=0.02, force=5.0) if met is not None else None
        if again is None or float(met[2] - again[2]) > _t(ctx, "confirm_tol_m"):
            raise Fail("no_surface", "the hand went down and met nothing that a second touch found at once",
                       tip_above_floor_m=float(ctx.tip(arm)[2]) - mw.floor_z)
        above = float(again[2] - mw.floor_z)
        # The oven's floor has its own finger-below-tip value, not the worktop's.
        if abs(above - _i(ctx, "cavity_finger_below_tip_m")) > _t(ctx, "surface_tol_m"):
            raise Fail("surface_off", "the hand came down on something that is not the oven's floor", tip_above_floor_m=above)
    # Slide under the rim and close as grasp_rim does, but further in: here the pads take the rim only from deeper.
    tried = []

    def inside(along: np.ndarray) -> float:
        """How far the fingertip is past the plate's measured rim (m)."""
        return float((np.asarray(ctx.tip(arm), float) - centre)[:2] @ along[:2]) + r

    for n in range(int(_t(ctx, "tries"))):
        along = level(ctx, arm)
        want = _i(ctx, "cavity_in_m") + n * _t(ctx, "retry_more_m")
        now = inside(along)
        ended, sent = None, []
        # Top up the slide before closing, as in grasp_rim.
        while want - now > (0.002 if not sent else _t(ctx, "slide_short_m")) and len(sent) <= _t(ctx, "slide_top_ups"):
            sent.append(round(want - now, 4))
            res = M.line(ctx, arm, along * (want - now), speed=_t(ctx, "slide_speed_mps"), force=8.0)
            ended = res.measured.get("reason") or res.code
            if res.code == R.CONTACT:        # as far in as it goes: the plate is against something
                M.release_pressure(ctx, arm, res, along)
                break
            if not res.ok:
                raise Fail("slide_blocked", "; ".join(res.reasons)[:300], code=res.code, tries=tried)
            was, now = now, inside(along)
            if now - was < 0.002:            # held where it is: sending it on would only press
                break
        now = inside(along)
        closed = M.grip(ctx, arm, 0.0, force=_i(ctx, "cavity_close_force_n"))
        tried.append({"in_m": round(now, 3), "closed_to_m": round(closed, 4), "slide": ended, "sent_m": sent})
        if closed >= _t(ctx, "held_min_m"):
            # Lift off the floor to test the hold (lift, else arm): a plate dragged out standing pushes the microwave.
            rise = min(top - ctx.lift(), _i(ctx, "cavity_rise_m"))
            by_arm = rise < 0.01      # no lift travel left: the arm raises the hand, and lowers it again below
            if not by_arm:
                M.lift_to(ctx, ctx.lift() + rise)
            else:
                rise = _i(ctx, "cavity_rise_m")
                M.line(ctx, arm, np.array([0.0, 0.0, float(rise)]), speed=0.02, force=25.0)
            if ctx.opening(arm) >= _t(ctx, "held_min_m"):
                break
            tried[-1]["stayed_behind"] = True
            if by_arm:
                M.line(ctx, arm, np.array([0.0, 0.0, -float(rise)]), speed=0.02, force=25.0)
            else:
                M.lift_to(ctx, ctx.lift() - rise)
        M.grip(ctx, arm, _t(ctx, "open_m"))
    else:
        raise Fail("plate_not_taken", f"the gripper closed {len(tried)} times where the rim should be and never came up with it",
                   tries=tried)
    # Tip back to the worktop carry pitch, so the hold's numbers apply.
    pitch = float(ctx.hand(arm)["finger_pitch_deg"])
    if abs(pitch + UNDER_IN_DEG) > 2.0:
        ctx.must("tilt_hand", angle_deg=float(-UNDER_IN_DEG - pitch), arm=arm, speed_deg_s=8.0)
    got = Outcome.success(closed_to_m=ctx.opening(arm), tries=tried, cavity=True)
    stood = _base_in(ctx, at)[0]
    took = M.tip_in_base(ctx, arm)
    ctx.memory["plate_hold"] = {
        "arm": arm, "closed_to_m": round(ctx.opening(arm), 4), "finger_pitch_deg": ctx.hand(arm)["finger_pitch_deg"],
        "centre_ahead_m": sc.plate_radius - _t(ctx, "rim_in_m"),
        "stood": [float(stood[0]), float(stood[1])], "took_ahead_m": took[0], "took_side_m": took[1], "from_z": sc.worktop_z}
    M.must_line(ctx, arm, -level(ctx, arm) * _i(ctx, "back_out_m"), "way_out_blocked", speed=_i(ctx, "in_speed_mps"))
    out = float(known.to_object(at, centre_held(ctx, arm))[0] - (mw.opening_x - _i(ctx, "mouth_gap_m")))
    if out > 0.005:
        M.must_line(ctx, arm, -M.heading(at[2]) * out, "way_out_blocked", speed=_i(ctx, "in_speed_mps"))
    _draw_back(ctx, arm, "way_out_blocked")
    # Stand it level outside, as for a worktop plate: at the carry pitch it still hangs over.
    tip_plate(ctx, arm)
    levelled = level_plate(ctx, arm)
    return Outcome.success(plate="in_hand", plate_in_microwave_frame=[float(v) for v in c], came_out_m=out,
                           **got.evidence, **levelled.evidence)


def _not_put_in(ctx: SkillContext, arm: str, failed: Outcome) -> Outcome:
    """Clean up after a failed insert: keep the plate in the hand, draw it in clear of the opening, back the base off
    to the stand line, and report the original failure."""
    ctx.finishing()   # the cleanup is not cut short by the step's time
    ev = dict(failed.evidence)
    if not in_hand(ctx, arm):
        ctx.memory.pop("plate_hold", None)
        return Outcome.fail(failed.reason, failed.why, **{**ev, "plate": "lost", "arm": "out"})
    try:
        _draw_back(ctx, arm, "draw_in_blocked")
        b, off = _base_in(ctx, _mw_rough(ctx))
        if abs(math.degrees(off)) <= _i(ctx, "face_max_deg") + _i(ctx, "slant_deg") and b[0] > -_i(ctx, "stand_front_ahead_m") + 0.02:
            _drive(ctx, arm, "move", distance_m=float((-_i(ctx, "stand_front_ahead_m") - b[0]) / math.cos(off)), speed_mps=_i(ctx, "carry_speed_mps"))
    except Fail as e:
        ev["backing_off_failed"] = e.reason
    plate = "in_hand" if in_hand(ctx, arm) else "lost"
    return Outcome.fail(failed.reason, failed.why, **{**ev, "plate": plate, "arm": "out", "tip_in_base": list(M.tip_in_base(ctx, arm))})


def insert_plate(ctx: SkillContext, arm: str = "right") -> Outcome:
    """Put the held plate on the floor of the open microwave and bring the arm to rest; a plate that cannot go in stays
    in the hand, drawn in clear of the opening."""
    sc = scene()
    mw = sc.microwave
    hold = ctx.memory.get("plate_hold")
    if not hold or hold.get("arm") != arm:
        return Outcome.fail("plate_not_held", "no plate was taken with this hand in this task (take_plate)", plate="unknown")
    if ctx.opening(arm) < _t(ctx, "lost_below_m"):   # not held_min_m: a held rim can read just above lost_below_m
        ctx.memory.pop("plate_hold", None)
        return Outcome.fail("plate_lost", "the closed gripper measures nothing: the plate is no longer in the hand", plate="lost")
    known_deg = microwave.door_deg(ctx)
    if known_deg is not None and known_deg < _i(ctx, "door_min_deg"):
        return Outcome.fail("door_not_open", "the door does not stand open far enough for the plate to pass its edge", door_deg=known_deg, plate="in_hand")
    stood = stand_slanted(ctx, arm)
    if not stood:
        return _not_put_in(ctx, arm, stood)
    seen = see_plate_in_hand(ctx, arm).evidence
    out = line_up(ctx, arm)
    if out:
        out = carry_in(ctx, arm)
    if not out:
        return _not_put_in(ctx, arm, out)
    went = out.evidence
    at = _mw_rough(ctx)
    c = known.to_object(at, centre_held(ctx, arm))
    out = set_down(ctx, arm, mw.floor_z, _i(ctx, "back_out_m"))
    if not out and not out.evidence.get("let_go"):
        return _not_put_in(ctx, arm, out)
    left = leave_opening(ctx, arm)
    ev = {"near_rim_in_m": went["near_rim_in_m"], "far_rim_short_m": went["far_rim_short_m"], "off_mid_m": went["off_mid_m"],
          "door_deg": stood.evidence["door_deg"], "plate": "in_microwave", "arm": "rest" if left else "out",
          "plate_seen_in_hand": seen.get("seen", False), **({"hold_moved_m": seen["moved_m"]} if "moved_m" in seen else {}), **out.evidence}
    if not out or not left:
        bad = out if not out else left
        return Outcome.fail(bad.reason, bad.why, **{**ev, **bad.evidence})
    # Check where it stands now: measured again if possible, else where the hand let go.
    try:
        seen = known.to_object(at, locate(ctx, support_z=mw.floor_z, again=True))
        if (ctx.world.get("plate").extra or {}).get("rough"):    # only a rough guess: the hand's place is better
            raise Fail("not_found", "the image gave only the plate's likeliest place")
    except Fail:
        seen = None
        ctx.world.put("plate", "plate", known.to_world(at, [c[0], c[1], mw.floor_z + sc.plate_rim_z - sc.worktop_z]), size={"radius": sc.plate_radius},
                      source="hand", err_m=0.03, extra={"support_z": mw.floor_z})
    if seen is not None:
        ev["plate_in_microwave"] = [float(seen[0]), float(seen[1])]
        if not (mw.opening_x + sc.plate_radius - 0.01 <= seen[0] <= mw.back_x - sc.plate_radius + 0.01
                and abs(seen[1] - mw.opening_mid) <= mw.opening_width / 2 - sc.plate_radius + 0.01):
            return Outcome.fail("plate_not_inside", "the plate does not stand where it was set down: it is not wholly inside the microwave",
                                **{**ev, "plate": "moved"})
    return Outcome.success(seen=seen is not None, **ev)


def take_plate_out(ctx: SkillContext, arm: str = "right") -> Outcome:
    """Take the plate out of the open microwave and hold it level within reach of the turning centre; the door is not
    worked here."""
    sc, mw = scene(), scene().microwave
    deg = microwave.door_deg(ctx)
    if deg is not None and deg < _i(ctx, "door_min_deg"):
        return Outcome.fail("door_not_open", "the door does not stand open far enough for the plate to pass its edge", door_deg=deg)
    try:
        stood = stand_before_opening(ctx, arm)
        if not stood:
            return Outcome.fail(stood.reason, stood.why, **stood.evidence)
        # Turn a few degrees toward the plate, so the hand reaches it without reaching across the body.
        at = microwave.pose(ctx)
        c0 = known.to_object(at, locate(ctx, support_z=mw.floor_z))
        b0, off0 = _base_in(ctx, at)
        bearing = math.atan2(c0[1] - b0[1], c0[0] - b0[0] - sc.plate_radius - _i(ctx, "enter_rim_gap_m"))
        want = float(_i(ctx, "turn_to_plate_deg"))
        turn_deg = math.degrees(float(M.wrap(bearing - off0)))
        if abs(turn_deg) > 2.0:
            _drive_free(ctx, "turn", angle_deg=float(max(-want, min(want, turn_deg))), speed_deg_s=_i(ctx, "turn_speed_deg_s"))
        b, off = _base_in(ctx, at)
        # No nearer than out_front_m: closer, the empty hand is through the opening before it is aimed.
        nearer = (-_i(ctx, "out_front_m") - b[0]) / math.cos(off)
        # Hand up here at the stand: from nearer, the arm swinging up from rest may hit the worktop's edge.
        _hand_to_opening(ctx, arm, at)
        if nearer > 0.02:
            _drive_free(ctx, "move", distance_m=float(nearer), speed_mps=_i(ctx, "carry_speed_mps"))
        came = Outcome.success(front_ahead_m=-float(_base_in(ctx, at)[0][0]), came_nearer_m=float(max(nearer, 0.0)))
        took = take_from_cavity(ctx, arm)
        if not took:
            return Outcome.fail(took.reason, took.why, **took.evidence)
    except Fail as e:
        return Outcome.fail(e.reason, e.why, **e.evidence)
    return Outcome.success(began=True, **{"stood": {k: v for k, v in stood.evidence.items() if k in ("front_ahead_m", "facing_off_deg")},
                                          "came": {k: v for k, v in came.evidence.items() if k in ("front_ahead_m",)},
                                          **took.evidence})
