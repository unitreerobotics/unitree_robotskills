"""Where the microwave is and how its door is opened and shut, and the touch on its control panel."""
from __future__ import annotations

import math
from typing import Any, Dict, Optional, Sequence, Tuple

import numpy as np

from motion import results as R
from steps import moves as M
from steps import scene as known
from steps.runtime import Fail, Outcome, SkillContext, step
from steps.world import from_base, in_base

SCENE = "microwave_worktop"
SKILL = "open-microwave-door"   # skill whose params all door steps read
HELD_BAND_M = (-0.006, 0.008)   # band around the bar's diameter that a gripper closed on the bar reads (m)
EMPTY_M = 0.004                 # gripper reading below this is closed on nothing (m)


def scene() -> known.Scene:
    return known.load(SCENE)


def _p(ctx: SkillContext, name: str) -> Any:
    return ctx.param(name, skill=SKILL)


# ---- where it is ------------------------------------------------------------------------------------
def locate(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None) -> Tuple[float, float, float]:
    """Measure the microwave's pose from the head image and store it; pixels are optional rough feature hints."""
    from perception import measure
    return measure.microwave(ctx, pixels)


def pose(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None, drove_m: float = 0.02, turned_deg: float = 1.0) -> Tuple[float, float, float]:
    """Return the microwave's pose: the stored record while it is fresh, else a new measurement."""
    rec = ctx.world.get("microwave")
    if pixels is None and rec is not None and ctx.world.stale(rec, drove_m, turned_deg) is None:
        return rec.pos[0], rec.pos[1], float(rec.yaw)
    return locate(ctx, pixels)


def measured_here(ctx: SkillContext) -> Tuple[float, float, float]:
    """Return the pose re-measured from here if the base moved since the record (else the record), for door_now."""
    rec = ctx.world.get("microwave")
    s = ctx.world.since(rec)
    if s.get("base_off_m", s["base_drove_m"]) <= 0.02 and s.get("base_off_deg", s["base_turned_deg"]) <= 1.0:
        return rec.pos[0], rec.pos[1], float(rec.yaw)
    try:
        return locate(ctx)
    except Fail:
        return rec.pos[0], rec.pos[1], float(rec.yaw)


TURN_CLEAR_M = 0.10   # clearance from footprint to worktop edge for a free turn (m)


def turn_room(ctx: SkillContext, at: Tuple[float, float, float], *places: Sequence[float]) -> Optional[float]:
    """Return near_m for M.stand: 0 (turn freely) if the base, now and at each place, clears the worktop; else None."""
    room = float(ctx.profile("geometry.footprint_radius_m", 0.42)) + TURN_CLEAR_M
    edge = scene().microwave.worktop_front_x
    for xy in (ctx.pose()[:2], *places):
        if known.to_object(at, [float(xy[0]), float(xy[1]), 0.0])[0] > edge - room:
            return None
    return 0.0


def in_microwave(ctx: SkillContext, at: Tuple[float, float, float], arm: str) -> np.ndarray:
    """Return the fingertip in the microwave's frame."""
    return known.to_object(at, ctx.tip(arm))


def door_deg(ctx: SkillContext) -> Optional[float]:
    """Return the door angle this task last recorded (degrees), or None."""
    return (ctx.memory.get("door") or {}).get("deg")


def _set_door(ctx: SkillContext, deg: float, source: str) -> None:
    ctx.memory["door"] = {"deg": round(float(deg), 1), "source": source}


def door_now(ctx: SkillContext, at: Tuple[float, float, float]) -> float:
    """Return the door angle (degrees) from the image, else the last known value; fails door_unknown if neither."""
    from perception import measure
    seen: Optional[float] = None
    try:
        seen = measure.door_deg(ctx, at)
    except Fail:
        seen = None
    if seen is None:
        rec = ctx.world.get("microwave")
        seen = (rec.extra or {}).get("door_deg") if rec is not None else None
        if seen is None:
            seen = door_deg(ctx)
    if seen is None:
        raise Fail("door_unknown", "how far the door is open is not known, and the image does not show it: look at the microwave "
                                   "from in front of it and try again")
    _set_door(ctx, float(seen), "image")
    return float(seen)


# ---- the door: opening ------------------------------------------------------------------------------
def _door_yaw(at: Tuple[float, float, float], deg: float) -> float:
    """Return the heading square to the door's face with the door deg open."""
    return M.wrap(at[2] - math.radians(deg))


@step
def stand_for_door(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None, deg: float = 0.0) -> Outcome:
    """Stand square to the door with the bar ahead-left of the base, then re-measure the microwave from there."""
    mw = scene().microwave
    at = pose(ctx, pixels, drove_m=1e9, turned_deg=1e9) if pixels is None and ctx.world.get("microwave") is not None else locate(ctx, pixels)
    # Raise the lift first: from a low lift the head cannot see the microwave's lower front edge.
    M.lift_to(ctx, _p(ctx, "lift_m"))
    drove, tries = False, 0
    while True:
        tries += 1
        yaw = _door_yaw(at, deg)
        bar = known.to_world(at, [*mw.bar_at(deg), 0.0])
        spot = bar[:2] - M.heading(yaw)[:2] * _p(ctx, "stand_ahead_m") - M.leftward(yaw)[:2] * _p(ctx, "stand_side_m")
        for arm in ("left", "right"):  # go_to is refused while a hand is out
            if abs(M.tip_in_base(ctx, arm)[0]) > 0.45:
                M.posture(ctx, arm, "rest")
        moved = M.stand(ctx, float(spot[0]), float(spot[1]), yaw, tol_m=_p(ctx, "door_stand_tol_m"), tol_deg=_p(ctx, "stand_tol_deg"),
                        near_m=turn_room(ctx, at, spot), facing=True)   # back up, never turn away from the microwave
        drove = drove or bool(moved["drove"])
        at = pose(ctx)  # re-measured if the base moved
        seen = (ctx.world.get("microwave").extra or {}).get("door_deg")
        if (ctx.memory.get("door") or {}).get("source") == "image" and seen is not None and abs(seen - deg) > 1.0:
            _set_door(ctx, float(seen), "image")    # take_bar uses the angle seen from the stand
            deg = float(seen)
        ahead, side = in_base(known.to_world(at, [*mw.bar_at(deg), 0.0]), ctx.pose())
        square = math.degrees(M.wrap(_door_yaw(at, deg) - ctx.pose()[2]))
        off = abs(ahead - _p(ctx, "stand_ahead_m")) > 0.06 or abs(side - _p(ctx, "stand_side_m")) > 0.06 or abs(square) > 6.0
        if not off:
            return Outcome.success(drove=drove, bar_ahead_m=ahead, bar_side_m=side, facing_off_deg=square, stood=tries, door_deg=deg)
        if tries == 2:
            raise Fail("stance_off", "the base did not end where the door is opened from", bar_ahead_m=ahead, bar_side_m=side,
                       facing_off_deg=square, stood=tries)


@step
def take_bar(ctx: SkillContext, arm: str = "left", deg: float = 0.0) -> Outcome:
    """Grip the door's bar (door deg open), checking the closed width; retry a little to each side on a miss."""
    mw = scene().microwave
    at = pose(ctx)
    yaw = _door_yaw(at, deg)
    fwd, left = M.heading(yaw), M.leftward(yaw)
    z = mw.bar_z[0] + _p(ctx, "bar_height_share") * (mw.bar_z[1] - mw.bar_z[0])
    bar = known.to_world(at, [*mw.bar_at(deg), z])
    pre, past = _p(ctx, "bar_pre_m"), _p(ctx, "bar_past_m")
    M.lift_to(ctx, _p(ctx, "lift_m"))
    M.grip(ctx, arm, 0.08)
    M.reach(ctx, arm, bar - fwd * pre, "side", close_deg=90.0)
    width = 2 * mw.bar_radius
    tried = []
    for shift in (0.0, 0.025, -0.025, 0.05, -0.05):
        target = bar + left * shift
        tip = ctx.tip(arm, commanded=True)
        if shift:
            M.must_line(ctx, arm, (target - fwd * pre) - tip, "bar_reach")
            tip = ctx.tip(arm, commanded=True)
        res = _in_to_bar(ctx, arm, target + fwd * past, fwd, tip)
        if not res.ok and res.code != R.CONTACT and not M.held_back(res):
            raise Fail("bar_reach", "; ".join(res.reasons)[:300], code=res.code, shift_m=shift)
        M.release_pressure(ctx, arm, res)
        M.unpress(ctx, arm)
        held = M.grip(ctx, arm, 0.0, force=20.0)
        tried.append({"shift_m": shift, "closed_to_m": round(held, 4)})
        if width + HELD_BAND_M[0] <= held <= width + HELD_BAND_M[1]:
            tip = ctx.tip(arm)
            ctx.memory["bar_hold"] = {"arm": arm, "tip": [float(v) for v in tip], "at": list(at), "deg": float(deg)}
            off = known.to_object(at, tip)[:2] - mw.bar_at(deg)
            return Outcome.success(closed_to_m=held, tries=len(tried), tip_z=float(tip[2]), hand_from_bar_m=[float(off[0]), float(off[1])])
        M.grip(ctx, arm, 0.08)
        M.must_line(ctx, arm, (target - fwd * pre) - ctx.tip(arm, commanded=True), "bar_reach")
    raise Fail("bar_not_held", f"the gripper closed {len(tried)} times where the bar should be and never measured its {width * 1000:.0f} mm",
               tries=tried)


def _in_to_bar(ctx: SkillContext, arm: str, end: np.ndarray, fwd: np.ndarray, tip: Sequence[float]) -> Any:
    """Move the open hand along fwd to end, stepping the last bar_feel_m so it stops at the bar without pushing it."""
    feel, step_m = _p(ctx, "bar_feel_m"), _p(ctx, "bar_step_m")
    res = M.line(ctx, arm, (end - fwd * feel) - np.asarray(tip, float), speed=0.03, force=8.0)
    short = 0
    for _ in range(int(math.ceil(feel / step_m)) + 1):
        rest = float(np.dot(end - np.asarray(ctx.tip(arm, commanded=True), float), fwd))
        if not res.ok or rest < 0.002:
            break
        was = np.asarray(ctx.tip(arm), float)
        go = min(step_m, rest)
        res = M.line(ctx, arm, fwd * go, speed=0.03, force=8.0)
        if res.ok and float(np.dot(np.asarray(ctx.tip(arm), float) - was, fwd)) < 0.5 * go:
            # One short step may be arm lag; two in a row mean the bar.
            short += 1
            if short >= 2:
                break
        else:
            short = 0
    return res


@step
def pull_door(ctx: SkillContext, arm: str = "left") -> Outcome:
    """Pull the door open by its bar along its arc (a straight pull drags the microwave), at most pull_deg."""
    mw = scene().microwave
    hold = ctx.memory.get("bar_hold")
    if not hold or hold["arm"] != arm:
        raise Fail("bar_not_held", "the bar is not in this hand")
    at, deg = hold["at"], hold["deg"]
    # The hand keeps its orientation, so the fingertip circles a pivot offset from it as the hinge is from the bar.
    v = known.to_world(at, [*(mw.hinge - mw.bar_at(deg)), 0.0]) - known.to_world(at, [0.0, 0.0, 0.0])
    pivot = np.asarray(ctx.tip(arm), float)[:2] + v[:2]
    arc = min(float(_p(ctx, "pull_deg")), 90.0, mw.stop_deg + 2.0 - deg)      # arc_move takes at most 90 deg a call
    res = ctx.call("arc_move", pivot_x=float(pivot[0]), pivot_y=float(pivot[1]), angle_deg=-arc, arm=arm,
                   speed_mps=float(_p(ctx, "pull_speed_mps")))
    turned = abs(float(res.measured.get("turned_deg") or 0.0))
    ev = {"turned_deg": turned, "from_deg": deg, "ended": res.measured.get("reason") or res.code, "code": res.code}
    if res.measured.get("short_m") is not None:
        ev["short_m"] = res.measured["short_m"]
    if res.code == R.FAULT and not M.held_back(res):
        raise Fail("pull_fault", "; ".join(res.reasons)[:300], **ev)
    if turned < 10.0:
        raise Fail("door_did_not_open", "the pull on the bar did not take the door round: the latch held, the door is against "
                                        "something, or the pivot is not the hinge", **ev)
    if ctx.opening(arm) < EMPTY_M:
        raise Fail("bar_slipped", "the gripper is closed on nothing after the pull", **ev)
    _set_door(ctx, min(mw.stop_deg, deg + turned), "pull")
    # CONTACT well short of the asked arc means the door met something; running out of reach is a normal end.
    blocked = res.code == R.CONTACT and turned < arc - 5.0
    return Outcome.success(door_deg=door_deg(ctx), blocked=blocked, **ev)


@step
def let_go_of_bar(ctx: SkillContext, arm: str = "left") -> Outcome:
    """Open the gripper just wider than the bar and back off along the fingers; a wide open would push the door back."""
    hold = ctx.memory.pop("bar_hold", None)
    opened = M.grip(ctx, arm, _p(ctx, "release_opening_m"))
    M.must_line(ctx, arm, -np.asarray(ctx.finger(arm)) * _p(ctx, "release_back_m"), "let_go_blocked", speed=0.03)
    M.grip(ctx, arm, 0.0)
    return Outcome.success(opened_to_m=opened, held=bool(hold))


@step
def push_door_open(ctx: SkillContext, arm: str = "left") -> Outcome:
    """Push a door at least push_from_deg open to its stop from inside, the base carrying the hand in first."""
    mw = scene().microwave
    was = door_deg(ctx)
    if was is None:
        raise Fail("door_unknown", "how far the door is open is not known")
    at = pose(ctx)
    fwd, left = M.heading(at[2]), M.leftward(at[2])
    half = _p(ctx, "hand_half_width_m")
    edge = mw.on_door([mw.door_thickness, mw.door_right], was)          # the free edge's inner corner
    end = mw.on_door([0.0, mw.door_right], was)                          # and its outer one
    z = mw.bar_z[0] + _p(ctx, "bar_height_share") * (mw.bar_z[1] - mw.bar_z[0])
    start = np.array([min(edge[0], end[0]) - _p(ctx, "push_clear_m"), edge[1] - half - _p(ctx, "push_clear_m"), z])
    # Stand square to the microwave's front, with the start point push_reach_m ahead and to the left.
    base = known.to_object(at, [*ctx.pose()[:2], 0.0])
    side = start[1] - base[1]
    if not 0.08 <= side <= 0.32 or abs(math.degrees(M.wrap(ctx.pose()[2] - at[2]))) > 10.0:
        side = _p(ctx, "push_side_m")       # base far off to a side, or turned: use the default offset
    spot = known.to_world(at, [start[0] - _p(ctx, "push_reach_m"), start[1] - side, 0.0])
    stood = M.stand(ctx, float(spot[0]), float(spot[1]), at[2], tol_m=_p(ctx, "stand_tol_m"), tol_deg=_p(ctx, "stand_tol_deg"),
                    near_m=turn_room(ctx, at, spot), facing=True)   # back up rather than turn away from the microwave
    at = pose(ctx, drove_m=0.02, turned_deg=1.0)
    fwd, left = M.heading(at[2]), M.leftward(at[2])
    M.reach(ctx, arm, known.to_world(at, start), "forward")
    M.grip(ctx, arm, 0.0)
    front = mw.bar_at(0.0)[0] + _p(ctx, "bar_past_m") - _p(ctx, "push_short_of_front_m")
    go = front - in_microwave(ctx, at, arm)[0]
    carried, back = 0.0, float(stood.get("backed_m", 0.0))
    if go > 0.005:
        res = M.carry(ctx, arm, go, step_m=0.10, speed_mps=0.05)
        carried = float(res.measured.get("carried_m", 0.0))
        if not res.ok and res.code not in (R.LIMIT, R.UNREACHABLE):
            raise Fail("push_carry", "; ".join(res.reasons)[:300], code=res.code, door_deg=was)
    ctx.memory["carried_in_m"] = max(0.0, carried)   # how far the base backs out again on withdraw
    res = M.line(ctx, arm, fwd * (front - in_microwave(ctx, at, arm)[0]), force=8.0)
    if not res.ok:
        M.release_pressure(ctx, arm, res)
        if res.code != R.CONTACT and not M.held_back(res):               # stopped on the microwave's front: far enough
            raise Fail("push_reach", "; ".join(res.reasons)[:300], code=res.code, door_deg=was)
    tip = in_microwave(ctx, at, arm)
    # Fingertip y with the hand against the panel's inner face at the 90-degree stop.
    stop_y = mw.hinge[1] - (mw.door_thickness - mw.hinge[0]) - half
    # Finish in small steps so the hand stops at the door's stop instead of pressing on and sliding the microwave.
    fine = _p(ctx, "push_fine_m")
    res = M.line(ctx, arm, left * (stop_y - fine - tip[1]), speed=_p(ctx, "push_speed_mps"), force=8.0)
    pressed = not res.ok and (res.code == R.CONTACT or M.held_back(res) or bool(res.measured.get("short_m")))
    goal = stop_y + _p(ctx, "push_past_m")
    for _ in range(int(math.ceil((fine + 0.03) / _p(ctx, "push_step_m")))):
        y0 = in_microwave(ctx, at, arm)[1]
        if not res.ok or y0 >= goal - 0.002:
            break
        step_m = min(_p(ctx, "push_step_m"), goal - y0)
        res = M.line(ctx, arm, left * step_m, speed=_p(ctx, "push_speed_mps"), force=8.0)
        pressed = not res.ok and (res.code == R.CONTACT or M.held_back(res) or bool(res.measured.get("short_m")))
        if res.ok and in_microwave(ctx, at, arm)[1] - y0 < 0.5 * step_m:   # hand stalled: at the stop
            pressed = True
            break
    if not M.release_pressure(ctx, arm, res):
        raise Fail("release_failed", "the hand still presses on the door", door_deg=was)
    M.unpress(ctx, arm)                                                 # also a press too small to report as short
    if not res.ok and not pressed and res.code not in (R.UNREACHABLE, R.LIMIT):
        raise Fail("push_fault", "; ".join(res.reasons)[:300], code=res.code)
    tip = in_microwave(ctx, at, arm)
    now = mw.stop_deg if tip[1] >= stop_y - 0.006 else _deg_from_inner_touch(mw, tip[0], tip[1] + half)
    now = max(was, min(mw.stop_deg, now))
    _set_door(ctx, now, "push")
    return Outcome.success(door_deg=now, was_deg=was, backed_m=back, carried_m=carried, pressed=pressed,
                           ended=res.measured.get("reason") or res.code, short_of_stop_m=float(stop_y - tip[1]))


def _deg_from_inner_touch(mw: known.Microwave, x: float, y: float, face_x: Optional[float] = None) -> float:
    """Return the door angle whose face at face_x (default inner, 0 outer) passes through (x, y), microwave frame."""
    face = mw.door_thickness if face_x is None else face_x
    lo, hi = 0.0, mw.stop_deg
    for _ in range(40):
        mid = (lo + hi) / 2
        a, b = mw.on_door([face, mw.door_right], mid), mw.on_door([face, mw.door_left], mid)
        # point left of the face's line: door less open than mid
        cross = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
        if cross > 0:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


@step
def withdraw_from_door(ctx: SkillContext, arm: str = "left") -> Outcome:
    """Take the hand off an open door without touching it (a touch pushes it partly shut), then rest the arm."""
    mw = scene().microwave
    at = pose(ctx, drove_m=0.10, turned_deg=5.0)
    fwd, left = M.heading(at[2]), M.leftward(at[2])
    deg = door_deg(ctx) or mw.stop_deg
    M.unpress(ctx, arm)
    tip = in_microwave(ctx, at, arm)
    end_x = mw.on_door([0.0, mw.door_right], deg)[0]               # how far toward the robot the open door reaches
    inner_y = mw.hinge[1] - (mw.door_thickness - mw.hinge[0])
    if tip[0] > end_x - 0.02 and tip[1] < inner_y + 0.01:          # beside the panel's inner face
        M.must_line(ctx, arm, -left * _p(ctx, "withdraw_side_m"), "withdraw_blocked")
        tip = in_microwave(ctx, at, arm)
    behind = end_x - _p(ctx, "withdraw_behind_m")
    back = behind - tip[0]
    room = float(ctx.memory.pop("carried_in_m", 0.0))
    if back < -0.005:
        res = M.line(ctx, arm, fwd * back)
        if not res.ok:
            M.release_pressure(ctx, arm, res)
            if res.code not in (R.UNREACHABLE, R.LIMIT):            # as far back as the arm goes is enough
                raise Fail("withdraw_blocked", "; ".join(res.reasons)[:300], code=res.code)
    # Back the base out as far as it came in: lowered from close in, the arm sweeps the door and drags the microwave.
    if room > 0.005:
        res = M.carry(ctx, arm, -room, step_m=0.10, speed_mps=0.05)
        if not res.ok:
            raise Fail("withdraw_blocked", "; ".join(res.reasons)[:300], code=res.code)
    M.posture(ctx, arm, "rest")
    return Outcome.success()


def open_door(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None) -> Outcome:
    """Open the door to its stop with the left hand: pull it by the bar, then push it from inside."""
    from steps import plate as P   # local import: plate imports this module
    held = [arm for arm in ("left", "right") if P.in_hand(ctx, arm)]
    if held:
        return Outcome.fail("plate_in_hand", f"the plate is in the {held[0]} hand: the door is opened with both hands free. "
                                             "Put the plate down first, or, if the door already stands open far enough, "
                                             "go on with the plate (insert-plate)", plate="in_hand", arm=held[0])
    return _straight_ends(ctx, lambda: _open_door(ctx, pixels))


def _straight_ends(ctx: SkillContext, run: Any) -> Outcome:
    """Run a door program with the waist straightened before and after it."""
    M.straighten_waist(ctx)
    out = run()
    try:
        M.straighten_waist(ctx)
    except Fail:
        pass
    return out


def _open_door(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None) -> Outcome:
    mw = scene().microwave
    at = measured_here(ctx) if pixels is None and ctx.world.get("microwave") is not None else locate(ctx, pixels)
    began = door_now(ctx, at)
    if began >= _p(ctx, "open_enough_deg"):
        return Outcome.success(door_deg=began, already_open=True, stop_deg=mw.stop_deg)
    pulls, blocked = 0, False
    while door_deg(ctx) < _p(ctx, "push_from_deg") and pulls < int(_p(ctx, "max_pulls")) and not blocked:
        deg = door_deg(ctx)
        for part in (lambda pulls=pulls, deg=deg: stand_for_door(ctx, pixels if pulls == 0 else None, deg),
                     lambda: take_bar(ctx, deg=door_deg(ctx))):
            out = part()
            if not out:
                return _leave_safe(ctx, out)
        pulled = pull_door(ctx)
        if not pulled:
            return _leave_safe(ctx, pulled)
        blocked = bool(pulled.evidence.get("blocked"))   # door met something: pulling or pushing on will not help
        for part in (lambda: let_go_of_bar(ctx), lambda: withdraw_from_door(ctx)):
            out = part()
            if not out:
                return _leave_safe(ctx, out)
        pulls += 1
    if door_deg(ctx) < _p(ctx, "open_enough_deg"):
        if blocked or door_deg(ctx) < _p(ctx, "push_from_deg"):
            return _leave_safe(ctx, Outcome.fail("door_blocked", f"the door stands {door_deg(ctx):.0f} degrees open and would not go "
                                                                 "further: it is against something, or the hand cannot take it further from here",
                                                 door_deg=door_deg(ctx), pulls=pulls))
        out = push_door_open(ctx)
        if not out:
            return _leave_safe(ctx, out)
        withdraw = withdraw_from_door(ctx)
        if not withdraw:
            return withdraw
        if door_deg(ctx) < _p(ctx, "usable_deg"):
            return Outcome.fail("door_blocked", f"the push left the door {door_deg(ctx):.0f} degrees open: it is against something",
                                door_deg=door_deg(ctx), pulls=pulls, pushed=True)
    return Outcome.success(door_deg=door_deg(ctx), began_deg=began, pulls=pulls, stop_deg=mw.stop_deg)


def _leave_safe(ctx: SkillContext, failed: Outcome, arm: str = "left") -> Outcome:
    """After a failed step, let go of the bar and bring the arm in; return the original failure."""
    ctx.finishing()
    try:
        # Back off only when the gripper reads the bar's width: from rest there is no room to back off.
        ctx.memory.pop("bar_hold", None)
        width = 2 * scene().microwave.bar_radius
        if width + HELD_BAND_M[0] <= ctx.opening(arm) <= width + HELD_BAND_M[1]:
            M.grip(ctx, arm, _p(ctx, "release_opening_m"))
            res = M.line(ctx, arm, -np.asarray(ctx.finger(arm)) * _p(ctx, "release_back_m"), speed=0.03)
            M.release_pressure(ctx, arm, res)
        M.grip(ctx, arm, 0.0)
        withdraw_from_door(ctx, arm)
    except Fail:
        pass
    return failed


# ---- the door: closing ------------------------------------------------------------------------------
CLOSE = "close-microwave-door"
PUSH_STILL_M = 0.002   # push step moving the hand less than this: the hand is stopped (m)
PRESS_ACROSS_MAX_DEG = 20.0   # max door angle to press near the latch; more and the bar is in the way (deg)


def _q(ctx: SkillContext, name: str) -> Any:
    return ctx.param(name, skill=CLOSE)


def _outer_at(mw: known.Microwave, deg: float, s: float) -> np.ndarray:
    """Return the outer-face point s m from the door's hinge-side edge, door deg open (microwave frame)."""
    return mw.on_door([0.0, mw.door_left - s], deg)


@step
def push_door_shut(ctx: SkillContext, arm: str = "left") -> Outcome:
    """Shut the door by pushing its outer face in straight lines, never by the bar, then press it near the latch."""
    mw = scene().microwave
    was = door_deg(ctx)
    if was is None:
        raise Fail("door_unknown", "how far the door is open is not known")
    at = pose(ctx)
    opening = _q(ctx, "close_opening_m")
    half = _p(ctx, "hand_half_width_m") + opening / 2   # each finger stands out by half the opening
    clear = _q(ctx, "close_clear_m")
    z = mw.bar_z[0] + _p(ctx, "bar_height_share") * (mw.bar_z[1] - mw.bar_z[0])
    turn = _q(ctx, "close_turn_deg")
    first = min(was, turn)                           # door angle when the straight push begins
    # The straight push runs along x through the outer face, close_s_m from the hinge side.
    p2 = _outer_at(mw, first, _q(ctx, "close_s_m"))
    # The face slants back toward the robot to the right: clear of it at the hand's right corner too.
    hinge_side = mw.on_door([0.0, mw.door_left], first)
    corner_x = hinge_side[0] - (hinge_side[1] - (p2[1] - half)) * math.tan(math.radians(first))
    push_start = np.array([min(p2[0], corner_x) - clear, p2[1], z])
    side_start = None
    if was > turn + 3.0:
        # Side push: close_side_x_m in front of the hinge, starting left of both the face and the bar.
        x1 = mw.hinge[0] - _q(ctx, "close_side_x_m")
        s1 = (mw.on_door([0.0, mw.door_left], was)[0] - x1) / max(math.sin(math.radians(was)), 0.2)
        face_y = _outer_at(mw, was, s1)[1]
        bar = mw.bar_at(was)
        y1 = max(face_y, bar[1] + mw.bar_radius if bar[0] < x1 else face_y) + half + clear
        side_start = np.array([x1, y1, z])
    start = side_start if side_start is not None else push_start
    # Stand farther left for the side push: it carries the hand right, toward the robot's own waist.
    side = _q(ctx, "close_side_m") if side_start is not None else _p(ctx, "push_side_m")
    spot = known.to_world(at, [start[0] - _p(ctx, "push_reach_m"), start[1] - side, 0.0])
    for a in ("left", "right"):
        if abs(M.tip_in_base(ctx, a)[0]) > 0.45:
            M.posture(ctx, a, "rest")
    # The stand is mostly behind the base: back up to it rather than turn away from the microwave.
    M.stand(ctx, float(spot[0]), float(spot[1]), at[2], tol_m=_p(ctx, "stand_tol_m"), tol_deg=_p(ctx, "stand_tol_deg"),
            near_m=turn_room(ctx, at, spot), facing=True)
    at = pose(ctx, drove_m=0.02, turned_deg=1.0)
    fwd, left = M.heading(at[2]), M.leftward(at[2])
    M.lift_to(ctx, _p(ctx, "lift_m"))
    M.grip(ctx, arm, opening)   # left open: closed, the gripper's racks stick out and catch behind the bar
    # Hold the waist straight: a waist turned by the plan brings the left arm against the robot's own waist.
    M.straighten_waist(ctx)
    M.reach(ctx, arm, known.to_world(at, start), "forward", fixed_waist=True)
    ctx.memory["close_from"] = [float(v) for v in M.tip_in_base(ctx, arm)[:2]]   # come_away returns to this offset
    now = was
    if side_start is not None:
        # Push right until the face at this x is where it is with the door at close_turn_deg.
        s_turn = (mw.on_door([0.0, mw.door_left], turn)[0] - side_start[0]) / math.sin(math.radians(turn))
        goal_y = _outer_at(mw, turn, s_turn)[1] + half
        res = M.line(ctx, arm, -left * (in_microwave(ctx, at, arm)[1] - goal_y), speed=_q(ctx, "close_speed_mps"), force=8.0)
        if not M.release_pressure(ctx, arm, res):
            raise Fail("release_failed", "the hand still presses on the door", door_deg=was)
        if not res.ok and res.code not in (R.CONTACT, R.UNREACHABLE, R.LIMIT) and not M.held_back(res):
            raise Fail("push_fault", "; ".join(res.reasons)[:300], code=res.code)
        short = in_microwave(ctx, at, arm)[1] - goal_y          # how much farther the hand had to go
        tol = _q(ctx, "close_side_tol_m")
        if short > tol:                                         # once more, from where it stopped
            res = M.line(ctx, arm, -left * short, speed=_q(ctx, "close_speed_mps"), force=8.0)
            if not M.release_pressure(ctx, arm, res):
                raise Fail("release_failed", "the hand still presses on the door", door_deg=was)
            short = in_microwave(ctx, at, arm)[1] - goal_y
        tip = in_microwave(ctx, at, arm)
        now = min(was, _deg_from_inner_touch(mw, tip[0], tip[1] - half, face_x=0.0))
        by = "push"
        if short > tol:
            # Stopped short (arm at the waist): go on only if the image, else the hand, shows the door nearly shut.
            from perception import measure
            try:
                seen = measure.door_deg(ctx, at)
            except Fail:
                seen = None
            if seen is not None:
                now, by = seen, "image"
            if now > _q(ctx, "close_short_deg"):
                _set_door(ctx, now, by)
                raise Fail("side_short", f"the hand stopped {short * 100:.1f} cm short of where the door stands at {turn:.0f} degrees open, "
                                         f"and the door still stands {now:.0f} degrees open (by the {'image' if by == 'image' else 'hand'}): "
                                         "pushed in from here, the hand would miss its face",
                           short_m=round(float(short), 4), door_deg=round(float(now), 1), by=by)
        _set_door(ctx, now, by)
        # Push in from here, against the face: drawing back first brings the arm to the robot's own waist.
    end = _q(ctx, "close_past_m")
    fine = _q(ctx, "close_fine_m")
    step_m = _q(ctx, "close_step_m")
    carried = 0.0

    def carry(go: float) -> None:
        nonlocal carried
        res = M.carry(ctx, arm, go, step_m=0.10, speed_mps=0.05)
        carried += float(res.measured.get("carried_m", 0.0))
        ctx.memory["carried_in_m"] = max(0.0, carried)
        if not res.ok and res.code not in (R.LIMIT, R.UNREACHABLE):
            raise Fail("push_carry", "; ".join(res.reasons)[:300], code=res.code, door_deg=now)

    def push_in(base: bool = True) -> R.ToolResult:
        go = (end - fine) - in_microwave(ctx, at, arm)[0]
        if base and go > 0.005:
            carry(go)
        # only ever forward: a hand already within close_fine_m goes on in steps
        res = M.line(ctx, arm, fwd * max(0.0, (end - fine) - in_microwave(ctx, at, arm)[0]), speed=_q(ctx, "close_speed_mps"),
                     force=8.0)
        # Step on until two steps in a row barely move the hand: the arm's own stop comes before the latch engages.
        still = 0
        for _ in range(int(math.ceil(max(0.0, end - in_microwave(ctx, at, arm)[0]) / PUSH_STILL_M)) + 3):
            x0 = in_microwave(ctx, at, arm)[0]
            if still >= 2 or x0 >= end - 0.001:
                break
            go = min(step_m, end - x0)
            res = M.line(ctx, arm, fwd * go, speed=_q(ctx, "close_speed_mps"), force=8.0)
            still = still + 1 if in_microwave(ctx, at, arm)[0] - x0 < PUSH_STILL_M else 0
        return res
    res = push_in()
    # Press near the latch, not near the hinge where the push left the hand: there a press leaves the door ajar.
    tip = in_microwave(ctx, at, arm)
    y_press = mw.door_left - _q(ctx, "close_press_s_m")
    across = 0.0
    if tip[1] - y_press > 0.02:
        if not M.release_pressure(ctx, arm, res):
            raise Fail("release_failed", "the hand still presses on the door", door_deg=now)
        M.unpress(ctx, arm)
        if not res.ok and res.code not in (R.CONTACT, R.UNREACHABLE, R.LIMIT) and not M.held_back(res):
            raise Fail("push_fault", "; ".join(res.reasons)[:300], code=res.code)
        tip = in_microwave(ctx, at, arm)
        deg = _deg_from_inner_touch(mw, tip[0], tip[1], face_x=0.0)
        if deg <= PRESS_ACROSS_MAX_DEG:
            # Back off the face with the base, then across by a plan; with no plan, press from where the hand is.
            face_x = _outer_at(mw, deg, mw.door_left - (y_press - half))[0]
            carry(min(tip[0], face_x) - _q(ctx, "close_clear_m") - tip[0])
            off = in_microwave(ctx, at, arm)
            try:
                M.reach(ctx, arm, known.to_world(at, [off[0], y_press, off[2]]), "forward", fixed_waist=True)
            except Fail:
                pass
            across = float(tip[1] - in_microwave(ctx, at, arm)[1])
            ctx.memory["close_across_m"] = across
            # Arm only: gone across, the arm is too near the waist for the base to carry it in.
            res = push_in(base=False)
    # Latch it: the arm presses only by how far its command leads the hand, so lead it by close_press_m.
    press = _q(ctx, "close_press_m") - float((np.asarray(ctx.tip(arm, commanded=True), float) - np.asarray(ctx.tip(arm), float)) @ fwd)
    if press > 0.0015:
        res = M.line(ctx, arm, fwd * press, speed=_q(ctx, "close_speed_mps"), force=8.0)
    if not M.release_pressure(ctx, arm, res):
        raise Fail("release_failed", "the hand still presses on the door", door_deg=now)
    M.unpress(ctx, arm)
    if not res.ok and res.code not in (R.CONTACT, R.UNREACHABLE, R.LIMIT) and not M.held_back(res):
        raise Fail("push_fault", "; ".join(res.reasons)[:300], code=res.code)
    tip = in_microwave(ctx, at, arm)
    shut = tip[0] >= -_q(ctx, "close_shut_m")
    seen = None
    if not shut:
        # The hand may be short of the face, so read the door angle from the image.
        from perception import measure
        try:
            seen = measure.door_deg(ctx, at)
        except Fail:
            seen = None
    deg = 0.0 if shut else (seen if seen is not None else min(now, _deg_from_inner_touch(mw, tip[0], tip[1], face_x=0.0)))
    _set_door(ctx, deg, "push" if shut else ("image" if seen is not None else "hand"))
    return Outcome.success(door_deg=deg, was_deg=was, carried_m=carried, fingertip_x_m=float(tip[0]),
                           ended=res.measured.get("reason") or res.code, pressed_m=round(max(0.0, press), 4),
                           across_m=round(across, 3), pressed_from_hinge_m=round(float(mw.hinge[1] - tip[1]), 3))


@step
def come_away_from_shut_door(ctx: SkillContext, arm: str = "left") -> Outcome:
    """Take the hand off the shut door the way it came, then lower the arm to rest."""
    M.unpress(ctx, arm)
    # Gone across to the latch: back off and left together, the way it came; straight back hits the waist.
    across = float(ctx.memory.pop("close_across_m", 0.0))
    if across > 0.005:
        yaw = ctx.pose()[2]
        M.must_line(ctx, arm, -M.heading(yaw) * _q(ctx, "close_clear_m") + M.leftward(yaw) * across, "withdraw_blocked")
    room = float(ctx.memory.pop("carried_in_m", 0.0))
    if room > 0.005:
        res = M.carry(ctx, arm, -room, step_m=0.10, speed_mps=0.05)
        if not res.ok:
            raise Fail("withdraw_blocked", "; ".join(res.reasons)[:300], code=res.code)
    else:
        M.must_line(ctx, arm, -M.heading(ctx.pose()[2]) * _q(ctx, "close_back_m"), "withdraw_blocked")
    # Go back sideways to where the arm was planned out from before lowering it, or it meets the waist.
    came = ctx.memory.pop("close_from", None)
    if came is not None:
        tip = np.asarray(ctx.tip(arm), float)
        there = np.array([*from_base(M.tip_in_base(ctx, arm)[0], came[1], ctx.pose()), tip[2]])
        if float(np.linalg.norm(there - tip)) > 0.03:
            M.must_line(ctx, arm, there - tip, "withdraw_blocked")
    M.posture(ctx, arm, "rest")
    M.grip(ctx, arm, 0.0)   # closed again only here, away from the door: closing pushes the racks out
    return Outcome.success()


def close_door(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None) -> Outcome:
    """Shut the door with the left hand and come away; a door already shut is left as it is."""
    return _straight_ends(ctx, lambda: _close_door(ctx, pixels))


def _close_door(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None) -> Outcome:
    at = pose(ctx, pixels, drove_m=1e9, turned_deg=1e9) if pixels is None and ctx.world.get("microwave") is not None else locate(ctx, pixels)
    began = door_now(ctx, at)
    if began <= _q(ctx, "shut_deg"):
        return Outcome.success(door_deg=began, already_shut=True)
    out = push_door_shut(ctx)
    if not out:
        ctx.finishing()
        try:
            come_away_from_shut_door(ctx)
        except Fail:
            pass
        return out
    away = come_away_from_shut_door(ctx)
    if not away:
        return away
    left_deg = door_now(ctx, at)      # re-read now the arm is off the door
    if left_deg > _q(ctx, "shut_deg"):
        return Outcome.fail("door_not_shut", f"the push ended with the door about {left_deg:.0f} degrees open: it is held, "
                                             "or something is in the opening", door_deg=left_deg, began_deg=began)
    return Outcome.success(door_deg=left_deg, began_deg=began)



# ---- the control panel ------------------------------------------------------------------------------
PANEL = "touch-microwave-panel"


def _t(ctx: SkillContext, name: str) -> Any:
    return ctx.param(name, skill=PANEL)


def touch_panel(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None) -> Outcome:
    """Touch the control panel once with the closed right hand to start heating, then take the hand back."""
    from steps import plate as P   # local import: plate imports this module
    if P.in_hand(ctx, "right"):
        return Outcome.fail("plate_in_hand", "the plate is in the right hand: put it down before the panel is touched",
                            plate="in_hand", arm="right")
    return _straight_ends(ctx, lambda: _touch_panel(ctx, pixels))


def _touch_panel(ctx: SkillContext, pixels: Optional[Dict[str, Any]] = None) -> Outcome:
    """Drive the raised right hand toward the panel, step it in until it touches, then drive back and rest the arm."""
    arm = "right"
    mw = scene().microwave
    at = pose(ctx, pixels, drove_m=1e9, turned_deg=1e9) if pixels is None and ctx.world.get("microwave") is not None else locate(ctx, pixels)
    mid = np.array([0.0, (mw.right + mw.door_right) / 2, mw.bottom_z + _t(ctx, "height_share") * mw.height])
    start = mid - np.array([_t(ctx, "clear_m"), 0.0, 0.0])
    ahead, side = in_base(known.to_world(at, start), ctx.pose())
    off = math.degrees(M.wrap(at[2] - ctx.pose()[2]))
    if abs(off) > _t(ctx, "max_off_deg") or not _t(ctx, "side_min_m") <= -side <= _t(ctx, "side_max_m"):
        return Outcome.fail("stance_off", f"the panel lies {-side:.2f} m to the right of straight ahead and the base faces "
                                          f"{off:+.0f} degrees off the microwave; the arm takes it from {_t(ctx, 'side_min_m'):.2f} "
                                          f"to {_t(ctx, 'side_max_m'):.2f} m right, within {_t(ctx, 'max_off_deg'):.0f} degrees",
                            panel_ahead_m=round(ahead, 3), panel_right_m=round(-side, 3), off_deg=round(off, 1))
    for a in ("left", "right"):  # the base tools refuse while a hand is out
        if abs(M.tip_in_base(ctx, a)[0]) > 0.45:
            M.posture(ctx, a, "rest")
    M.lift_to(ctx, _p(ctx, "lift_m"))
    M.grip(ctx, arm, 0.0)
    z = float(known.to_world(at, start)[2])
    M.reach(ctx, arm, M.point_ahead(ctx, min(_t(ctx, "raise_ahead_m"), ahead), side, z), "forward")
    drive = ahead - _t(ctx, "stand_reach_m")
    went = 0.0
    if abs(drive) > _t(ctx, "stand_tol_m"):
        res = M.carry(ctx, arm, drive)
        went = float(res.measured["carried_m"])
        if not res.ok:
            raise Fail("drive_stopped", f"the base, carrying the raised hand {drive:+.2f} m toward the panel, stopped after "
                                        f"{went:+.2f} m: " + "; ".join(res.reasons)[:200], carried_m=round(went, 3))
    at = pose(ctx)   # re-measured if the base moved
    fwd = M.heading(at[2])
    M.reach(ctx, arm, known.to_world(at, start), "forward")
    # Finish in whole steps: a stalled step is the touch, and a short last step would look stalled.
    step = _t(ctx, "step_m")
    steps = int(math.ceil((_t(ctx, "fine_m") + _t(ctx, "past_m")) / step))
    res = M.line(ctx, arm, fwd * (_t(ctx, "clear_m") + _t(ctx, "past_m") - steps * step), speed=0.03, force=8.0)
    touched = False
    for _ in range(steps):
        x0 = in_microwave(ctx, at, arm)[0]
        res = M.line(ctx, arm, fwd * step, speed=0.02, force=8.0)
        if in_microwave(ctx, at, arm)[0] - x0 < PUSH_STILL_M:
            touched = True
            break
    if not M.release_pressure(ctx, arm, res):
        raise Fail("release_failed", "the hand still presses on the panel")
    M.unpress(ctx, arm)
    tip = in_microwave(ctx, at, arm)
    back = max(went, _t(ctx, "back_m"))   # at least as far as it drove in
    res = M.carry(ctx, arm, -back)
    if not res.ok:
        raise Fail("withdraw_blocked", f"the base, carrying the hand back off the panel, stopped after "
                                       f"{-float(res.measured['carried_m']):.2f} m of {back:.2f}: " + "; ".join(res.reasons)[:200])
    M.posture(ctx, arm, "rest")
    if not touched:
        return Outcome.fail("not_touched", f"the hand went {_t(ctx, 'past_m') * 100:.0f} cm past where the panel's face was measured "
                                           "and met nothing: the microwave is not where it was measured", fingertip_x_m=round(float(tip[0]), 4))
    if tip[0] < -_t(ctx, "fine_m") - 0.02:
        return Outcome.fail("blocked", f"the hand stopped {-tip[0] * 100:.0f} cm in front of the panel's face: something is in the way, "
                                       "or the microwave is not where it was measured", fingertip_x_m=round(float(tip[0]), 4))
    return Outcome.success(touched=True, fingertip_x_m=round(float(tip[0]), 4), fingertip_side_m=round(float(tip[1] - mid[1]), 4),
                           fingertip_z_m=round(float(tip[2]), 3), base_drove_m=round(went, 3), base_backed_m=round(back, 3))
