"""Step 9: set the plate down on the dining table, finding its transparent glass top by touch.

The plate touches down short of the release point, slides out over the glass, touches again and is let go.
"""
from __future__ import annotations

from typing import Optional

from motion import results as R
from steps import moves as M
from steps import plate as P
from steps import scene as known
from steps.runtime import Fail, Outcome, SkillContext

ARM = "right"
TIP_AHEAD_M = 0.53       # fingertip ahead of the turning centre at release (m)
SLIDE_M = 0.13           # probe point this much nearer the body; more than the plate's flat bottom radius (m)
MIN_AHEAD_M = 0.35       # least fingertip reach that still lies over the glass (m)
STEP_DOWN_M = 0.10       # largest lift step down, hold checked at each: one long move let the plate slip (m)
TOUCH_M = 0.02           # a touch searches this far below the top's height (m)
TOUCH_N = 5.0
CONTACT_TOL_M = 0.012    # a contact farther than this from the top's height is not the glass (m)
LIFT_OFF_M = 0.01        # plate bottom above the glass while it slides out (m)
BACK_M = 0.25            # base backs off this far with the hand after release (m)


def _forward(ctx: SkillContext, distance: float, reason: str) -> None:
    """Move the fingertip straight along the base heading (negative: back), keeping the hand's direction."""
    if abs(distance) > 0.003:
        M.must_line(ctx, ARM, M.heading(ctx.pose()[2]) * distance, reason)


def _down_to(ctx: SkillContext, rim_z: float) -> None:
    """Lower the lift until the plate's rim stands just above rim_z, in steps, the hold measured at each."""
    for _ in range(12):
        if not P.in_hand(ctx, ARM):
            raise Fail("plate_lost", "the gripper no longer measures the plate on its way down to the table",
                       lift_m=round(ctx.lift(), 3))
        left = float(P.centre_held(ctx, ARM)[2]) - rim_z
        if left <= 0.005:
            return
        step = min(STEP_DOWN_M, left)
        if ctx.lift() - step < 0.02:
            raise Fail("lift_limit", f"the lift is at {ctx.lift():.2f} m and the plate still hangs {left:.2f} m above the "
                                     "table's height", lift_m=round(ctx.lift(), 3))
        M.lift_to(ctx, ctx.lift() - step)


def _touch_glass(ctx: SkillContext, rim_z: float) -> Optional[float]:
    """Touch down onto the glass: the rim's height where it met it, or None if it met nothing at the top's height."""
    met = M.touch(ctx, ARM, P.DOWN, TOUCH_M, speed=0.02, force=TOUCH_N)
    # A touch that ends "reached" may have met the glass at its very end: a short second touch tells.
    if met is None:
        met = M.touch(ctx, ARM, P.DOWN, 0.008, speed=0.02, force=TOUCH_N)
    if met is None:
        return None
    rim = float(P.centre_held(ctx, ARM)[2])
    return rim if abs(rim - rim_z) <= CONTACT_TOL_M else None


def _back_to_carry(ctx: SkillContext, lift_m: float, ahead_m: float) -> None:
    """After a failure, best effort: bring the plate back as carried, then lower it beside the body for driving."""
    ctx.finishing()
    try:
        M.lift_to(ctx, max(lift_m, ctx.lift() + 0.03))
        _forward(ctx, ahead_m - M.tip_in_base(ctx, ARM)[0], "carry_blocked")
        P.lower_plate(ctx)
    except Fail:
        pass


def set_plate_on_table(ctx: SkillContext) -> Outcome:
    """Set the plate in the right hand down on the dining table's glass, the base parked in front of it."""
    if not P.in_hand(ctx, ARM):
        raise Fail("plate_not_in_hand", "nothing is held in the right hand", opening_m=round(ctx.opening(ARM), 4))
    rim_z = known.load_table().top_z + known.load().measured["plate_rim_above_worktop"]
    M.posture(ctx, "left", "tuck")   # at rest the left hand hangs below the glass's height
    up = P.carry_up(ctx, ARM)
    if not up:
        raise Fail(up.reason, up.why, **{**up.evidence, "plate": "in_hand" if P.in_hand(ctx, ARM) else "lost"})
    P.level_plate(ctx, ARM)
    lift0, ahead0 = ctx.lift(), M.tip_in_base(ctx, ARM)[0]
    try:
        _forward(ctx, (TIP_AHEAD_M - SLIDE_M) - ahead0, "reach_blocked")
        _down_to(ctx, rim_z)
        first = _touch_glass(ctx, rim_z)
        if first is None:
            raise Fail("no_surface", "the plate went down to the table's height and met no glass: the base stands too far "
                                     "from the table; drive 5 to 10 cm nearer and run this step again",
                       tip_ahead_m=round(M.tip_in_base(ctx, ARM)[0], 3))
        M.lift_to(ctx, ctx.lift() + LIFT_OFF_M)
        line = M.line(ctx, ARM, M.heading(ctx.pose()[2]) * SLIDE_M, force=8.0)
        if not line.ok:
            M.release_pressure(ctx, ARM, line)
            if line.code not in (R.UNREACHABLE, R.LIMIT) or M.tip_in_base(ctx, ARM)[0] < MIN_AHEAD_M + SLIDE_M:
                raise Fail("slide_blocked", "the plate, sliding out over the glass, met something or the arm ran out of reach: "
                                            + "; ".join(line.reasons)[:200], code=line.code)
        second = _touch_glass(ctx, rim_z)
        if second is None:
            raise Fail("no_surface", "the plate slid out over the glass and then met nothing at the table's height")
    except Fail:
        _back_to_carry(ctx, lift0, ahead0)
        raise
    tip_ahead = M.tip_in_base(ctx, ARM)[0]
    opened = M.grip(ctx, ARM, ctx.param("open_m", skill=P.TAKE))
    ctx.memory.pop("plate_hold", None)
    M.lift_to(ctx, ctx.lift() + 0.05)   # up off the glass first
    res = M.carry(ctx, ARM, -BACK_M)
    if not res.ok:
        raise Fail("back_blocked", "the plate is on the table, but the base, backing with the hand, stopped: "
                                   + "; ".join(res.reasons)[:200], plate="on_table")
    M.posture(ctx, ARM, "rest")
    return Outcome.success(plate="on_table", rim_z_at_release=round(second, 3), tip_ahead_m=round(tip_ahead, 3),
                           opened_to_m=round(opened, 4))
