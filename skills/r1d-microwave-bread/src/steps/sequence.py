"""The heat-bread task as nine steps that the agent runs in order (SKILL.md).

Each step at the microwave measures it again first, since the base's odometry drifts between steps.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional

from steps import microwave as MW
from steps import plate as P
from steps import table as T
from steps.runtime import Cancelled, Fail, Outcome, SkillContext, rounded
from steps.world import in_base

HEAT_S = 60.0            # heating time, from the panel touch to opening the door (s)
BACK_OFF_M = 0.30        # step 3: base backs off this far before the waist turns (m)
CLOSE_FRONT_M = 0.50     # back off only if the microwave's front is nearer than this ahead (m)


@dataclass(frozen=True)
class Step:
    n: int
    skill: str               # section in config/steps.yaml, and the log name
    title: str
    limit_s: float
    run: Callable[[SkillContext, Optional[Dict[str, Any]]], Outcome]


def _microwave_px(pixels: Optional[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    """The agent's pixel hints without "plate", for the microwave fit, or None."""
    px = {k: v for k, v in (pixels or {}).items() if k != "plate"}
    return px or None


def _open(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    MW.locate(ctx, _microwave_px(pixels))
    return MW.open_door(ctx)


def _take(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    MW.locate(ctx, _microwave_px(pixels))
    return P.take_plate(ctx, pixels={"plate": pixels["plate"]} if pixels and "plate" in pixels else None)


def _insert(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    # Back off before the waist turns: taking the plate left the base close to the worktop.
    rec = ctx.world.get("microwave")
    if rec is not None:
        ahead, _ = in_base(rec.pos, ctx.pose())
        if ahead < CLOSE_FRONT_M:
            ctx.must("move", distance_m=-BACK_OFF_M, speed_mps=0.1)
    # Straighten the waist keeping the plate in place: set_torso alone would swing it into the opening's side.
    waist = P.straighten_waist(ctx)
    if not waist:
        return waist
    MW.locate(ctx, _microwave_px(pixels))
    return P.insert_plate(ctx)


def _close(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    MW.locate(ctx, _microwave_px(pixels))
    return MW.close_door(ctx)


def _panel(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    MW.locate(ctx, _microwave_px(pixels))
    out = MW.touch_panel(ctx)
    if out:
        ctx.memory["heat_started"] = ctx._box.clock.now()
    return out


def _open_after_heating(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    started = ctx.memory.get("heat_started")
    waited = 0.0
    if started is not None:
        waited = max(0.0, HEAT_S - (ctx._box.clock.now() - started))
        if waited > 0.0:
            ctx.say(f"heating: {waited:.0f} s left")
            end = ctx._box.clock.now() + waited
            while (left := end - ctx._box.clock.now()) > 0.0:
                ctx.sleep(min(1.0, left))   # in slices, so a stop is seen within a second
    out = _open(ctx, pixels)
    out.evidence["waited_s"] = round(waited, 1)
    return out


def _take_out(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    MW.locate(ctx, _microwave_px(pixels))
    return P.take_plate_out(ctx)


def _lower_and_close(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    low = P.lower_plate(ctx)
    if not low:
        return low
    MW.locate(ctx, _microwave_px(pixels))
    return MW.close_door(ctx)


def _table(ctx: SkillContext, pixels: Optional[Dict[str, Any]]) -> Outcome:
    return T.set_plate_on_table(ctx)


STEPS: List[Step] = [
    Step(1, "open-microwave-door", "Open the microwave door with the left hand", 360.0, _open),
    Step(2, "take-plate", "Take the bread plate from the worktop with the right hand", 240.0, _take),
    Step(3, "insert-plate", "Put the plate into the microwave", 420.0, _insert),
    Step(4, "close-microwave-door", "Close the door with the left hand", 240.0, _close),
    Step(5, "touch-microwave-panel", "Touch the control panel to start heating", 180.0, _panel),
    Step(6, "open-microwave-door", f"Wait until {HEAT_S:.0f} s after the touch, then open the door", 360.0 + HEAT_S,
         _open_after_heating),
    Step(7, "take-plate-out", "Take the plate out of the microwave with the right hand", 360.0, _take_out),
    Step(8, "close-microwave-door", "Lower the plate beside the body, close the door with the left hand", 300.0,
         _lower_and_close),
    Step(9, "set-plate-on-table", "Set the plate on the dining table (the base parked at the table)", 300.0, _table),
]


def progress(memory: Dict[str, Any]) -> int:
    """The last step done, in order (0: none)."""
    return int(memory.get("steps_done", 0))


def run(box: Any, n: int, pixels: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """Run step n and return its result for the agent."""
    done = progress(box.memory)
    if not 1 <= n <= len(STEPS):
        return {"ok": False, "step": n, "reason": "bad_step", "why": f"steps are 1 to {len(STEPS)}"}
    if n > done + 1:
        return {"ok": False, "step": n, "reason": "out_of_order",
                "why": f"step {done + 1} comes next ({STEPS[done].title}); steps are not skipped"}
    st = STEPS[n - 1]
    ctx = SkillContext(box, st.skill, limit_s=st.limit_s)
    box.log({"event": "step_begin", "step": n, "title": st.title})
    try:
        out = st.run(ctx, pixels)
    except Fail as e:
        out = Outcome.fail(e.reason, e.why, **e.evidence)
    except Cancelled as e:
        out = Outcome.fail(e.code.lower(), e.reason)
    if out.ok:
        box.memory["steps_done"] = n
    result = {"ok": out.ok, "step": n, "title": st.title, "reason": out.reason, "why": out.why,
              "evidence": rounded(out.evidence), "sub_steps": ctx.steps, "seconds": round(ctx.elapsed(), 1),
              "steps_done": progress(box.memory)}
    if out.ok and n < len(STEPS):
        result["next"] = f"step {n + 1}: {STEPS[n].title}"
    box.log({"event": "step_end", **result})
    return result
