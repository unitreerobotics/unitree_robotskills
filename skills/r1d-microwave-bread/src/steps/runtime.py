"""The context a step runs in (SkillContext) and how a step ends (Outcome, Fail, Cancelled).

A step acts on the robot only through ctx.call, which calls the same toolbox tools the MCP server offers.
"""
from __future__ import annotations

import functools
import math
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

from motion import results as R
from motion.results import ToolResult
from robot.config import params

# The tools a step may call.
TOOLS = ("observe", "move", "turn", "go_to", "set_lift", "set_torso", "look_at", "move_to_posture", "set_gripper",
         "plan_hand_move", "execute_plan", "guarded_move", "arc_move", "twist_hand", "tilt_hand", "move_base_with_hand")
ENDS_STEP = (R.STOPPED, R.BUSY)   # result codes that end the step too
DEFAULT_LIMIT_S = 240.0
GRACE_S = 60.0            # time after the limit for cleanup to leave the robot safe (s)


class Cancelled(BaseException):
    """The step must end now (a stop); a BaseException so that `except Exception` in a step cannot swallow it."""

    def __init__(self, reason: str, code: str = R.STOPPED):
        super().__init__(reason)
        self.reason, self.code = reason, code


class Fail(Exception):
    """A sub-step failed: reason is a short fixed word, evidence the numbers that show it."""

    def __init__(self, reason: str, why: str = "", **evidence: Any):
        super().__init__(why or reason)
        self.reason, self.why, self.evidence = reason, why, evidence


@dataclass
class Outcome:
    ok: bool
    reason: str = "ok"
    evidence: Dict[str, Any] = field(default_factory=dict)
    why: str = ""            # one sentence, when it failed

    def __bool__(self) -> bool:
        return self.ok

    @classmethod
    def success(cls, **evidence: Any) -> "Outcome":
        return cls(True, "ok", evidence)

    @classmethod
    def fail(cls, reason: str, why: str = "", **evidence: Any) -> "Outcome":
        return cls(False, reason, evidence, why)


def step(fn: Callable[..., Outcome]) -> Callable[..., Outcome]:
    """Decorator: run fn as a logged sub-step whose Fail comes back as a failed Outcome (Cancelled passes through)."""
    @functools.wraps(fn)
    def run(ctx: "SkillContext", *args: Any, **kw: Any) -> Outcome:
        entry = ctx._begin(fn.__name__)
        try:
            out = fn(ctx, *args, **kw)
        except Fail as e:
            out = Outcome.fail(e.reason, e.why, **e.evidence)
        ctx._end(entry, out)
        return out
    return run


def rounded(value: Any, digits: int = 3) -> Any:
    """Return value with floats rounded and plain types, as evidence goes to the model and the log."""
    if isinstance(value, bool) or value is None or isinstance(value, (str, int)):
        return value
    if isinstance(value, float):
        return round(value, digits) if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): rounded(v, digits) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [rounded(v, digits) for v in value]
    if hasattr(value, "tolist"):
        return rounded(value.tolist(), digits)
    return str(value)


class SkillContext:
    """What a step works through; one per run of a step."""

    def __init__(self, box: Any, skill: str, limit_s: float = DEFAULT_LIMIT_S):
        self._box = box
        self.skill = skill
        self.robot_model = box.robot.model
        self.backend = box.robot.backend
        self.world = box.world
        self.memory: Dict[str, Any] = box.memory
        self._stops = box.stops
        self._t0 = box.clock.now()
        self._deadline = self._t0 + float(limit_s)
        self._late = False                         # the step has been told its time is up
        self._told = math.inf                      # when it was told
        cams = box.robot.cameras
        self._main_camera = (box.robot.profile.get("default_camera") or cams.names()[0]) if cams is not None else None
        self.frame_id: Optional[str] = None       # the newest head image, what frame() returns
        self.image: Optional[bytes] = None
        self.calls = 0
        self.steps: List[Dict[str, Any]] = []
        self._open: List[Dict[str, Any]] = []

    # ---- ending --------------------------------------------------------------------------------
    def check(self) -> None:
        """Called before every call: raise Cancelled on a stop or past the grace time, Fail once at the limit."""
        if self._box.stops != self._stops:
            raise Cancelled("a stop was asked for while the step ran")
        now = self._box.clock.now()
        if now > self._told + GRACE_S:
            raise Cancelled(f"the step went on {GRACE_S:.0f} s past its time", R.SKILL_FAILED)
        if now > self._deadline and not self._late:
            # Raised once as a Fail, so the step's cleanup (let go, back out, arm in) still gets GRACE_S.
            self._late, self._told = True, now
            raise Fail("time_limit", f"the step did not finish in {self._deadline - self._t0:.0f} s")

    def finishing(self) -> None:
        """Called first by a step's cleanup, so the time-limit Fail is not raised inside it and cut it short."""
        if not self._late:
            self._late, self._told = True, max(self._box.clock.now(), self._deadline)

    def elapsed(self) -> float:
        return self._box.clock.now() - self._t0

    def left(self) -> float:
        """Seconds left before this step's time limit."""
        return self._deadline - self._box.clock.now()

    # ---- the tools -----------------------------------------------------------------------------
    def call(self, tool: str, **args: Any) -> ToolResult:
        """Call a tool and return its result whatever its code, except an ENDS_STEP code, which raises Cancelled."""
        if tool not in TOOLS:
            raise ValueError(f"a step may not call {tool!r}")
        if tool == "observe":
            return self.look(args.get("camera"))
        self.check()
        res = getattr(self._box, tool)(**args)
        self.calls += 1
        if self._open:
            self._open[-1]["calls"] += 1
        if res.code in ENDS_STEP:
            raise Cancelled("; ".join(res.reasons) or res.code, res.code)
        return res

    def must(self, tool: str, _reason: Optional[str] = None, **args: Any) -> ToolResult:
        """Like call, but any result other than OK raises Fail (reason: _reason, else tool_code)."""
        res = self.call(tool, **args)
        if not res.ok:
            raise Fail(_reason or f"{tool}_{res.code.lower()}", "; ".join(res.reasons)[:300], tool=tool, code=res.code,
                       **{("tool_reason" if k == "reason" else k): v for k, v in res.measured.items()
                          if k in ("reason", "short_m", "moved_m", "turned_deg", "tip_world", "target_in_base", "stopped_by")})
        return res

    def look(self, camera: Optional[str] = None) -> ToolResult:
        """Take an image, the head's by default; only a head image becomes the one frame() returns."""
        self.check()
        res = self._box.observe(camera)
        self.calls += 1
        if self._open:
            self._open[-1]["calls"] += 1
        if res.code in ENDS_STEP:
            raise Cancelled("; ".join(res.reasons) or res.code, res.code)
        if not res.ok:
            raise Fail("no_image", "; ".join(res.reasons)[:200])
        if res.measured.get("camera") == self._main_camera:
            self.frame_id, self.image = res.frame_id, res.images[-1]
        return res

    def frame(self, frame_id: Optional[str] = None) -> Any:
        """Return the Frame of frame_id, by default the newest head image, taking a new one if that is stale."""
        if frame_id is None:
            if self.frame_id is None or self._box._check_frame(self.frame_id) is not None:
                self.look()
            frame_id = self.frame_id
        frame = self._box.frames.get(frame_id)
        if frame is None:
            raise Fail("no_image", f"frame {frame_id} is no longer kept")
        return frame

    # ---- reading the robot (no motion) ---------------------------------------------------------
    def pose(self) -> Tuple[float, float, float]:
        p = self._box.robot.base.pose()
        return p.x, p.y, p.yaw

    def lift(self) -> float:
        return float(self._box.robot.lift.height())

    def hand(self, arm: str) -> Dict[str, Any]:
        """Return a hand's state: tip_world, tip_in_base, finger_pitch_deg and roll_deg."""
        state = self._box.hand_state().get(arm)
        if state is None:
            raise Fail("not_supported", f"no hand state for arm {arm!r}")
        return state

    def tip(self, arm: str, commanded: bool = False) -> Any:
        """Return the fingertip in the world (x, y, z), measured or commanded."""
        return self._box._manipulator(arm).tip_world(commanded=commanded)

    def finger(self, arm: str) -> Any:
        """Return the unit vector along a hand's fingers, in the world."""
        return self._box._manipulator(arm).hand_axes()[0]

    def opening(self, arm: str) -> float:
        """The measured opening of a gripper (m)."""
        return float(self._box.robot.effectors[arm].state().opening)

    def grip_state(self, arm: str) -> Any:
        """Return a gripper's GripState (measured and commanded opening)."""
        return self._box.robot.effectors[arm].state()

    def tuned(self, skill: Optional[str] = None) -> Dict[str, Any]:
        """Return a step's tuned values from config/steps.yaml, this step's by default."""
        return params(skill or self.skill)

    def param(self, name: str, skill: Optional[str] = None) -> Any:
        """Return one tuned value; a sub-step shared by several steps names its own skill."""
        values = self.tuned(skill)
        if name not in values:
            raise KeyError(f"config/steps.yaml has no {name!r} under {skill or self.skill!r}")
        return values[name]

    def profile(self, dotted: str, default: Any = None) -> Any:
        return self._box.robot.profile.get(dotted, default)

    def sleep(self, seconds: float) -> None:
        self.check()
        self._box.clock.sleep(seconds)

    # ---- the log -------------------------------------------------------------------------------
    def say(self, text: str) -> None:
        self._box.log({"event": "doing", "skill": self.skill, "doing": str(text)[:200], "t": round(self.elapsed(), 1)})

    def _begin(self, name: str) -> Dict[str, Any]:
        entry = {"step": name, "t": round(self.elapsed(), 1), "calls": 0}
        self._open.append(entry)
        return entry

    def _end(self, entry: Dict[str, Any], out: Outcome) -> None:
        self._open.remove(entry)
        if self._open:
            self._open[-1]["calls"] += entry["calls"]
        done = {"step": entry["step"], "ok": out.ok, "s": round(self.elapsed() - entry["t"], 1), "calls": entry["calls"]}
        if not out.ok:
            done["reason"] = out.reason
        self.steps.append(done)
        self._box.log({"event": "sub_step", "skill": self.skill, **done, "evidence": rounded(out.evidence)})

    def note(self, key: str, value: Any) -> None:
        """Log a value that no sub-step's outcome carries."""
        self._box.log({"event": "note", "skill": self.skill, key: rounded(value)})
