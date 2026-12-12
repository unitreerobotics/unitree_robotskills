"""The tools shared by the MCP server and the steps, so every call gets the same checks: one motion at a time, a stop
that gets through, force limits and the robot's own body."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from motion.arbiter import MotionAborted, MotionArbiter, MotionBusy
from motion.arm_tools import ArmTools
from motion.base_tools import DRIVEN_BASE, SETTLE_S, BaseLimits, BaseTools, BehindBlocked
from motion.drive import lift_floor_problem
from motion import results as R
from motion.results import ToolResult, failure, rounded, success
from perception.frames import FrameRegistry, encode_jpeg
from robot.clock import Clock
from robot.hal import Blocked, LinkFault, Robot, Tick, TooClose
from steps.world import WorldState, file_sink

NON_BODY_MOTIONS = ("set_gripper", "look_at")  # motions that leave an arm plan valid (frames still need a new look)


class ToolBox(ArmTools, BaseTools):
    def __init__(self, robot: Robot, clock: Clock, log_path: Optional[Path] = None):
        self.robot = robot
        self.clock = clock
        self.frames = FrameRegistry()
        self.arbiter = MotionArbiter()
        self.limits = BaseLimits.from_profile(robot.profile)
        self.max_frame_age = float(robot.profile.get("frame.max_age_s", 60.0))
        self.last_motion_end = -math.inf
        self.last_body_motion_end = -math.inf  # base, lift, waist or arm: what an arm plan depends on
        self.memory: Dict[str, Any] = {}       # what the steps remember between them (steps/runtime.py)
        self._sink = file_sink(log_path) if log_path is not None else None
        self.world = WorldState(self.clock.now, self.log, pose=self._where)
        self._arm_setup()

    @property
    def stops(self) -> int:
        """How many stops were ever asked for: a step compares it with the count it began at."""
        return self.arbiter.stops

    def log(self, line: Dict[str, Any]) -> None:
        """Write one JSON line to the log file, if there is one; never fails a call."""
        if self._sink is None:
            return
        try:
            self._sink(line)
        except Exception:
            pass

    def _where(self) -> Optional[tuple]:
        base = self.robot.base
        p = base.pose() if base is not None else None
        return None if p is None else (p.x, p.y, p.yaw)

    # ---- plumbing ----------------------------------------------------------------------------
    def call(self, tool: str, args: Dict[str, Any], fn: Callable[[], ToolResult]) -> ToolResult:
        t0 = self.clock.now()
        began = self._where() if tool in DRIVEN_BASE else None   # read in this call's own thread
        try:
            res = fn()
        except MotionBusy as e:
            res = failure(R.BUSY, f"another motion is running: {e}. Wait for it or call stop.")
        except MotionAborted as e:
            self._halt_all()
            res = failure(R.STOPPED, f"motion stopped: {e.reason}. The robot may have moved partway; observe before continuing.")
        except LinkFault as e:
            self._halt_all()
            res = failure(R.FAULT, f"{e}. The arm control link dropped for a moment; nothing was touched. Observe, then "
                                   "repeat the move: the link takes over again once feedback is back.", measured=self._state())
        except TooClose as e:  # refused before anything moved, or stopped short of the robot's own body
            # The advice must hold with something in the hand too: a posture would swing it through an arc.
            res = failure(R.LIMIT, f"{e}. Nothing was touched. Take the hand back the way it came, or move the base so that "
                                   "the hand works farther ahead of the body, and plan again. Only an empty hand may be "
                                   "brought out in front of the body with a raised posture.", measured=self._state())
        except Blocked as e:
            self._halt_all()
            res = failure(R.CONTACT, f"{e}. Observe, then choose another way.", measured=self._state())
        except BehindBlocked as e:
            self._halt_all()
            res = failure(R.LIMIT, str(e), measured=self._state())
        except (ValueError, TypeError) as e:
            res = failure(R.BAD_ARGS, str(e)[:300])
        except NotImplementedError as e:
            res = failure(R.NOT_SUPPORTED, str(e)[:300])
        except Exception as e:  # a tool must always answer
            res = failure(R.FAULT, f"{type(e).__name__}: {str(e)[:300]}")
            self._halt_all()
        try:  # what the base did goes into the task's records (WorldState.note_pose)
            if (p := self._where()) is not None:
                self.world.note_pose(p, drove=tool in DRIVEN_BASE, start=began)
        except Exception:  # bookkeeping must never fail a tool call
            pass
        self.log({"event": "tool", "t": round(t0, 3), "dt": round(self.clock.now() - t0, 3), "tool": tool, "args": args,
                  "code": res.code, "ok": res.ok, "reasons": res.reasons, "frame_id": res.frame_id,
                  "commanded": res.commanded, "measured": res.measured, "meta": res.audit_only, "images": len(res.images)})
        return res

    def _halt_all(self) -> None:
        if self.robot.base is not None:
            try:
                self.robot.base.halt()
            except Exception:
                pass

    def _check_frame(self, frame_id: Optional[str]) -> Optional[ToolResult]:
        """Why a frame is no longer a view of the robot as it stands (missing, too old, or taken before the last
        motion), or None."""
        if not frame_id:
            return failure(R.NO_FRAME, "pass frame_id from a recent observe call")
        frame = self.frames.get(frame_id)
        if frame is None:
            return failure(R.NO_FRAME, f"unknown or expired frame_id {frame_id}; call observe again")
        age = self.clock.now() - frame.t
        if age > self.max_frame_age:
            return failure(R.STALE_FRAME, f"frame {frame_id} is {age:.0f}s old (limit {self.max_frame_age:.0f}s); call observe again")
        if frame.t < self.last_motion_end:
            return failure(R.STALE_FRAME, f"the robot has moved since frame {frame_id}; call observe again")
        return None

    def _motion(self, name: str, body: Callable[[Tick], ToolResult]) -> ToolResult:
        for key, eff in (self.robot.effectors or {}).items():
            if (why := eff.state().fault):  # it can trip well after closing, so every motion asks
                return failure(R.FAULT, f"the {key} {eff.kind}'s motor has switched itself off (fault protection, {why}): it "
                                        "can neither open nor close until the robot is restarted. Do not retry and do not "
                                        "try another way.")
        if (off := self.motor_faults()):
            return failure(R.FAULT, f"a joint motor has switched itself off (fault protection): {'; '.join(off)}. It follows no "
                                    "command and holds nothing until the robot is restarted. Do not retry and do not try another "
                                    "way.")
        with self.arbiter.motion(name) as tick:
            if name in DRIVEN_BASE:
                tick = self.behind_watch(tick)  # a base driven toward the worktop behind is stopped short of it
            try:
                res = body(tick)
            finally:
                self.last_motion_end = self.clock.now()
                if name not in NON_BODY_MOTIONS:
                    self.last_body_motion_end = self.last_motion_end
            return self._with_view(res)

    def motor_faults(self) -> List[str]:
        """Arm, waist and head motors in fault protection, on parts that report it."""
        r = self.robot
        out: List[str] = []
        for part in [*(r.arms or {}).values(), r.torso, r.head]:
            check = getattr(part, "faults", None) if part is not None else None
            if check is not None:
                try:
                    out += check()
                except Exception:  # a fault check must never block a motion by itself
                    continue
        return out

    def _capture(self, name: str):
        """Take an image and register it as a frame. Returns the frame, its JPEG and the camera's shot."""
        shot = self.robot.cameras.capture(name)
        frame = self.frames.add(self.clock.now(), name, shot.rgb, depth_m=shot.depth_m, K=shot.K,
                                T_world_cam=shot.T_world_cam, meta=shot.meta or {}, dist=shot.dist,
                                depth_fn=getattr(shot, "depth_fn", None))
        return frame, encode_jpeg(shot.rgb), shot

    def _with_view(self, res: ToolResult) -> ToolResult:
        """Add the main camera's image, taken once the robot stands still, to a motion's result: it saves an observe."""
        cams = self.robot.cameras
        if cams is None:
            return res
        self.clock.sleep(SETTLE_S)
        try:
            frame, jpeg, _ = self._capture(self.robot.profile.get("default_camera") or cams.names()[0])
            res.frame_id = frame.frame_id
            res.images.append(jpeg)
        except Exception as e:  # the motion itself is done: say that there is no image, do not fail it
            res.reasons.append(f"no image after the motion ({type(e).__name__}: {str(e)[:100]}); call observe")
        return res

    def _state(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {}
        r = self.robot
        if r.base is not None and (p := r.base.pose()) is not None:
            out["pose"] = {"x": round(p.x, 3), "y": round(p.y, 3), "yaw_deg": round(math.degrees(p.yaw), 1)}
        if r.lift is not None:
            out["lift_m"] = round(r.lift.height(), 3)
        if r.torso is not None:
            out["torso_deg"] = {k: round(math.degrees(v), 1) for k, v in r.torso.joints().items()}
        if r.head is not None:
            out["head_deg"] = {k: round(math.degrees(v), 1) for k, v in r.head.joints().items()}
        return out

    # ---- observation and status ---------------------------------------------------------------
    def observe(self, camera: Optional[str] = None) -> ToolResult:
        def run() -> ToolResult:
            cams = self.robot.cameras
            if cams is None:
                raise NotImplementedError("this robot has no camera")
            default = self.robot.profile.get("default_camera") or cams.names()[0]
            name = default if camera in (None, "", "main", "default") else camera
            if name not in cams.names():
                raise ValueError(f"unknown camera {name!r}; available: {cams.names()}")
            frame, jpeg, shot = self._capture(name)
            h, w = shot.rgb.shape[:2]
            measured: Dict[str, Any] = {"camera": name, "image_size": [w, h],
                                        "depth": shot.depth_m is not None or getattr(shot, "depth_fn", None) is not None,
                                        **self._state()}
            # A wrist camera turns with its wrist, so the image comes out turned while the scene does not: say how far.
            if (up := frame.up_in_image_deg()) is not None:
                measured["up_in_image_deg"] = round(up, 1)
            return success(frame_id=frame.frame_id, images=[jpeg], measured=measured, audit_only={"frame_meta": shot.meta})
        return self.call("observe", {"camera": camera}, run)

    def holding(self) -> Dict[str, str]:
        """What a hand holds: the plate a step took (memory "plate_hold"), while its gripper is still closed on it."""
        from steps.moves import closed_on
        arm = (self.memory.get("plate_hold") or {}).get("arm")
        eff = self.robot.effectors.get(arm) if arm else None
        if eff is None or not closed_on(eff.state()):
            return {}
        return {arm: "plate"}

    def status_measured(self) -> Dict[str, Any]:
        """The robot's state now; nothing here moves it."""
        r = self.robot
        measured = {"model": r.model, "backend": r.backend, "busy": self.arbiter.current, **self._state()}
        if r.arms:
            measured["arms_q"] = {k: [round(x, 3) for x in a.q()] for k, a in r.arms.items()}
        if r.effectors:
            states = {k: (e.kind, e.state()) for k, e in r.effectors.items()}
            measured["effectors"] = {k: {"kind": kind, "opening": round(st.opening, 4),
                                         **({"temp_c": round(st.temp_c)} if st.temp_c is not None else {}),
                                         **({"fault": st.fault} if st.fault else {})} for k, (kind, st) in states.items()}
        if (off := self.motor_faults()):
            measured["motor_faults"] = off
        if r.cameras is not None:
            measured["cameras"] = r.cameras.names()
        if r.kinematics is not None:
            measured["hands"] = self.hand_state()
            for arm, what in self.holding().items():
                if arm in measured["hands"]:
                    measured["hands"][arm]["holding"] = what
            measured["postures"] = sorted((r.profile.get("postures") or {}).keys())
        return measured

    def get_status(self) -> ToolResult:
        return self.call("get_status", {}, lambda: success(measured=self.status_measured()))

    def stop(self) -> ToolResult:
        """Takes no lease, so it gets through while a motion is running."""
        def run() -> ToolResult:
            self.arbiter.stop("stop tool")
            self._halt_all()
            return success(measured=self._state())
        return self.call("stop", {}, run)

    # ---- lift, waist and head -----------------------------------------------------------------
    def set_lift(self, height_m: float) -> ToolResult:
        args = {"height_m": height_m}

        def run() -> ToolResult:
            lift = self.robot.lift
            if lift is None:
                raise NotImplementedError("this robot has no lift")
            lo, hi = lift.limits()
            if not lo <= height_m <= hi:
                return failure(R.LIMIT, f"lift range is {lo} to {hi} m")
            if (problem := lift_floor_problem(self.robot, height_m)):
                return failure(R.LIMIT, problem)

            def body(tick: Tick) -> ToolResult:
                lift.set_height(height_m, tick)
                return success(commanded={"height_m": height_m}, measured=self._state())
            return self._motion("set_lift", body)
        return self.call("set_lift", args, run)

    def _set_joints(self, tool: str, part: Any, targets_deg: Dict[str, float]) -> ToolResult:
        def run() -> ToolResult:
            if part is None:
                raise NotImplementedError(f"this robot does not support {tool}")
            limits = part.limits()
            targets: Dict[str, float] = {}
            for name, deg in targets_deg.items():
                if name not in limits:
                    raise NotImplementedError(f"{name} is not available on this robot; it has {sorted(limits)}")
                lo, hi = limits[name]
                rad = math.radians(deg)
                if not lo <= rad <= hi:
                    return failure(R.LIMIT, f"{name} range is {math.degrees(lo):.0f} to {math.degrees(hi):.0f} deg")
                targets[name] = rad
            if not targets:
                raise ValueError("give at least one joint target")

            def body(tick: Tick) -> ToolResult:
                part.set_joints(targets, tick)
                return success(commanded=targets_deg, measured=self._state())
            return self._motion(tool, body)
        return self.call(tool, dict(targets_deg), run)

    def set_torso(self, yaw_deg: Optional[float] = None, pitch_deg: Optional[float] = None,
                  hold_hand: Optional[str] = None) -> ToolResult:
        """hold_hand: that arm turns the other way as the waist turns, its hand staying where it is."""
        if hold_hand is not None:
            return self._turn_waist_holding(hold_hand, yaw_deg, pitch_deg)
        targets = {k: v for k, v in (("waist_yaw", yaw_deg), ("waist_pitch", pitch_deg)) if v is not None}
        return self._set_joints("set_torso", self.robot.torso, targets)

    def look_at(self, pitch_deg: Optional[float] = None, yaw_deg: Optional[float] = None) -> ToolResult:
        targets = {k: v for k, v in (("head_pitch", pitch_deg), ("head_yaw", yaw_deg)) if v is not None}
        return self._set_joints("look_at", self.robot.head, targets)

    # ---- arms and grippers in joint space -----------------------------------------------------
    def _arm(self, name: Optional[str]) -> Any:
        arms = self.robot.arms
        if not arms:
            raise NotImplementedError("this robot has no arm")
        key = name or next(iter(arms))
        if key not in arms:
            raise ValueError(f"unknown arm {key!r}; available: {sorted(arms)}")
        return arms[key]

    def move_to_posture(self, posture: str, arm: Optional[str] = None, duration_s: float = 3.0) -> ToolResult:
        args = {"posture": posture, "arm": arm, "duration_s": duration_s}

        def run() -> ToolResult:
            part = self._arm(arm)
            postures = self.robot.profile.get("postures") or {}
            if posture not in postures:
                raise ValueError(f"unknown posture {posture!r}; available: {sorted(postures)}")

            def body(tick: Tick) -> ToolResult:
                target = postures[posture]
                res = part.move_joints(target[part.name] if isinstance(target, dict) else target, duration_s, tick)
                out = {"reason": res.reason, "q": [round(x, 3) for x in res.q]}
                if res.reason != "reached":
                    out["detail"] = res.detail
                    return failure(R.FAULT, f"the arm stopped before it reached the posture ({res.reason}): something held "
                                            "it back, or it carries more than it can hold. It is holding where it stopped",
                                   commanded={"posture": posture}, measured=out)
                return success(commanded={"posture": posture}, measured=out)
            return self._motion("move_to_posture", body)
        return self.call("move_to_posture", args, run)

    def set_gripper(self, opening: float, effector: Optional[str] = None, force_n: float = 10.0) -> ToolResult:
        """effector "both": the two grippers in one motion, their commands stepping at once."""
        args = {"opening": opening, "effector": effector, "force_n": force_n}

        def run() -> ToolResult:
            effs = self.robot.effectors
            if not effs:
                raise NotImplementedError("this robot has no end effector")
            key = effector or next(iter(effs))
            if key == "both" and len(effs) == 2:
                parts = list(effs.values())
                together = getattr(type(parts[0]), "together", None)
                if together is None or type(parts[1]) is not type(parts[0]):
                    raise NotImplementedError("this robot's end effectors cannot move together")

                def both(tick: Tick) -> ToolResult:
                    got = together(parts, opening, force_n, tick)
                    return success(commanded={"opening": opening},
                                   measured={k: rounded({"opening": s.opening, "force_n": s.force_n}, 4) for k, s in zip(effs, got, strict=False)})
                return self._motion("set_gripper", both)
            if key not in effs:
                raise ValueError(f"unknown effector {key!r}; available: {sorted(effs)}")
            part = effs[key]

            def body(tick: Tick) -> ToolResult:
                st = part.set_opening(opening, force_n, tick)
                return success(commanded={"opening": opening}, measured=rounded({"opening": st.opening, "force_n": st.force_n}, 4))
            return self._motion("set_gripper", body)
        return self.call("set_gripper", args, run)
