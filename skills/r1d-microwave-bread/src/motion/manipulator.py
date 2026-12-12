"""Move an arm in space with the HAL. Geometry is computed here, never by the model."""
from __future__ import annotations

import math
from typing import Dict, Iterator, List, Optional, Sequence, Tuple

import mujoco
import numpy as np

from robot.hal import ArmMotion, Robot, Tick, TooClose
from robot.model import spec
from motion.kinematics import IkSolution, Kinematics

JOINT_SPEED = 0.8  # gentle joint speed ceiling (rad/s)
# Solving near a rest posture (Manipulator(rest=...)):
WAIST_WEIGHT = 30.0      # waist cost: it swings the whole upper body, so it turns only when the arm needs it
REST_ITERS = 300
FIT_BAND = 0.2           # fit-score tie band, where the posture decides (2 mm or 2 deg)
POLISH_ABOVE_M = 0.002   # error above which the chosen solution gets a last plain solve (m)
POLISH_ITERS = 100
ARC_LAG_WINDOW_M = 0.05  # arc_to: arc length over which the hand's lag is judged (m)
ARC_LATCH_M = 0.06       # arc_to: no lag check before this much arc, where a latch may hold the door (m)


def robot_joint_state(r: Robot) -> Dict[str, float]:
    """Current joint state in the kinematic model's names: base pose, lift, waist, head and arms."""
    p = r.base.pose()
    h = r.lift.height()
    rs = spec(r.model)
    s = {"base_x": p.x, "base_y": p.y, "base_yaw": p.yaw, rs.waist_yaw: r.torso.joints()["waist_yaw"]}
    tilt = getattr(r.base, "tilt", None)    # a robot that knows how it stands tilted (R1dBase.tilt): kinematics.TILT
    t = tilt() if callable(tilt) else None
    if t is not None:
        s["base_roll"], s["base_pitch"] = float(t[0]), float(t[1])
    s.update({j: h / len(rs.lift) for j in rs.lift})
    if r.head is not None:
        for k, v in r.head.joints().items():
            if k in rs.head:
                s[rs.head[k]] = v
    for arm in r.arms.values():
        s.update(zip(arm.joint_names(), arm.q(), strict=False))
    return s


class Unreachable(RuntimeError):
    pass


class Manipulator:
    def __init__(self, robot: Robot, side: str, kinematics: Kinematics, seeds: Optional[List[Dict[str, float]]] = None,
                 rest: Optional[Dict[str, float]] = None):
        """rest (joint -> value): the posture that multi-seed solves settle near, using the arm's redundancy;
        without it the first start that converges decides the posture."""
        self.robot = robot
        self.side = side
        self.arm = robot.arms[side]
        self.kin = kinematics
        self.tip = f"{side}_tip"
        self.seeds = seeds or []
        self.rest = rest
        margin = float(getattr(self.arm, "limit_margin", 0.0))
        for name, (lo, hi) in zip(self.arm.joint_names(), self.arm.limits(), strict=False):
            kinematics.restrict(name, lo + margin, hi - margin)
        waist = robot.torso.limits().get("waist_yaw") if robot.torso is not None else None
        if waist is not None:  # the robot's waist range can be narrower than the URDF's
            kinematics.restrict(spec(robot.model).waist_yaw, *waist)

    def state(self) -> Dict[str, float]:
        return robot_joint_state(self.robot)

    def commanded_state(self) -> Dict[str, float]:
        """The joint state with this arm and the waist at their commanded angles, where reported, so a move started from
        it does not first drop by the arm's gravity sag."""
        s = self.state()
        commanded = getattr(self.arm, "q_commanded", None)
        if commanded is not None:
            s.update(zip(self.arm.joint_names(), commanded(), strict=False))
        torso = self.robot.torso
        waist = getattr(torso, "commanded", None) if torso is not None else None
        if waist is not None and "waist_yaw" in torso.limits():
            value = waist().get("waist_yaw")
            if value is not None:
                s[spec(self.robot.model).waist_yaw] = value
        return s

    def beyond_reach(self, pos: Sequence[float], state: Dict[str, float], use_waist: bool = False) -> float:
        """How far pos (world) lies beyond the arm stretched straight from the shoulder (m, 0 when it may be in reach),
        from link lengths alone: a cheap, certain reject; with use_waist the shoulder may swing about the waist axis."""
        kin = self.kin
        with kin.lock:  # Kinematics.lock
            kin.set_state(state)
            mujoco.mj_kinematics(kin.m, kin.d)
            # Neighbouring joint anchors (and the fingertip from the last) keep their distance whatever the joints do.
            chain = [kin.d.xanchor[kin._jid(n)].copy() for n in self.arm.free_joints()]
            chain.append(kin.d.site_xpos[mujoco.mj_name2id(kin.m, mujoco.mjtObj.mjOBJ_SITE, self.tip)].copy())
            length = sum(float(np.linalg.norm(b - a)) for a, b in zip(chain, chain[1:], strict=False))
            p, shoulder = np.asarray(pos, float), chain[0]
            if use_waist:
                j = kin._jid(spec(self.robot.model).waist_yaw)
                c, axis = kin.d.xanchor[j], kin.d.xaxis[j]
                along_p, along_s = float((p - c) @ axis), float((shoulder - c) @ axis)
                gap = math.hypot(float(np.linalg.norm(p - c - along_p * axis)) - float(np.linalg.norm(shoulder - c - along_s * axis)),
                                 along_p - along_s)
            else:
                gap = float(np.linalg.norm(p - shoulder))
        return max(0.0, gap - length)

    def solve(self, pos: Sequence[float], approach: Optional[Sequence[float]] = None, use_waist: bool = False, multi_seed: bool = True,
              pos_tol: float = 0.01, tilt_tol: float = 8.0, w_rot: float = 0.35, random_seeds: int = 24,
              state_override: Optional[Dict[str, float]] = None, seed: Optional[Dict[str, float]] = None, close: Optional[Sequence[float]] = None,
              strict_close: bool = False) -> IkSolution:
        """IK for the fingertip at pos (world, m), from several starts since damped least squares sticks at joint
        limits; state_override plans for a state not reached yet, and seed is tried first to stay on its IK branch."""
        use_waist = use_waist and "waist_yaw" in (self.robot.torso.limits() if self.robot.torso is not None else {})
        free = self.arm.free_joints() + ([spec(self.robot.model).waist_yaw] if use_waist else [])
        state = {**self.state(), **(state_override or {})}
        beyond = self.beyond_reach(pos, state, use_waist)
        if beyond > pos_tol:
            raise Unreachable(f"no solution for {np.round(pos, 3).tolist()}: {beyond * 100:.0f} cm beyond the arm stretched out straight")
        if multi_seed and self.rest is not None:
            return self._solve_near_rest(pos, approach, free, state, pos_tol, tilt_tol, w_rot, seed, close, random_seeds, strict_close)

        def score(sol: IkSolution) -> float:
            return sol.error_m * 100 + (sol.tilt_deg or 0.0) / 10

        def good(sol: IkSolution) -> bool:
            return sol.error_m <= min(pos_tol, 0.004) and (sol.tilt_deg or 0.0) <= min(tilt_tol, 4.0)

        best: Optional[IkSolution] = None
        starts = self._seeds(free, multi_seed, random_seeds)
        for start in ([seed] if seed else []) + list(starts):
            sol = self.kin.solve(self.tip, pos, free, {**state, **start}, approach=approach, w_rot=w_rot, close=close,
                                 strict_close=strict_close)
            if best is None or score(sol) < score(best):
                best = sol
            if good(best):
                break
        if best.error_m > pos_tol or (best.tilt_deg or 0.0) > tilt_tol:
            raise Unreachable(f"no solution for {np.round(pos, 3).tolist()}: error {best.error_m * 100:.1f} cm, tilt {best.tilt_deg}")
        return best

    def _solve_near_rest(self, pos: Sequence[float], approach: Optional[Sequence[float]], free: List[str], state: Dict[str, float],
                         pos_tol: float, tilt_tol: float, w_rot: float, seed: Optional[Dict[str, float]],
                         close: Optional[Sequence[float]], random_seeds: int, strict_close: bool = False) -> IkSolution:
        """Of the starts that reach the target and fit about as well as the best, the solution nearest the rest posture,
        so the plan does not depend on where the arm happens to be."""
        waist = spec(self.robot.model).waist_yaw
        rest = {n: state[n] for n in free}  # a joint without a rest value (the waist) prefers to stay where it is
        rest.update({n: v for n, v in self.rest.items() if n in rest})
        weights = np.array([WAIST_WEIGHT if n == waist else 1.0 for n in free])
        q_rest = np.array([rest[n] for n in free])

        def fit(sol: IkSolution) -> float:
            return sol.error_m * 100 + (sol.tilt_deg or 0.0) / 10

        def posture(sol: IkSolution) -> float:
            q = np.array([sol.q[n] for n in free])
            return float(weights @ (q - q_rest) ** 2)

        def reached(sols: List[IkSolution]) -> List[IkSolution]:
            return [s for s in sols if s.error_m <= pos_tol and (s.tilt_deg or 0.0) <= tilt_tol]

        def attempt(starts) -> List[IkSolution]:
            return [self.kin.solve(self.tip, pos, free, {**state, **start}, approach=approach, w_rot=w_rot, close=close,
                                   iters=REST_ITERS, rest=rest, weights=weights, strict_close=strict_close) for start in starts]

        # Fixed starts only, not the current posture: the plan then depends on the target and not on where the arm is.
        sols = attempt(([seed] if seed else []) + list(self.seeds or [rest]))
        if not reached(sols):
            # Fallback (an awkward posture beats none): current and random starts, solved plainly, then pulled to rest.
            plain = [self.kin.solve(self.tip, pos, free, {**state, **start}, approach=approach, w_rot=w_rot, close=close,
                                    strict_close=strict_close)
                     for start in [{}, *self._random_starts(free, random_seeds)]]
            sols += plain + attempt([s.q for s in reached(plain)])
        ok = reached(sols)
        if not ok:
            best = min(sols, key=fit)
            raise Unreachable(f"no solution for {np.round(pos, 3).tolist()}: error {best.error_m * 100:.1f} cm, tilt {best.tilt_deg}")
        top = min(fit(s) for s in ok)
        best = min((s for s in ok if fit(s) <= top + FIT_BAND), key=posture)
        if best.error_m > POLISH_ABOVE_M:
            # Off target the pull toward rest costs accuracy: finish with a plain solve on the same branch.
            polished = self.kin.solve(self.tip, pos, free, {**state, **best.q}, approach=approach, w_rot=w_rot, close=close,
                                      iters=POLISH_ITERS, strict_close=strict_close)
            if fit(polished) < fit(best):
                best = polished
        return best

    def _seeds(self, free: Sequence[str], multi_seed: bool, random_seeds: int) -> Iterator[Dict[str, float]]:
        yield {}
        if not multi_seed:
            return
        yield from self.seeds
        yield from self._random_starts(free, random_seeds)

    def _random_starts(self, free: Sequence[str], count: int) -> Iterator[Dict[str, float]]:
        rng = np.random.default_rng(0)  # fixed, so the same request always gives the same answer
        limits = {n: self.kin.m.jnt_range[self.kin._jid(n)] for n in free}
        for _ in range(count):
            yield {n: float(rng.uniform(lo, hi)) for n, (lo, hi) in limits.items()}

    def apply(self, q: Dict[str, float], tick: Tick, force_limit_n: Optional[float], duration: Optional[float] = None) -> ArmMotion:
        names = self.arm.joint_names()
        current = dict(zip(names, self.arm.q(), strict=False))
        waist = q.get(spec(self.robot.model).waist_yaw)
        target = [q.get(n, current[n]) for n in names]
        span = max((abs(target[i] - current[n]) for i, n in enumerate(names)), default=0.0)
        if waist is not None:
            span = max(span, abs(waist - self.robot.torso.joints()["waist_yaw"]))
        return self.arm.move_joints(target, duration if duration is not None else span / JOINT_SPEED + 0.2, tick, force_limit_n=force_limit_n, waist_yaw=waist)

    def settle(self, tick: Tick) -> Optional[Dict[str, object]]:
        """Bring the arm from its gravity sag onto its targets (R1dArm.settle), only after a free-space move, never
        while the hand presses on something; None from an arm without it."""
        fn = getattr(self.arm, "settle", None)
        return fn(tick) if callable(fn) else None

    def move_to(self, pos: Sequence[float], tick: Tick, approach: Optional[Sequence[float]] = None, use_waist: bool = False,
                force_limit_n: Optional[float] = 40.0, **kw) -> ArmMotion:
        return self.apply(self.solve(pos, approach, use_waist, **kw).q, tick, force_limit_n)

    def line_to(self, pos: Sequence[float], tick: Tick, approach: Optional[Sequence[float]] = None, speed: float = 0.05,
                force_limit_n: Optional[float] = 40.0, step: float = 0.01, stop_when=None, use_waist: bool = True,
                pos_tol: float = 0.02, tilt_tol: float = 12.0, w_rot: float = 0.35,
                close: Optional[Sequence[float]] = None) -> ArmMotion:
        """Move the fingertip in a straight line to pos (world) from its commanded position, stopping at contact or when
        stop_when() is true; approach and close hold the hand's directions (Kinematics.solve)."""
        start = self.tip_world(commanded=True)
        target = np.asarray(pos, float)
        dist = float(np.linalg.norm(target - start))
        n = max(1, int(dist / step))
        res = ArmMotion(q=self.arm.q(), reason="reached")
        for i in range(1, n + 1):
            sol = self.solve(start + (target - start) * i / n, approach, use_waist=use_waist, multi_seed=False, pos_tol=pos_tol, tilt_tol=tilt_tol,
                             w_rot=w_rot, close=close, state_override=self.commanded_state())
            res = self.apply(sol.q, tick, force_limit_n, duration=dist / n / speed)
            if res.reason != "reached" or (stop_when is not None and stop_when()):
                return res
        return res

    def arc_to(self, pivot_xy: Sequence[float], angle_rad: float, tick: Tick, approach: Optional[Sequence[float]] = None,
               speed: float = 0.03, force_limit_n: Optional[float] = 40.0, step: float = 0.01, use_waist: bool = True,
               pos_tol: float = 0.005, tilt_tol: float = 12.0, w_rot: float = 0.35, close: Optional[Sequence[float]] = None,
               short_stop: Optional[Tuple[float, float]] = None) -> Dict[str, object]:
        """Move the fingertip from its commanded position along a level arc about the vertical line through pivot_xy
        (world), counterclockwise from above for positive angle_rad, stopping early at a reach or body limit, contact,
        or a lag over the last ARC_LAG_WINDOW_M beyond short_stop (m, plus a share of the arc), after which the command
        is taken back so the hand stops pulling; returns turned_rad, reason, detail, short_m and radius_m."""
        start, seen0 = self.tip_world(commanded=True), self.tip_world()
        pivot = np.asarray(pivot_xy, float)[:2]
        arm0 = start[:2] - pivot
        radius = float(np.linalg.norm(arm0))
        sign = 1.0 if angle_rad >= 0 else -1.0
        n = max(1, int(math.ceil(abs(angle_rad) * radius / step)))

        def swept() -> float:  # how far round the pivot the hand has really gone, in the direction asked
            a, b = seen0[:2] - pivot, self.tip_world()[:2] - pivot
            return sign * math.atan2(a[0] * b[1] - a[1] * b[0], float(a @ b))

        held = [*self.arm.joint_names(), spec(self.robot.model).waist_yaw]
        sent = [{k: v for k, v in self.commanded_state().items() if k in held}]
        lags = [0.0]  # after each step, how far the hand is behind its command along the arc (m)
        window = max(1, int(round(ARC_LAG_WINDOW_M / (abs(angle_rad) * radius / n))))
        reason, detail, short = "reached", None, 0.0
        for i in range(1, n + 1):
            a = angle_rad * i / n
            c, s = math.cos(a), math.sin(a)
            pos = [pivot[0] + c * arm0[0] - s * arm0[1], pivot[1] + s * arm0[0] + c * arm0[1], start[2]]
            try:
                sol = self.solve(pos, approach, use_waist=use_waist, multi_seed=False, pos_tol=pos_tol, tilt_tol=tilt_tol,
                                 w_rot=w_rot, close=close, state_override=self.commanded_state())
            except Unreachable as e:
                reason, detail = "limit", str(e)
                break
            try:
                res = self.apply(sol.q, tick, force_limit_n, duration=abs(angle_rad) * radius / n / speed)
            except TooClose as e:
                reason, detail = "too_close", str(e)
                break
            if res.reason != "reached":
                reason = res.reason
                detail = getattr(res, "detail", None) or (f"{res.contact_force_n:.0f} N" if res.contact_force_n else None)
                break
            sent.append(sol.q)
            lags.append((abs(a) - swept()) * radius)
            if short_stop is not None and (i == n or abs(a) * radius > ARC_LATCH_M):
                since = max(0, i - window)
                behind, arc = lags[i] - lags[since], abs(angle_rad) * radius * (i - since) / n
                if behind > short_stop[0] + short_stop[1] * arc:
                    reason, short = "stopped_short", max(behind, lags[i])
                    made = max(0, i - int(math.ceil(short / (abs(angle_rad) * radius / n))))
                    self.apply(sent[made], tick, force_limit_n, duration=max(0.2, short / speed))
                    break
        return {"turned_rad": sign * swept(), "reason": reason, "detail": detail, "short_m": short, "radius_m": radius}

    def twist(self, angle_rad: float, tick: Tick, rise_m: float = 0.0, speed_radps: float = 0.35,
              force_limit_n: Optional[float] = 40.0, step_rad: float = math.radians(2.0), pos_tol: float = 0.005,
              axis: Optional[Sequence[float]] = None) -> Dict[str, object]:
        """Turn the hand by angle_rad about a line through the tool point: its finger line, counterclockwise about the
        axis from the fingertips to the wrist, or world `axis`; the hand moves rise_m along the axis over the turn.
        Returns turned_rad, reason and detail."""
        finger, closing = self.hand_axes()
        R0 = np.stack([finger, closing, np.cross(finger, closing)], axis=1)
        tip0 = self.tip_world()
        centre = tip0 - self.tip_offset()
        axis = -finger if axis is None else np.asarray(axis, float)
        axis = axis / np.linalg.norm(axis)
        K = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
        n = max(1, int(math.ceil(abs(angle_rad) / step_rad)))
        turned, reason, detail = 0.0, "reached", None
        for i in range(1, n + 1):
            a = angle_rad * i / n
            rot = np.eye(3) + math.sin(a) * K + (1.0 - math.cos(a)) * (K @ K)
            R = rot @ R0
            pos = centre + rot @ (tip0 - centre) + axis * rise_m * i / n
            try:
                sol = self.solve(pos, R[:, 0], use_waist=False, multi_seed=False, pos_tol=pos_tol, tilt_tol=4.0, w_rot=0.5,
                                 close=R[:, 1], strict_close=True)
            except Unreachable as e:
                reason, detail = "limit", str(e)
                break
            try:
                res = self.apply(sol.q, tick, force_limit_n, duration=abs(angle_rad) / n / speed_radps)
            except TooClose as e:
                reason, detail = "too_close", str(e)
                break
            if res.reason != "reached":
                reason = res.reason
                detail = getattr(res, "detail", None) or (f"{res.contact_force_n:.0f} N" if res.contact_force_n else None)
                break
            turned = a
        return {"turned_rad": turned, "reason": reason, "detail": detail}

    def turn_waist(self, yaw_rad: float, tick: Tick, speed_radps: float = math.radians(10.0), force_limit_n: Optional[float] = 40.0,
                   step_rad: float = math.radians(2.0), pos_tol: float = 0.005) -> Dict[str, object]:
        """Turn the waist to yaw_rad with this hand held where it is and pointing as it does, the arm re-solved at each
        waist step; returns turned_rad (the waist's), reason and detail."""
        waist = spec(self.robot.model).waist_yaw
        w0 = float(self.commanded_state()[waist])
        tip, (finger, closing) = self.tip_world(commanded=True), self.hand_axes(commanded=True)
        n = max(1, int(math.ceil(abs(yaw_rad - w0) / step_rad)))
        turned, reason, detail = 0.0, "reached", None
        for i in range(1, n + 1):
            w = w0 + (yaw_rad - w0) * i / n
            try:
                sol = self.solve(tip, finger, use_waist=False, multi_seed=False, pos_tol=pos_tol, tilt_tol=4.0, w_rot=0.5,
                                 close=closing, strict_close=True, state_override={**self.commanded_state(), waist: w})
            except Unreachable as e:
                reason, detail = "limit", str(e)
                break
            try:
                res = self.apply({**sol.q, waist: w}, tick, force_limit_n, duration=abs(yaw_rad - w0) / n / speed_radps)
            except TooClose as e:
                reason, detail = "too_close", str(e)
                break
            if res.reason != "reached":
                reason = res.reason
                detail = getattr(res, "detail", None) or (f"{res.contact_force_n:.0f} N" if res.contact_force_n else None)
                break
            turned = w - w0
        return {"turned_rad": turned, "reason": reason, "detail": detail}

    def tip_offset(self) -> np.ndarray:
        """World offset from the TCP site to the fingertip site, from the kinematic model."""
        state = self.state()
        with self.kin.lock:  # Kinematics.lock
            self.kin.set_state(state)
            return self.kin.site(self.tip) - self.kin.site(f"{self.side}_tcp")

    def hand_axes(self, commanded: bool = False) -> Tuple[np.ndarray, np.ndarray]:
        """World finger direction and closing direction of the hand now, from the measured joints (or the commanded)."""
        state = self.commanded_state() if commanded else self.state()
        with self.kin.lock:  # Kinematics.lock
            self.kin.set_state(state)
            mujoco.mj_kinematics(self.kin.m, self.kin.d)
            R = self.kin.d.site_xmat[mujoco.mj_name2id(self.kin.m, mujoco.mjtObj.mjOBJ_SITE, self.tip)].reshape(3, 3)
            return R[:, 0].copy(), R[:, 1].copy()

    def tip_world(self, commanded: bool = False) -> np.ndarray:
        """The fingertip in the world from the measured joints, or where the commanded joints put it."""
        if commanded:
            state = self.commanded_state()
            with self.kin.lock:  # Kinematics.lock
                self.kin.set_state(state)
                return self.kin.site(self.tip)
        return self.arm.tcp_world() + self.tip_offset()

