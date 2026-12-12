"""Drive the base with a hand out, the arm re-solved each tick so the fingertip stays put ("hold") or follows a
straight line ("follow"); the base stops if the tip leaves its path, the arm nears the body or reports a stop."""
from __future__ import annotations

import math
import time
from typing import Any, Callable, Dict, Optional

import numpy as np

from robot.hal import Blocked, Tick
from motion.self_clearance import SelfClearance
from motion.view_clearance import ViewClearance, head_camera_pose

class AssistStopped(Blocked):
    """drive_with_hand stopped the base; kind is reach (the fingertip cannot stay on its path), body (the arm would come
    near the robot's own body) or arm (the arm reported a stop, which alone does not prove contact)."""

    def __init__(self, kind: str, message: str):
        super().__init__(message)
        self.kind = kind


PERIOD_S = 0.04
MAX_JOINT_RADPS = 1.2       # joint speed cap for the compensating motion (rad/s)
REACH_TOL_M = 0.015         # IK error that still counts as on the path (m)
TILT_TOL_DEG = 20.0         # most the fingers may turn from their starting direction (deg)
PATH_TOL_M = 0.04           # measured fingertip this far off its path stops the base (m)
WARMUP_S = 0.5              # delay before the path check, while the arm catches up (s)
SETTLE_S = 0.6              # compensation time after the base has stopped (s)
PREADJUST_S = 1.0           # time to swing the elbow out of view before the base moves (s)
NUDGE_ROOM_M = 0.003        # room beyond the clearance margin that a view swing must keep (m)
KI = 0.3                    # share of the fingertip error added to the target each step
MAX_CORRECTION_M = 0.03     # cap on the accumulated fingertip correction (m)
IK_ITERS = 30               # IK iterations per step, warm-started from the last solution
ROT_TOL_RAD = 0.05          # hand direction error that ends the IK iterations (rad)
W_ROT = 0.15                # weight of the hand's direction against its position


def drive_with_hand(robot, man, tick: Tick, distance_m: float = 0.0, turn_rad: float = 0.0, mode: str = "hold",
                    speed_mps: float = 0.05, turn_radps: float = 0.1,
                    log: Optional[Callable[[Dict[str, Any]], None]] = None) -> Dict[str, Any]:
    if mode not in ("hold", "follow"):
        raise ValueError("mode must be hold or follow")
    if (distance_m == 0.0) == (turn_rad == 0.0):
        raise ValueError("give exactly one of distance_m and turn_rad")
    if mode == "follow" and turn_rad:
        raise ValueError("follow carries the hand along a straight line: drive, do not turn")
    base, arm, kin, clock = robot.base, man.arm, man.kin, robot.clock
    names = arm.free_joints() if hasattr(arm, "free_joints") else arm.joint_names()
    all_names = arm.joint_names()

    state0 = man.state()
    with kin.lock:  # Kinematics.lock: the model is shared with the service's status thread
        kin.set_state(state0)
        tip0 = kin.site(man.tip)
        axis0, close0 = _hand_axes(kin, man.tip)
        clearance = SelfClearance(kin, man.side)
        clearance.start()
        camera = head_camera_pose(robot, kin)
        view = ViewClearance(kin, man.side, camera, man.tip, names) if camera is not None else None
        view_score0 = view.score() if view is not None else None
    p0 = base.pose()
    heading = np.array([math.cos(p0.yaw), math.sin(p0.yaw), 0.0])

    def desired(pose) -> np.ndarray:
        if mode == "hold":
            return tip0
        along = (pose.x - p0.x) * heading[0] + (pose.y - p0.y) * heading[1]
        return tip0 + heading * along

    seed = {n: state0[n] for n in names}
    correction = np.zeros(3)  # integral of the measured fingertip error: takes out what the model gets wrong
    last_cmd = np.array([state0[n] for n in all_names])
    t_start = clock.now()
    stats = {"steps": 0, "max_path_error_m": 0.0, "max_ik_error_m": 0.0, "min_self_clearance_m": float("inf")}
    timing = {"state": 0.0, "ik": 0.0, "clearance": 0.0, "servo": 0.0, "step_max": 0.0}
    last_step = [-math.inf]
    wall0 = time.perf_counter()

    def step() -> None:
        w0 = time.perf_counter()
        now = clock.now()
        dt = min(0.2, max(PERIOD_S, now - last_step[0])) if last_step[0] > -math.inf else PERIOD_S
        last_step[0] = now
        state = man.state()
        pose = base.pose()
        target = desired(pose)
        with kin.lock:  # Kinematics.lock: the model is shared with the service's status thread
            kin.set_state(state)
            actual = kin.site(man.tip)
            path_err = float(np.linalg.norm(actual - target))
            w1 = time.perf_counter()
            if now - t_start > WARMUP_S:
                stats["max_path_error_m"] = max(stats["max_path_error_m"], path_err)
                if path_err > PATH_TOL_M:
                    raise AssistStopped("reach", f"the fingertip is {path_err * 100:.1f} cm off its path; the base stopped")
            correction[:] += KI * (target - actual)
            size = float(np.linalg.norm(correction))
            if size > MAX_CORRECTION_M:
                correction[:] *= MAX_CORRECTION_M / size
            sol = kin.solve(man.tip, target + correction, names, {**state, **seed}, approach=axis0, close=close0, iters=IK_ITERS,
                            w_rot=W_ROT, rot_tol=ROT_TOL_RAD)
            w2 = time.perf_counter()
            stats["max_ik_error_m"] = max(stats["max_ik_error_m"], sol.error_m)
            if sol.error_m > REACH_TOL_M or (sol.tilt_deg or 0.0) > TILT_TOL_DEG:
                raise AssistStopped("reach", f"the {man.side} arm cannot keep the fingertip on its path from here "
                              f"(off by {sol.error_m * 100:.1f} cm, fingers turned {sol.tilt_deg or 0.0:.0f} deg): "
                              f"it is at the edge of its reach; the base stopped")
            q_next = dict(sol.q)
            nudge = view.null_step() if view is not None else None  # kin holds the solution state
            if nudge:
                for n, dv in nudge.items():
                    kin.d.qpos[kin.m.jnt_qposadr[kin._jid(n)]] += dv
                if clearance.problem() is None and clearance.last_min >= clearance.margin + NUDGE_ROOM_M:
                    q_next = {n: v + nudge.get(n, 0.0) for n, v in sol.q.items()}
                else:  # the swing would bring the arm near the body: keep the plain solution
                    kin.set_state({**state, **sol.q})
                    nudge = None
            stats["view_moving"] = bool(nudge)
            problem = clearance.problem()  # kin holds the state about to be commanded
            if problem:
                raise AssistStopped("body", f"{problem}; the base stopped")
            stats["min_self_clearance_m"] = min(stats["min_self_clearance_m"], clearance.last_min)
        w3 = time.perf_counter()
        goal = np.array([q_next.get(n, state[n]) for n in all_names])
        limit = MAX_JOINT_RADPS * dt
        cmd = last_cmd + np.clip(goal - last_cmd, -limit, limit)
        reason = arm.servo(cmd.tolist())
        if reason:
            raise AssistStopped("arm", f"the {man.side} arm stopped ({reason}); the base stopped")
        last_cmd[:] = cmd
        seed.update(q_next)
        stats["steps"] += 1
        w4 = time.perf_counter()
        for k, a, b in (("state", w0, w1), ("ik", w1, w2), ("clearance", w2, w3), ("servo", w3, w4)):
            timing[k] += b - a
        timing["step_max"] = max(timing["step_max"], w4 - w0)
        if log is not None:
            log({"t": round(now - t_start, 3), "target": target.round(4).tolist(), "actual": actual.round(4).tolist(),
                 "path_error_m": round(path_err, 4), "ik_error_m": round(sol.error_m, 4)})

    def assisted() -> None:
        tick()
        if clock.now() - last_step[0] >= PERIOD_S:
            step()

    step()  # the first step checks reach and clearance before the base moves at all
    if view is not None:  # swing the elbow out of the camera's view before the base starts
        t_end = clock.now() + PREADJUST_S
        while clock.now() < t_end and stats.get("view_moving"):
            tick()
            clock.sleep(PERIOD_S)
            step()
    try:
        if distance_m:
            base.move(distance_m, speed_mps, assisted)
        else:  # turn_in_place: a base must not drive on to free a stuck turn with a hand held out
            getattr(base, "turn_in_place", base.turn)(turn_rad, turn_radps, assisted)
    except Exception:
        base.halt()
        raise
    t_end = clock.now() + SETTLE_S
    while clock.now() < t_end:  # let the arm catch up with the last odometry
        tick()
        clock.sleep(PERIOD_S)
        step()

    state = man.state()
    with kin.lock:  # Kinematics.lock
        kin.set_state(state)
        tip = kin.site(man.tip)
        view_score = None if view is None else round(_view_score(view, kin, state), 2)
    p = base.pose()
    final = desired(p)
    return {"mode": mode, "base_moved_m": round(math.hypot(p.x - p0.x, p.y - p0.y), 3),
            "base_turned_deg": round(math.degrees(_wrap(p.yaw - p0.yaw)), 1),
            "tip_start": [round(float(v), 3) for v in tip0], "tip_end": [round(float(v), 3) for v in tip],
            "tip_moved_m": round(float(np.linalg.norm(tip - tip0)), 3),
            "final_path_error_cm": round(float(np.linalg.norm(tip - final)) * 100, 1),
            "max_path_error_cm": round(stats["max_path_error_m"] * 100, 1),
            "min_self_clearance_cm": round(stats["min_self_clearance_m"] * 100, 1), "steps": stats["steps"],
            "tip_correction_cm": [round(float(v) * 100, 1) for v in correction],
            "head_view_blocked": None if view is None else {"start": round(view_score0, 2), "end": view_score},
            "loop_hz": round(stats["steps"] / max(1e-6, time.perf_counter() - wall0), 1),
            "step_ms": {k: round(v / max(1, stats["steps"]) * 1000, 1) for k, v in timing.items() if k != "step_max"}
            | {"max": round(timing["step_max"] * 1000, 1)}}


def _view_score(view, kin, state) -> float:
    kin.set_state(state)
    return view.score()


def _hand_axes(kin, site: str) -> tuple:
    """The fingertip site's finger (x) and closing (y) directions in the world; both are held, so the hand cannot roll
    out of the plane the fingers close in."""
    import mujoco
    mujoco.mj_kinematics(kin.m, kin.d)
    sid = mujoco.mj_name2id(kin.m, mujoco.mjtObj.mjOBJ_SITE, site)
    R = kin.d.site_xmat[sid].reshape(3, 3)
    return R[:, 0].copy(), R[:, 1].copy()


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi
