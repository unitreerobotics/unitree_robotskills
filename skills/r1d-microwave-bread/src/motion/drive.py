"""Simple driving for a differential base. Safety rule: the base stays still while an arm is extended."""
from __future__ import annotations

import math
from typing import List, Optional

from robot.hal import Robot, Tick


TIP_BELOW_TCP_M = 0.02  # most the fingertip reaches below the tool point (m)
RAISED = ("front",)     # postures that clear the floor at the lowest lift
OVERSHOOT_MIN_M = 0.015     # drive_to: overshoot past the goal that is backed out (m)
OVERSHOOT_SPEED_MPS = 0.05  # backing-out speed, slow because the base stops late (m/s)


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _in_known_posture(robot: Robot, name: str, arm, tol: float = 0.3) -> bool:
    """Whether the arm is near a named retracted posture (the test used without a kinematic model)."""
    return _known_posture(robot, name, arm, tol) is not None


def _known_posture(robot: Robot, name: str, arm, tol: float = 0.3) -> Optional[str]:
    """The named posture whose shoulder and elbow joints (the first four, which decide the reach) the arm is within
    tol rad of, or None."""
    postures = robot.profile.get("postures") or {}
    q = arm.q()
    for key in ("rest", "tuck", *RAISED):
        target = (postures.get(key) or {}).get(name)
        if target and all(abs(a - b) <= tol for a, b in zip(q[:4], target[:4], strict=False)):
            return key
    return None


_NO_MODEL = object()


def _tcp(arm):
    """The arm's tool point in the world, None if the arm has none, or _NO_MODEL without a kinematic model."""
    tcp = getattr(arm, "tcp_world", None)
    if tcp is None:
        return None
    try:
        return tcp()
    except RuntimeError:
        return _NO_MODEL


def extended_arms(robot: Robot, radius: Optional[float] = None) -> List[str]:
    """Arms whose hand is farther than the retracted radius (m) from the base centre, or, without a kinematic model,
    not near a known retracted posture: the base must not drive while any is listed."""
    radius = float(robot.profile.get("safety.arm.retracted_radius_m", 0.55)) if radius is None else float(radius)
    p = robot.base.pose() if robot.base is not None else None
    out = []
    for name, arm in robot.arms.items():
        xyz = _tcp(arm)
        if xyz is None:
            continue
        if xyz is _NO_MODEL:
            if not _in_known_posture(robot, name, arm):
                out.append(name)
        elif p is not None and math.hypot(xyz[0] - p.x, xyz[1] - p.y) > radius:
            out.append(name)
    return out


def lift_floor_problem(robot: Robot, height_m: float) -> Optional[str]:
    """Why lowering the lift to height_m (m) would put a hand on the floor, or None; each hand drops with the lift."""
    if robot.lift is None:
        return None
    drop = robot.lift.height() - height_m
    if drop <= 0:
        return None
    margin = float(robot.profile.get("safety.floor_margin_m", 0.03))
    for name, arm in robot.arms.items():
        xyz = _tcp(arm)
        if xyz is None:
            continue
        if xyz is _NO_MODEL:  # without kinematics, use only measured named postures to relax the lift floor
            floor = float(robot.profile.get("safety.min_lift_without_kinematics_m", 0.15))
            posture = _known_posture(robot, name, arm)
            if posture in RAISED:   # not rest: arms hanging at rest reach the floor below about 0.14 m of lift
                floor = float(robot.profile.get(f"safety.min_lift_{posture}_without_kinematics_m", 0.0))
            if height_m < floor:
                return f"without a kinematic model and a verified safe posture, the lift stays at or above {floor} m to limit hand-floor contact"
            continue
        if xyz[2] - drop < margin + TIP_BELOW_TCP_M:
            return (f"lowering to {height_m} m would put the {name} hand on the floor; first move that arm up, for example "
                    f"move_to_posture('{RAISED[0]}'), which clears the floor even with the lift at 0 (the tuck posture does not)")
    return None


def drive_to(robot: Robot, x: float, y: float, yaw: float, tick: Tick, speed: float = 0.25, turn_rate: float = 0.35) -> float:
    """Turn toward (x, y), drive straight there and turn to yaw (rad), for a base without its own go_to; returns how far
    (m) it backed out an overshoot (a leg that ends short is left: something held it)."""
    base = robot.base
    busy = extended_arms(robot)
    if busy:
        raise RuntimeError(f"base locked: arm {busy} is extended")
    p = base.pose()
    dist = math.hypot(x - p.x, y - p.y)
    backed = 0.0
    if dist > 0.01:
        heading = math.atan2(y - p.y, x - p.x)
        base.turn(wrap(heading - p.yaw), turn_rate, tick)
        p = base.pose()
        base.move(math.hypot(x - p.x, y - p.y), speed, tick)
        p = base.pose()
        past = -((x - p.x) * math.cos(p.yaw) + (y - p.y) * math.sin(p.yaw))
        if past > OVERSHOOT_MIN_M:
            base.move(-past, min(speed, OVERSHOOT_SPEED_MPS), tick)
            backed = past
    p = base.pose()
    base.turn(wrap(yaw - p.yaw), turn_rate, tick)
    return backed
