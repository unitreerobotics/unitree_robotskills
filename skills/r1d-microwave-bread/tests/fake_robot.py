"""A kinematic R1-D with no physics, for testing the toolbox without the robot.

Every part reaches its command at once; the arms use the R1-D model, so kinematics work as on the robot.
"""
from __future__ import annotations

import math
from functools import lru_cache
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np
import pytest

from motion.kinematics import Kinematics
from motion.manipulator import robot_joint_state
from robot import assets
from robot.clock import Clock, ManualClock
from robot.config import load_profile
from robot.hal import ArmMotion, CameraFrame, GripState, Pose2D, Robot, Tick
from robot.model import ARM_JOINTS, build_xml

DT = 0.02                     # base control step (s)
WAIST_LIMIT = (-0.6, 0.6)     # the real waist's range, narrower than the URDF's (rad)
HEAD_LIMITS = {"head_pitch": (-0.6, 0.6), "head_yaw": (-2.0, 2.0)}
LIFT_LIMITS = (0.0, 0.84)
CAMERA_W, CAMERA_H = 544, 448
CAMERA_Z, CAMERA_DOWN_DEG = 1.4, 30.0


@lru_cache(maxsize=None)
def _xml() -> str:
    """The R1-D's model from the cached URDF (R1D_ASSETS, see robot/assets.py); a test never fetches it."""
    if not (assets.asset_root() / "unitree_ros").is_dir():
        pytest.skip("the R1-D's URDF is not cached: set R1D_ASSETS, or run robot.assets.ensure_r1d() once")
    return build_xml()


class FakeBase:
    """A base whose odometry is exactly what was commanded; during() runs before each control tick, e.g. to stop."""

    def __init__(self, clock: Clock):
        self.clock = clock
        self._pose = Pose2D(0.0, 0.0, 0.0)
        self.during: Optional[Callable[[], None]] = None
        self.halts = 0

    def pose(self) -> Pose2D:
        return Pose2D(self._pose.x, self._pose.y, self._pose.yaw)

    def _step(self, tick: Tick) -> None:
        if self.during is not None:
            self.during()
        tick()
        self.clock.sleep(DT)

    def move(self, distance_m: float, speed_mps: float, tick: Tick) -> None:
        sign, left = math.copysign(1.0, distance_m), abs(distance_m)
        while left > 1e-9:
            self._step(tick)
            step = min(left, speed_mps * DT)
            self._pose.x += sign * step * math.cos(self._pose.yaw)
            self._pose.y += sign * step * math.sin(self._pose.yaw)
            left -= step

    def turn(self, angle_rad: float, speed_radps: float, tick: Tick) -> None:
        sign, left = math.copysign(1.0, angle_rad), abs(angle_rad)
        while left > 1e-9:
            self._step(tick)
            step = min(left, speed_radps * DT)
            self._pose.yaw = (self._pose.yaw + sign * step + math.pi) % (2 * math.pi) - math.pi
            left -= step

    def halt(self) -> None:
        self.halts += 1


class FakeLift:
    def __init__(self, clock: Clock, height_m: float = 0.33):
        self.clock = clock
        self._h = height_m

    def height(self) -> float:
        return self._h

    def limits(self) -> Tuple[float, float]:
        return LIFT_LIMITS

    def set_height(self, height_m: float, tick: Tick) -> None:
        tick()
        self._h = float(height_m)
        self.clock.sleep(DT)


class FakeJoints:
    """The waist or the head."""

    def __init__(self, clock: Clock, limits: Dict[str, Tuple[float, float]]):
        self.clock = clock
        self._limits = dict(limits)
        self.q = {k: 0.0 for k in limits}

    def joints(self) -> Dict[str, float]:
        return dict(self.q)

    def limits(self) -> Dict[str, Tuple[float, float]]:
        return dict(self._limits)

    def set_joints(self, targets: Dict[str, float], tick: Tick) -> None:
        tick()
        self.q.update({k: float(v) for k, v in targets.items()})
        self.clock.sleep(DT)


class FakeArm:
    """Seven joints that reach their command at once; the tool point by forward kinematics on its own model."""

    def __init__(self, side: str, clock: Clock, fk: Kinematics, torso: FakeJoints, q0: Sequence[float]):
        self.name = self.side = side
        self.clock, self._fk, self._torso = clock, fk, torso
        self._names = [f"{side}_{j}_joint" for j in ARM_JOINTS]
        self._limits = [tuple(float(v) for v in fk.m.jnt_range[fk._jid(n)]) for n in self._names]
        self._q = [float(v) for v in q0]
        self.robot: Optional[Robot] = None   # set by make_fake

    def joint_names(self) -> List[str]:
        return list(self._names)

    def free_joints(self) -> List[str]:
        return list(self._names)

    def q(self) -> List[float]:
        return list(self._q)

    def limits(self) -> List[Tuple[float, float]]:
        return list(self._limits)

    def move_joints(self, q_target: Sequence[float], duration_s: float, tick: Tick,
                    force_limit_n: Optional[float] = None, waist_yaw: Optional[float] = None) -> ArmMotion:
        tick()
        self._q = [float(v) for v in q_target]
        if waist_yaw is not None:
            self._torso.q["waist_yaw"] = float(waist_yaw)
        self.clock.sleep(duration_s)
        return ArmMotion(q=list(self._q), reason="reached")

    def servo(self, q_target: Sequence[float]) -> Optional[str]:
        self._q = [float(v) for v in q_target]
        return None

    def tcp_world(self) -> np.ndarray:
        with self._fk.lock:
            self._fk.set_state(robot_joint_state(self.robot))
            return self._fk.site(f"{self.side}_tcp")


class FakeGripper:
    """A gripper that moves at once; blocked_at stops a close at that opening, as on something held (m)."""
    kind = "gripper"
    MAX_OPENING = 0.082

    def __init__(self, side: str, opening: float = 0.04):
        self.name = side
        self.opening = opening
        self.commanded: Optional[float] = None
        self.blocked_at: Optional[float] = None

    def state(self) -> GripState:
        return GripState(opening=self.opening, commanded=self.commanded)

    def set_opening(self, opening: float, force_limit_n: float, tick: Tick) -> GripState:
        tick()
        self.commanded = max(0.0, min(self.MAX_OPENING, float(opening)))
        self.opening = self.commanded if self.blocked_at is None else max(self.commanded, self.blocked_at)
        return self.state()

    @classmethod
    def together(cls, parts: Sequence["FakeGripper"], opening: float, force_limit_n: float, tick: Tick) -> List[GripState]:
        return [p.set_opening(opening, force_limit_n, tick) for p in parts]


class FakeCameras:
    """The head camera: a plain grey image from CAMERA_Z above the base, looking ahead and CAMERA_DOWN_DEG down."""

    def __init__(self, base: FakeBase):
        self.base = base
        self.shots = 0

    def names(self) -> List[str]:
        return ["head"]

    def capture(self, name: str) -> CameraFrame:
        if name != "head":
            raise ValueError(f"unknown camera {name}")
        self.shots += 1
        p, a = self.base.pose(), math.radians(CAMERA_DOWN_DEG)
        forward = np.array([math.cos(a) * math.cos(p.yaw), math.cos(a) * math.sin(p.yaw), -math.sin(a)])
        right = np.array([math.sin(p.yaw), -math.cos(p.yaw), 0.0])
        T = np.eye(4)
        T[:3, :3] = np.stack([right, np.cross(forward, right), forward], axis=1)
        T[:3, 3] = [p.x, p.y, CAMERA_Z]
        K = np.array([[300.0, 0.0, CAMERA_W / 2], [0.0, 300.0, CAMERA_H / 2], [0.0, 0.0, 1.0]])
        return CameraFrame(rgb=np.full((CAMERA_H, CAMERA_W, 3), 128, np.uint8), K=K, T_world_cam=T)


def make_fake(clock: Optional[Clock] = None) -> Robot:
    """The fake R1-D, standing at the odometry origin with both arms at rest and the lift at 0.33 m."""
    clock = clock or ManualClock()
    profile = load_profile("r1d")
    xml = _xml()
    kin, fk = Kinematics(xml), Kinematics(xml)   # one for planning, one for the arms' tool points, as on the robot
    torso = FakeJoints(clock, {"waist_yaw": WAIST_LIMIT})
    rest = profile.get("postures.rest")
    base = FakeBase(clock)
    arms = {side: FakeArm(side, clock, fk, torso, rest[side]) for side in ("left", "right")}
    robot = Robot(model="r1d", clock=clock, profile=profile, backend="fake", base=base, lift=FakeLift(clock), torso=torso,
                  head=FakeJoints(clock, HEAD_LIMITS), arms=arms,
                  effectors={side: FakeGripper(side) for side in ("left", "right")}, cameras=FakeCameras(base),
                  kinematics=kin)
    for arm in arms.values():
        arm.robot = robot
    return robot
