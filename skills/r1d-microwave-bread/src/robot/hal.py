"""Robot abstraction layer: the parts a robot may have; a model implements only those it physically has.

Every blocking motion calls `tick` once per control cycle; tick raises on a stop, and the part must then halt.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Protocol, Sequence, Set, Tuple, runtime_checkable

import numpy as np

from robot.clock import Clock

Tick = Callable[[], None]


class Blocked(RuntimeError):
    """A motion stopped because the robot physically ran into something."""


class TooClose(RuntimeError):
    """A motion was refused or cut short: an arm would have come too close to the robot's own body. Nothing was hit."""


class LinkFault(RuntimeError):
    """The low-level link dropped (stale feedback, mode change); nothing was hit and the vendor controller holds on."""


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass
class CameraFrame:
    rgb: np.ndarray  # HxWx3 uint8
    depth_m: Optional[np.ndarray] = None  # unused on this robot
    K: Optional[np.ndarray] = None
    T_world_cam: Optional[np.ndarray] = None
    meta: Dict = field(default_factory=dict)
    dist: Optional[Dict] = None  # distortion model; see perception/frames.py undistort_point


@dataclass
class ArmMotion:
    q: List[float]
    reason: str  # "reached", "contact", or "tracking_error"
    contact_force_n: float = 0.0
    detail: str = ""


@dataclass
class GripState:
    opening: float  # m for a gripper, 0 to 1 for a hand
    force_n: float = 0.0
    fault: Optional[str] = None  # set while the motor is in fault protection and ignores commands
    temp_c: Optional[float] = None  # hottest motor temperature, if reported (deg C)
    commanded: Optional[float] = None  # last commanded opening (units as `opening`), None if unknown


@runtime_checkable
class Base(Protocol):
    def pose(self) -> Optional[Pose2D]: ...
    def move(self, distance_m: float, speed_mps: float, tick: Tick) -> None: ...
    def turn(self, angle_rad: float, speed_radps: float, tick: Tick) -> None: ...
    def halt(self) -> None: ...


@runtime_checkable
class Lift(Protocol):
    def height(self) -> float: ...
    def limits(self) -> Tuple[float, float]: ...
    def set_height(self, height_m: float, tick: Tick) -> None: ...


@runtime_checkable
class Torso(Protocol):
    def joints(self) -> Dict[str, float]: ...
    def limits(self) -> Dict[str, Tuple[float, float]]: ...
    def set_joints(self, targets: Dict[str, float], tick: Tick) -> None: ...


@runtime_checkable
class Head(Protocol):
    def joints(self) -> Dict[str, float]: ...
    def limits(self) -> Dict[str, Tuple[float, float]]: ...
    def set_joints(self, targets: Dict[str, float], tick: Tick) -> None: ...


@runtime_checkable
class Arm(Protocol):
    name: str

    def joint_names(self) -> List[str]: ...
    def q(self) -> List[float]: ...
    def limits(self) -> List[Tuple[float, float]]: ...

    def move_joints(self, q_target: Sequence[float], duration_s: float, tick: Tick,
                    force_limit_n: Optional[float] = None, waist_yaw: Optional[float] = None) -> ArmMotion:
        """Interpolate to q_target (rad), the waist to waist_yaw in the same motion; stop early on contact above
        force_limit_n."""
        ...

    def servo(self, q_target: Sequence[float]) -> Optional[str]:
        """Set joint targets now, for a caller streaming small steps; returns why the arm stopped (it holds) or None."""
        ...


@runtime_checkable
class EndEffector(Protocol):
    name: str
    kind: str  # "gripper" or "hand"

    def state(self) -> GripState: ...
    def set_opening(self, opening: float, force_limit_n: float, tick: Tick) -> GripState: ...


@runtime_checkable
class Cameras(Protocol):
    def names(self) -> List[str]: ...
    def capture(self, name: str) -> CameraFrame: ...


@dataclass
class Robot:
    model: str
    clock: Clock
    profile: "object"
    base: Optional[Base] = None
    lift: Optional[Lift] = None
    torso: Optional[Torso] = None
    head: Optional[Head] = None
    arms: Dict[str, Arm] = field(default_factory=dict)
    effectors: Dict[str, EndEffector] = field(default_factory=dict)
    cameras: Optional[Cameras] = None
    backend: str = "unknown"
    kinematics: Optional[object] = None  # enables the arm tools in space
    closers: List[Callable[[], None]] = field(default_factory=list)  # run on shutdown, newest last

    def close(self) -> None:
        for fn in self.closers:
            try:
                fn()
            except Exception:
                pass

    def capabilities_extra(self) -> Set[str]:
        return {"arm_space"} if self.kinematics is not None and self.arms and self.base is not None else set()

    def capabilities(self) -> Set[str]:
        caps = set()
        for part in ("base", "lift", "torso", "head", "cameras"):
            if getattr(self, part) is not None:
                caps.add(part)
        if self.arms:
            caps.add("arm")
        kinds = {e.kind for e in self.effectors.values()}
        caps |= kinds
        return caps | self.capabilities_extra()
