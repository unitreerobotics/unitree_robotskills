"""The scene's measured lengths (config/scene.yaml) and the microwave geometry that follows from them.

Microwave frame: x into it, y to the left seen from in front, origin on the floor below the middle of its front.
"""
from __future__ import annotations

import math
from functools import lru_cache
from typing import Any, Dict, List, Sequence, Tuple

import numpy as np

from robot.config import load as load_config

Pose = Tuple[float, float, float]


@lru_cache(maxsize=4)
def load(name: str = "microwave_worktop") -> "Scene":
    return Scene(_section(name))


@lru_cache(maxsize=4)
def load_table(name: str = "dining_table") -> "Table":
    """Load the dining table the plate is set down on."""
    return Table(_section(name))


def _section(name: str) -> Dict[str, Any]:
    data = load_config("scene").get(name)
    if data is None:
        raise ValueError(f"config/scene.yaml has no section {name!r}")
    return data


class Table:
    """The dining table: only its top's height is known, as its glass is transparent."""

    def __init__(self, data: Dict[str, Any]):
        self.measured: Dict[str, float] = {k: float(v) for k, v in (data.get("measured") or {}).items()}
        self.top_z = self.measured["top_z"]


class Scene:
    def __init__(self, data: Dict[str, Any]):
        self.measured: Dict[str, float] = {k: float(v) for k, v in (data.get("measured") or {}).items()}
        self.estimated: Dict[str, float] = {k: float(v) for k, v in (data.get("estimated") or {}).items()}
        self.microwave = Microwave(self.measured)
        self.plate_radius = self.measured["plate_diameter"] / 2
        self.plate_rim_z = self.measured["worktop_z"] + self.measured["plate_rim_above_worktop"]
        self.worktop_z = self.measured["worktop_z"]

    def carry_blocks(self, door_deg: float) -> List[Tuple[np.ndarray, np.ndarray]]:
        """x-y boxes (lo, hi), microwave frame, the carried plate must keep off: the body and the door at door_deg."""
        mw, d = self.microwave, self.estimated["body_depth"]
        corners = np.array([mw.on_door([x, y], door_deg) for x in (0.0, self.measured["door_thickness"])
                            for y in (mw.door_left, mw.door_right)])
        return [(np.array([0.0, mw.right]), np.array([d, mw.left])), (corners.min(axis=0), corners.max(axis=0))]


def to_world(pose: Sequence[float], p: Sequence[float]) -> np.ndarray:
    """A point of the microwave's frame in the world."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([pose[0] + c * p[0] - s * p[1], pose[1] + s * p[0] + c * p[1], p[2]])


def to_object(pose: Sequence[float], p: Sequence[float]) -> np.ndarray:
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = p[0] - pose[0], p[1] - pose[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, p[2]])


class Microwave:
    """The microwave's geometry in its own frame (m), from the measured lengths."""

    def __init__(self, m: Dict[str, float]):
        w, h = m["body_width"], m["body_height"]
        z0 = m["worktop_z"]
        self.width, self.height = w, h
        self.bottom_z, self.top_z = z0, z0 + h
        self.left, self.right = w / 2, -w / 2                                  # the body's sides
        self.door_left = self.left - m["door_left_to_body_left"]
        self.door_right = self.door_left - m["door_width"]
        self.door_width, self.door_thickness = m["door_width"], m["door_thickness"]
        self.door_bottom_z = self.bottom_z + m["door_from_body_ends"]           # the door's own lower and upper edge
        self.door_top_z = self.door_bottom_z + m["door_height"]
        self.opening_left = self.left - m["opening_left_to_body_left"]
        self.opening_right = self.right + m["opening_right_to_body_right"]
        self.opening_mid = (self.opening_left + self.opening_right) / 2          # the opening is not centred
        self.opening_width = m["opening_width"]
        self.floor_z = m["cavity_floor_z"]
        self.opening_top_z = self.floor_z + m["opening_height"]
        self.opening_x = m["pocket_depth"]                                       # x of the opening's front edge
        self.pocket_floor_z = self.floor_z - m["pocket_step"]
        self.back_x = self.opening_x + m["opening_depth"]
        self.hinge = np.array([m["hinge_behind_face"], self.door_left - m["hinge_from_door_left"]])
        self.bar = np.array([-m["bar_ahead_of_face"], self.door_right + m["bar_from_door_right"]])   # door shut
        self.bar_z = (m["bar_bottom_z"], m["bar_top_z"])
        self.bar_radius = m["bar_diameter"] / 2
        self.stop_deg = m["door_stop_deg"]
        self.worktop_front_x = -m["worktop_front_to_face"]
        # Points of known place that an image can show; the opening's corners show only with the door open.
        ox = self.opening_x
        self.features: Dict[str, np.ndarray] = {
            "front_bottom_left": np.array([0.0, self.left, self.bottom_z]),
            "front_bottom_right": np.array([0.0, self.right, self.bottom_z]),
            "front_top_left": np.array([0.0, self.left, self.top_z]),
            "front_top_right": np.array([0.0, self.right, self.top_z]),
            "opening_bottom_left": np.array([ox, self.opening_left, self.floor_z]),
            "opening_bottom_right": np.array([ox, self.opening_right, self.floor_z]),
            "opening_top_left": np.array([ox, self.opening_left, self.opening_top_z]),
            "opening_top_right": np.array([ox, self.opening_right, self.opening_top_z]),
            "bar_bottom": np.array([self.bar[0], self.bar[1], self.bar_z[0]]),
            "bar_top": np.array([self.bar[0], self.bar[1], self.bar_z[1]]),
        }

    # ---- the door ------------------------------------------------------------------------------
    def on_door(self, closed_xy: Sequence[float], door_deg: float) -> np.ndarray:
        """Where the door point at closed_xy (door shut) lies with the door open door_deg; x-y, microwave frame."""
        a = -math.radians(door_deg)  # clockwise seen from above
        v = np.asarray(closed_xy, float) - self.hinge
        return self.hinge + np.array([math.cos(a) * v[0] - math.sin(a) * v[1], math.sin(a) * v[0] + math.cos(a) * v[1]])

    def bar_at(self, door_deg: float = 0.0) -> np.ndarray:
        return self.on_door(self.bar, door_deg)

    def door_angle_of(self, xy: Sequence[float], closed_xy: Sequence[float]) -> float:
        """How far open the door is (degrees) when the point that is at closed_xy with the door shut is at xy."""
        v0 = np.asarray(closed_xy, float) - self.hinge
        v = np.asarray(xy, float) - self.hinge
        return math.degrees((math.atan2(v0[1], v0[0]) - math.atan2(v[1], v[0]) + math.pi) % (2 * math.pi) - math.pi)

    @property
    def bar_radius_from_hinge(self) -> float:
        return float(np.linalg.norm(self.bar - self.hinge))
