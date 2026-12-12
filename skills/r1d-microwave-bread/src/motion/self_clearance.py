"""Whole-arm clearance to the rest of the robot, from a copy of the kinematic model in which only one arm collides
with the body, so one mj_collision call (each MuJoCo call gives up the interpreter lock) measures every arm link."""
from __future__ import annotations

import copy
from typing import Dict, Optional, Sequence, Tuple

import mujoco
import numpy as np

# Pairs that touch in every posture: the shoulder links sit on the waist.
STRUCTURAL = (("shoulder_pitch", "waist_yaw_link"), ("shoulder_roll", "waist_yaw_link"))
MARGIN_M = 0.01      # closest an arm link may come to the robot's own body (m)
SLACK_M = 0.005      # how much closer a pair already inside MARGIN_M at the start may come (m)
DETECT_M = 0.05      # pairs within this are measured, farther ones count as clear (m)
_ARM_BIT, _REST_BIT = 4, 4


class SelfClearance:
    def __init__(self, kin, side: str, margin_m: float = MARGIN_M, structural=STRUCTURAL, skip: Sequence[str] = ()):
        """Copy kin's model so only this side's arm collides with the body, leaving out the structural pairs (part of an
        arm body's name, other body) and bodies whose names start with a skip prefix."""
        self.kin, self.side, self.margin, self.structural = kin, side, margin_m, tuple(structural)
        m = copy.deepcopy(kin.m)
        self.m, self.d = m, mujoco.MjData(m)
        self.body = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
        m.body_contype[:] = 0
        m.body_conaffinity[:] = 0
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            if not (m.geom_contype[g] or m.geom_conaffinity[g]):
                continue
            arm = self.body[b].startswith(f"{side}_")
            if not arm and self.body[b].startswith(tuple(skip)):
                m.geom_contype[g] = m.geom_conaffinity[g] = 0
                continue
            m.geom_contype[g], m.geom_conaffinity[g] = (_ARM_BIT, 0) if arm else (0, _REST_BIT)
            m.geom_margin[g] = DETECT_M
            m.body_contype[b] |= m.geom_contype[g]
            m.body_conaffinity[b] |= m.geom_conaffinity[g]
            if hasattr(m, "body_margin"):
                m.body_margin[b] = max(float(m.body_margin[b]), DETECT_M)
        self.baseline: Dict[Tuple[str, str], float] = {}
        self.last_min = float("inf")

    def distances(self) -> Dict[Tuple[str, str], float]:
        """(arm body, other body) -> distance in meters, for the pairs within DETECT_M, at the kinematics' state."""
        m, d = self.m, self.d
        d.qpos[:] = self.kin.d.qpos
        mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        out: Dict[Tuple[str, str], float] = {}
        for c in d.contact[:d.ncon]:
            a, b = self.body[int(m.geom_bodyid[c.geom1])], self.body[int(m.geom_bodyid[c.geom2])]
            if not a.startswith(f"{self.side}_"):
                a, b = b, a
            if any(link in a and other == b for link, other in self.structural):
                continue
            out[(a, b)] = min(out.get((a, b), np.inf), float(c.dist))
        return out

    def start(self) -> None:
        """Remember the clearances at a motion's start, so a pair already touching is only kept from closing."""
        self.baseline = self.distances()

    def problem(self) -> Optional[str]:
        """Why the kinematics' current state is too close to the robot's own body, or None; also sets self.last_min."""
        dist = self.distances()
        self.last_min = min(dist.values(), default=DETECT_M)
        worst = None
        for pair, d in dist.items():
            allowed = min(self.margin, self.baseline.get(pair, np.inf) - SLACK_M)
            if d < allowed and (worst is None or d < worst[1]):
                worst = (pair, d)
        if worst is None:
            return None
        (a, b), d = worst
        return f"the {a} would come within {max(0.0, d) * 100:.1f} cm of the robot's {b}"

    def closest(self) -> Tuple[float, Tuple[str, str]]:
        dist = self.distances()
        if not dist:
            return DETECT_M, ("", "")
        pair = min(dist, key=dist.get)
        return dist[pair], pair
