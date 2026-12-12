"""The lift's floor when the arms' kinematics are unavailable (motion/drive.py lift_floor_problem): a posture that
relaxes it must keep the fingertips off the floor at the relaxed height, by the R1-D's own model."""
import itertools
import math

import numpy as np
import pytest

from fake_robot import make_fake
from motion.drive import RAISED, TIP_BELOW_TCP_M, lift_floor_problem


def _no_model(robot):
    def raise_():
        raise RuntimeError("no kinematic model attached")
    for arm in robot.arms.values():
        arm.tcp_world = raise_


@pytest.mark.parametrize("posture", ["rest", "tuck", "ready", *RAISED])
def test_the_floor_keeps_the_fingertips_up(posture):
    """With both arms in a posture, the lowest lift the fallback allows keeps the tool point margin + TIP_BELOW_TCP_M
    above the floor, by forward kinematics."""
    robot = make_fake()
    margin = float(robot.profile.get("safety.floor_margin_m", 0.03))
    for side, arm in robot.arms.items():
        arm._q = list(robot.profile.get(f"postures.{posture}")[side])
    _no_model(robot)
    lowest = next((h / 1000 for h in range(0, 840) if lift_floor_problem(robot, h / 1000) is None), None)
    assert lowest is not None
    robot = make_fake()
    robot.lift._h = lowest
    for side, arm in robot.arms.items():
        arm._q = list(robot.profile.get(f"postures.{posture}")[side])
        assert float(arm.tcp_world()[2]) >= margin + TIP_BELOW_TCP_M - 1e-6, (posture, side, lowest)


def test_front_floor_covers_the_tolerance():
    """Without kinematics an arm counts as front when its first four joints are within 0.3 rad of it, whatever the
    wrist: at the front floor every such arm keeps the tool point margin + TIP_BELOW_TCP_M above the floor."""
    robot = make_fake()
    need = float(robot.profile.get("safety.floor_margin_m", 0.03)) + TIP_BELOW_TCP_M
    robot.lift._h = float(robot.profile.get("safety.min_lift_front_without_kinematics_m"))
    for side, arm in robot.arms.items():
        q0, lim = robot.profile.get("postures.front")[side], arm.limits()
        worst = math.inf
        for d in itertools.product((-0.3, -0.15, 0.0, 0.15, 0.3), repeat=4):
            for w in itertools.product(*(np.linspace(*lim[k], 5) for k in (4, 5, 6))):
                arm._q = [min(max(q0[k] + d[k], lim[k][0]), lim[k][1]) for k in range(4)] + list(w)
                worst = min(worst, float(arm.tcp_world()[2]))
        assert worst >= need, (side, worst)


def test_rest_is_held_up():
    """Arms hanging at rest: lowering the lift to 0.05 m without kinematics is refused."""
    robot = make_fake()
    for side, arm in robot.arms.items():
        arm._q = list(robot.profile.get("postures.rest")[side])
    _no_model(robot)
    assert lift_floor_problem(robot, 0.05) is not None
