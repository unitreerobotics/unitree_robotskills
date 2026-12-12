"""Tests of motion/toolbox.py on the fake R1-D: what each tool does, what it refuses, and that a stop gets through."""
import json
import math

import numpy as np
import pytest

from fake_robot import make_fake
from motion import results as R
from motion.toolbox import ToolBox

JPEG = b"\xff\xd8"


@pytest.fixture
def robot():
    return make_fake()


@pytest.fixture
def box(robot, tmp_path):
    return ToolBox(robot, robot.clock, log_path=tmp_path / "log.jsonl")


def pose(robot):
    p = robot.base.pose()
    return p.x, p.y, p.yaw


def test_observe_gives_a_head_frame(box):
    res = box.observe()
    assert res.ok and res.images[0].startswith(JPEG)
    assert res.measured["camera"] == "head" and res.measured["image_size"] == [544, 448]
    assert res.measured["pose"] == {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}
    assert res.measured["up_in_image_deg"] == pytest.approx(0.0, abs=0.1)
    assert box._check_frame(res.frame_id) is None
    assert box.frames.get(res.frame_id).T_world_cam is not None
    assert box.observe("main").measured["camera"] == "head"
    assert box.observe("left_wrist").code == R.BAD_ARGS


def test_move_and_turn_drive_the_odometry(box, robot):
    first = box.observe().frame_id
    res = box.move(0.5)
    assert res.ok and res.images[0].startswith(JPEG) and res.frame_id     # the head image after stopping
    assert pose(robot) == pytest.approx((0.5, 0.0, 0.0), abs=1e-6)
    assert box._check_frame(first).code == R.STALE_FRAME                  # taken before the robot moved
    assert box._check_frame(res.frame_id) is None
    assert box.turn(90.0).ok
    assert box.move(distance_m=-0.2, speed_mps=0.1).ok
    assert pose(robot) == pytest.approx((0.5, -0.2, math.pi / 2), abs=1e-6)
    assert box.world.path_m == pytest.approx(0.7, abs=1e-6)
    assert box.world.turned_rad == pytest.approx(math.pi / 2, abs=1e-6)


def test_go_to_drives_to_a_pose(box, robot):
    assert box.go_to(0.4, 0.3, 90.0).ok
    assert pose(robot) == pytest.approx((0.4, 0.3, math.pi / 2), abs=1e-3)


def test_base_limits(box, robot):
    assert box.move(0.5, speed_mps=0.5).code == R.NEEDS_CONFIRMATION
    assert box.move(2.0).code == R.LIMIT
    assert box.turn(30.0, speed_deg_s=60.0).code == R.NEEDS_CONFIRMATION
    assert box.move(0.0, speed_mps=0.0).code == R.BAD_ARGS
    assert pose(robot) == (0.0, 0.0, 0.0)


def test_the_worktop_behind_cuts_a_backward_leg(box, robot):
    # Microwave 1 m ahead: the worktop behind lies the scene's aisle width back from the worktop's front edge.
    box.world.put("microwave", "microwave", (1.0, 0.0, 0.0), yaw=0.0)
    behind = box._behind()
    room = box._clearance(behind, 0.0, 0.0, [0.0])
    res = box.move(-1.0)
    assert res.ok and "drove" in res.reasons[0]
    driven = -pose(robot)[0]
    assert 0.0 < driven < room
    assert box.move(-0.2).code == R.LIMIT
    assert box.move(0.3).ok                                               # away from it: not held back


def test_stop_ends_the_motion_and_counts(box, robot):
    stops = box.stops
    robot.base.during = lambda: box.stop() if pose(robot)[0] > 0.1 else None
    res = box.move(0.5)
    assert res.code == R.STOPPED
    assert box.stops == stops + 1
    assert 0.1 < pose(robot)[0] < 0.5 and robot.base.halts >= 1
    robot.base.during = None
    assert box.move(0.1).ok                                               # a stop ends that motion, not the next
    assert box.stop().ok and box.stops == stops + 2


def test_set_lift(box, robot):
    assert box.set_lift(0.45).ok and robot.lift.height() == 0.45
    assert box.set_lift(1.2).code == R.LIMIT
    assert box.set_lift(0.0).code == R.LIMIT          # the hanging hands would reach the floor
    assert robot.lift.height() == 0.45


def test_move_to_posture(box, robot):
    res = box.move_to_posture("ready", arm="right")
    assert res.ok
    assert robot.arms["right"].q() == pytest.approx(robot.profile.get("postures.ready")["right"])
    assert robot.arms["left"].q() == pytest.approx(robot.profile.get("postures.rest")["left"])
    assert box.move_to_posture("wave", arm="right").code == R.BAD_ARGS
    assert box.move(0.2).code == R.LIMIT              # the base stays still with a hand out


def test_set_gripper(box, robot):
    res = box.set_gripper(0.06, effector="left")
    assert res.ok and res.measured["opening"] == pytest.approx(0.06)
    robot.effectors["right"].blocked_at = 0.004
    assert box.set_gripper(0.0, effector="right").measured["opening"] == pytest.approx(0.004)
    both = box.set_gripper(0.05, effector="both")
    assert both.ok and set(both.measured) == {"left", "right"}
    assert box.set_gripper(0.05, effector="middle").code == R.BAD_ARGS


def test_plan_and_execute_reach_the_point(box, robot):
    assert box.move_to_posture("ready", arm="right").ok
    target = np.array(box.hand_state()["right"]["tip_world"]) + [0.05, 0.0, -0.03]
    plan = box.plan_hand_move(*target.tolist(), arm="right")
    assert plan.ok, plan.reasons
    res = box.execute_plan(plan.measured["plan_id"])
    assert res.ok and res.images[0].startswith(JPEG)
    assert np.linalg.norm(box._manipulator("right").tip_world() - target) < 0.015
    assert box.execute_plan(plan.measured["plan_id"]).code == R.BAD_ARGS   # a plan runs once
    # A plan is for the body as it stood: anything that moves the body since makes it stale.
    again = box.plan_hand_move(*(target + [0.0, 0.0, 0.03]).tolist(), arm="right")
    assert box.set_lift(0.36).ok
    assert box.execute_plan(again.measured["plan_id"]).code == R.STALE_FRAME
    assert box.plan_hand_move(3.0, 0.0, 0.9, arm="right").code == R.UNREACHABLE
    assert box.plan_hand_move(0.4, -0.2, 0.02, arm="right").code == R.LIMIT   # too near the floor for a free move


def test_get_status(box, robot):
    res = box.get_status()
    m = res.measured
    assert res.ok and m["model"] == "r1d" and m["busy"] is None
    assert m["pose"] == {"x": 0.0, "y": 0.0, "yaw_deg": 0.0} and m["lift_m"] == 0.33
    assert set(m["arms_q"]) == set(m["effectors"]) == set(m["hands"]) == {"left", "right"}
    assert "holding" not in m["hands"]["right"]
    robot.effectors["right"].blocked_at = 0.004
    box.set_gripper(0.0, effector="right")
    box.memory["plate_hold"] = {"arm": "right"}
    assert box.get_status().measured["hands"]["right"]["holding"] == "plate"


def test_every_call_is_logged(box, tmp_path):
    box.observe()
    box.move(0.1)
    lines = [json.loads(s) for s in (tmp_path / "log.jsonl").read_text().splitlines()]
    assert [e["tool"] for e in lines if e.get("event") == "tool"] == ["observe", "move"]


def test_steps_can_call_every_tool(box):
    from steps.runtime import TOOLS
    assert all(callable(getattr(box, name, None)) for name in TOOLS)
