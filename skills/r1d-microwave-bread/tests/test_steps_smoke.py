"""Each step, run on the fake R1-D with the image fits stubbed, ends in success or a named failure, never a crash."""
import numpy as np
import pytest

from steps import scene as known
from steps import sequence
from fake_robot import make_fake
from perception import measure
from motion.toolbox import ToolBox

MICROWAVE_AT = (1.0, 0.15, 0.0)    # microwave pose: front 1.0 m ahead, where SKILL.md parks the base


@pytest.fixture
def box(monkeypatch, tmp_path):
    robot = make_fake()
    box = ToolBox(robot, robot.clock, log_path=tmp_path / "log.jsonl")

    def microwave(ctx, pixels=None):
        ctx.world.put("microwave", "microwave", (MICROWAVE_AT[0], MICROWAVE_AT[1], 0.0), yaw=MICROWAVE_AT[2],
                      source="head", err_m=0.01)
        return MICROWAVE_AT

    def plate(ctx, pixels=None, support_z=None):
        sc = known.load()
        z = sc.worktop_z if support_z is None else support_z
        centre = np.asarray(known.to_world(MICROWAVE_AT, [sc.microwave.worktop_front_x + 0.15, sc.microwave.right - 0.2, z]))
        ctx.world.put("plate", "plate", centre, size={"radius": sc.plate_radius}, source="head", err_m=0.01,
                      extra={"support_z": z})
        return centre

    def held_plate(ctx, arm, centre, ahead_m):
        raise sequence.Fail("not_found", "the fake shows no plate")

    monkeypatch.setattr(measure, "microwave", microwave)
    monkeypatch.setattr(measure, "door_deg", lambda ctx, at: 0.0)
    monkeypatch.setattr(measure, "plate", plate)
    monkeypatch.setattr(measure, "held_plate", held_plate)
    return box


@pytest.mark.parametrize("n", range(1, 10))
def test_step_ends_without_crashing(box, n):
    box.memory["steps_done"] = n - 1
    out = sequence.run(box, n)          # anything but Fail/Cancelled inside a step would raise here
    assert out["step"] == n and isinstance(out["ok"], bool)
    assert out["ok"] or out["reason"]
    if n in (1, 2, 6):
        # from where SKILL.md parks the base, the step gets to its stance: the worktop behind leaves room to turn
        assert not out["reason"].startswith(("go_to", "stance", "no_room", "turn_stuck")), out
