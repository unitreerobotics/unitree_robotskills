"""Tests of steps/sequence.py with the steps stubbed: step order, the heating wait and how results are reported."""
from types import SimpleNamespace

import pytest

from steps import sequence
from steps.runtime import Fail, Outcome
from robot.clock import ManualClock


class Box:
    """What sequence.run and SkillContext read of the toolbox."""

    def __init__(self):
        self.clock = ManualClock()
        self.memory = {}
        self.stops = 0
        self.world = None
        self.robot = SimpleNamespace(model="r1d", backend="fake", cameras=None, profile={})
        self.logged = []

    def log(self, entry):
        self.logged.append(entry)


@pytest.fixture
def box(monkeypatch):
    def ok(ctx, pixels):
        return Outcome.success(pixels=pixels)
    steps = [sequence.Step(s.n, s.skill, s.title, s.limit_s, ok) for s in sequence.STEPS]
    monkeypatch.setattr(sequence, "STEPS", steps)
    return Box()


def test_steps_run_in_order(box):
    assert sequence.run(box, 2)["reason"] == "out_of_order"
    assert sequence.run(box, 0)["reason"] == "bad_step"
    assert sequence.run(box, 10)["reason"] == "bad_step"
    for n in range(1, 10):
        out = sequence.run(box, n)
        assert out["ok"] and out["steps_done"] == n
    assert "next" not in out
    assert sequence.run(box, 3)["ok"]                 # a step done may run again
    assert sequence.progress(box.memory) == 3          # and the progress goes back to it
    assert sequence.run(box, 5)["reason"] == "out_of_order"


def test_failure_keeps_progress(box, monkeypatch):
    def fails(ctx, pixels):
        raise Fail("no_surface", "met no glass", tip_ahead_m=0.4012345)
    sequence.STEPS[0] = sequence.Step(1, "open-microwave-door", "t", 10.0, fails)
    out = sequence.run(box, 1)
    assert not out["ok"] and out["reason"] == "no_surface" and out["why"] == "met no glass"
    assert out["evidence"]["tip_ahead_m"] == 0.401
    assert out["steps_done"] == 0
    assert [e["event"] for e in box.logged] == ["step_begin", "step_end"]


def test_stop_during_a_step(box):
    def stopped(ctx, pixels):
        box.stops += 1
        ctx.check()
    sequence.STEPS[0] = sequence.Step(1, "open-microwave-door", "t", 10.0, stopped)
    out = sequence.run(box, 1)
    assert not out["ok"] and out["reason"] == "stopped"


def test_pixels_reach_the_microwave_or_the_plate():
    assert sequence._microwave_px(None) is None
    assert sequence._microwave_px({"plate": [1, 2]}) is None
    assert sequence._microwave_px({"plate": [1, 2], "front_top_left": [3, 4]}) == {"front_top_left": [3, 4]}


def test_heating_wait(monkeypatch):
    box = Box()
    monkeypatch.setattr(sequence, "_open", lambda ctx, pixels: Outcome.success())
    box.memory["heat_started"] = 0.0
    box.clock.sleep(15.0)                              # the agent looked around for 15 s after step 5
    ctx = sequence.SkillContext(box, "open-microwave-door", limit_s=500.0)
    out = sequence._open_after_heating(ctx, None)
    assert out.ok and out.evidence["waited_s"] == 45.0
    assert box.clock.now() == pytest.approx(60.0)


def test_heating_wait_stops(monkeypatch):
    box = Box()
    monkeypatch.setattr(sequence, "_open", lambda ctx, pixels: Outcome.success())
    box.memory["heat_started"] = 0.0
    sleep = box.clock.sleep

    def stop_at_20(seconds):
        sleep(seconds)
        if box.clock.now() >= 20.0:
            box.stops = 1
    box.clock.sleep = stop_at_20
    ctx = sequence.SkillContext(box, "open-microwave-door", limit_s=500.0)
    with pytest.raises(sequence.Cancelled):
        sequence._open_after_heating(ctx, None)
    assert box.clock.now() <= 21.0                      # stopped within a slice, not after the whole minute
