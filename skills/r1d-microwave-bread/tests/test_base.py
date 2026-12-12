"""Tests of R1dBase (robot/r1d.py) on a simulated base without DDS: odometry, moves and turns."""
import math
from types import SimpleNamespace

import pytest

from robot import r1d


class Sim:
    """Stands in for r1d's `time` (a virtual clock whose sleep runs the base) and for the robot's base feedback."""

    def __init__(self):
        self.t = 1000.0
        self.cmd = (0.0, 0.0, 0.0)
        self.sent = []
        self.x = self.y = self.yaw = self.waist = 0.0
        self.wheel_gain, self.waist_radps, self.drag_radps = 1.0, 0.0, 0.0
        self.lowstate = SimpleNamespace(motor_state=[SimpleNamespace(q=0.0) for _ in range(35)])
        self.fb = r1d.Feedback()
        self.base = None

    def monotonic(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        end = self.t + dt
        while self.t < end - 1e-12:
            self.step(min(0.02, end - self.t))

    def send(self, forward: float, lift: float, turn: float) -> None:
        self.cmd = (forward, lift, turn)
        self.sent.append(self.cmd)

    def step(self, h: float) -> None:
        forward, _, turn = self.cmd
        self.t += h
        self.yaw += (r1d.TURN_SIGN * turn * r1d.FULL_TURN_RADPS + (self.drag_radps if forward else 0.0)) * h
        self.x += forward * r1d.FULL_SPEED_MPS * h * math.cos(self.yaw)
        self.y += forward * r1d.FULL_SPEED_MPS * h * math.sin(self.yaw)
        self.waist += self.waist_radps * h
        self.publish()

    def publish(self) -> None:
        forward, _, turn = self.cmd
        self.lowstate.motor_state[r1d.WAIST_SLOT].q = self.waist
        self.fb.put("lowstate", self.lowstate)
        self.fb.put("velocity", (forward, 0.0, turn * self.wheel_gain))
        self.base.integrate()
        self.base.imu(0.0, 0.0, r1d.wrap(self.yaw + self.waist))


@pytest.fixture
def sim(monkeypatch):
    s = Sim()
    monkeypatch.setattr(r1d, "time", s)
    s.base = r1d.R1dBase(s.fb, s.send, limits=(0.3, 0.4))
    s.publish()
    return s


def no_stop() -> None:
    pass


def test_pose_starts_at_origin_and_integrates_the_wheels(sim):
    base = sim.base
    assert (base.pose().x, base.pose().y, base.pose().yaw) == (0.0, 0.0, 0.0)
    sim.cmd = (0.1, 0.0, 0.0)                                         # 0.1 m/s for 1 s
    sim.sleep(1.0)
    assert base.pose().x == pytest.approx(0.1, abs=1e-3)
    sim.cmd = (0.0, 0.0, r1d.TURN_SIGN * 0.5 / r1d.FULL_TURN_RADPS)  # 0.5 rad/s to the left for 1 s
    sim.sleep(1.0)
    assert base.pose().yaw == pytest.approx(0.5, abs=1e-3)
    sim.cmd = (0.1, 0.0, 0.0)
    sim.sleep(1.0)
    p = base.pose()
    assert (p.x, p.y) == pytest.approx((0.1 + 0.1 * math.cos(0.5), 0.1 * math.sin(0.5)), abs=2e-3)
    # Standing, the IMU's heading changes (here by the waist), and the pose does not follow it.
    sim.cmd, sim.waist_radps = (0.0, 0.0, 0.0), 0.2
    sim.sleep(2.0)
    assert (base.pose().x, base.pose().y, base.pose().yaw) == (p.x, p.y, p.yaw)


def test_move_closes_on_odometry_and_holds_the_heading_by_the_imu(sim):
    sim.drag_radps = 0.05   # the casters turn the body left as it drives, unseen by the wheels
    sim.base.move(0.3, 0.2, no_stop)
    p = sim.base.pose()
    assert p.x == pytest.approx(0.3, abs=0.01)
    assert sim.x == pytest.approx(p.x, abs=0.01) and sim.y == pytest.approx(p.y, abs=0.002)
    assert abs(sim.yaw) < math.radians(2.0) and p.yaw == pytest.approx(sim.yaw, abs=1e-6)
    assert sim.sent[0][0] == pytest.approx(r1d.MOVE_START_MPS)       # the first centimetres slowly
    assert sim.sent[-1] == (0.0, 0.0, 0.0)
    assert sim.base._along == 1.0


def test_turn_closes_on_the_imu_heading_less_the_waist(sim):
    sim.wheel_gain = 1.5     # the wheels over-count the turn: they alone would stop short
    sim.waist_radps = 0.05   # the IMU above the waist sees it turn too: unsubtracted, the turn would stop early
    sim.base.turn(math.pi / 2, 0.3, no_stop)
    assert sim.yaw == pytest.approx(math.pi / 2, abs=math.radians(1.5))
    assert sim.base.pose().yaw == pytest.approx(sim.yaw, abs=1e-6)
    assert sim.waist > 0.2
    assert sim.sent[-1] == (0.0, 0.0, 0.0)


def test_go_to_reaches_the_point_and_heading_on_odometry(sim):
    sim.base.go_to(0.3, 0.2, yaw=0.0, tick=no_stop)
    assert (sim.x, sim.y) == pytest.approx((0.3, 0.2), abs=0.01)
    assert sim.yaw == pytest.approx(0.0, abs=math.radians(1.0))


@pytest.mark.parametrize("motion", ["move", "turn"])
def test_a_raising_tick_stops_the_base(sim, motion):
    calls = [0]

    def tick() -> None:
        calls[0] += 1
        if calls[0] > 10:
            raise RuntimeError("stop requested")
    with pytest.raises(RuntimeError, match="stop requested"):
        if motion == "move":
            sim.base.move(1.0, 0.2, tick)
        else:
            sim.base.turn(math.pi, 0.3, tick)
    assert sim.sent[-1] == (0.0, 0.0, 0.0)
    assert abs(sim.x) < 0.05 and abs(sim.yaw) < math.radians(10.0)
