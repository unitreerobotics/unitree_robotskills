"""Tests of the MCP tools (src/server.py) on a stand-in toolbox, including stop() while a step blocks."""
import json
import threading

import anyio
import pytest

import server
from motion.results import success


class Box:
    def __init__(self):
        self.memory = {}
        self.moves = []
        self.stopped = threading.Event()

    def observe(self, camera=None):
        return success(frame_id="f1", images=[b"\xff\xd8jpeg"], measured={"camera": camera})

    def move(self, distance_m, speed_mps):
        self.moves.append((distance_m, speed_mps))
        return success(images=[b"\xff\xd8jpeg"])

    def turn(self, angle_deg):
        return success(images=[b"\xff\xd8jpeg"], measured={"turned_deg": angle_deg})

    def stop(self):
        self.stopped.set()

    def get_status(self):
        return success(measured={"pose": [0.0, 0.0, 0.0]})


@pytest.fixture
def box(monkeypatch):
    b = Box()
    monkeypatch.setattr(server, "_box", b)
    return b


def call(name, args):
    async def go():
        return await server.mcp.call_tool(name, args)
    return anyio.run(go)


def blocks(res):
    return [(c.type, getattr(c, "text", None)) for c in res.content]


def test_observe_sends_text_then_image(box):
    res = call("observe", {"camera": "head"})
    kinds = [k for k, _ in blocks(res)]
    assert kinds == ["text", "image"]
    assert json.loads(res.content[0].text)["frame_id"] == "f1"
    assert res.content[1].mime_type == "image/jpeg"


def test_move_slows_with_the_plate(box):
    call("move", {"distance_m": 0.5})
    box.memory["plate_hold"] = {"centre_ahead_m": 0.08}
    call("move", {"distance_m": -0.2})
    assert box.moves == [(0.5, server.WALK_MPS), (-0.2, server.CARRY_MPS)]


def test_limits(box):
    assert json.loads(call("move", {"distance_m": 2.5}).content[0].text)["code"] == "LIMIT"
    assert json.loads(call("turn", {"angle_deg": -200}).content[0].text)["code"] == "LIMIT"
    assert box.moves == []


def test_status_says_the_next_step(box):
    box.memory["steps_done"] = 8
    out = json.loads(call("get_status", {}).content[0].text)
    assert out["steps_done"] == 8 and out["next_step"]["n"] == 9


def test_stop_while_a_step_runs(box, monkeypatch):
    def step(b, n, pixels):
        assert b.stopped.wait(5.0), "stop() never came through while the step blocked"
        return {"ok": False, "step": n, "reason": "stopped"}
    monkeypatch.setattr(server.sequence, "run", step)

    async def go():
        out = {}
        async with anyio.create_task_group() as tg:
            async def run():
                out["step"] = await server.mcp.call_tool("run_step", {"n": 1})
            tg.start_soon(run)
            await anyio.sleep(0.2)
            await server.mcp.call_tool("stop", {})
        return out["step"]
    res = anyio.run(go)
    assert json.loads(res.content[0].text)["reason"] == "stopped"


def test_tools_listed():
    names = {t.name for t in anyio.run(server.mcp.list_tools)}
    assert names == {"observe", "move", "turn", "stop", "get_status", "run_step"}
