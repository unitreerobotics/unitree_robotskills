"""MCP server for the heat-bread task: the agent's tools, served by one long-running process.

Keep it running for the whole task: odometry restarts at zero with the process. Usage:

    python server.py [--nic eth10] [--log runs/task.jsonl]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

import anyio
from mcp.server.mcpserver import Image, MCPServer

from steps import sequence
from robot.clock import RealClock
from motion.results import ToolResult

MAX_MOVE_M = 2.0       # per move call, so the agent looks again at least this often (m)
MAX_TURN_DEG = 180.0
WALK_MPS = 0.2
CARRY_MPS = 0.10       # with the plate in the hand: a stop from faster slides it on the fingers (m/s)

mcp = MCPServer("heat-bread")
Content = List[Union[str, Image]]   # text then images; this type makes the server send them as content blocks
_box: Any = None       # the ToolBox, made in main() once the robot is up


def _content(res: ToolResult, extra: Optional[Dict[str, Any]] = None) -> Content:
    """The result as JSON text, then its images (JPEG)."""
    payload = res.payload()
    if extra:
        payload.update(extra)
    text = json.dumps(payload, ensure_ascii=False, separators=(",", ":"), default=str)
    return [text, *(Image(data=jpeg, format="jpeg") for jpeg in res.images)]


async def _in_thread(fn, *args, **kwargs):
    # Tools block until the robot has moved; in a worker thread they leave the server free to take stop().
    return await anyio.to_thread.run_sync(lambda: fn(*args, **kwargs))


@mcp.tool()
async def observe(camera: str = "head") -> Content:
    """One image from a camera, with where the base is (odometry). camera: head (default), left_wrist, right_wrist."""
    return _content(await _in_thread(_box.observe, camera))


@mcp.tool()
async def move(distance_m: float) -> Content:
    """Drive the base straight ahead by distance_m meters (negative: back up), at most 2 m per call. Blocks until
    stopped; the result carries a head image from where it stopped. With the plate in the hand it drives slowly."""
    if abs(distance_m) > MAX_MOVE_M:
        return [json.dumps({"ok": False, "code": "LIMIT", "reasons": [f"at most {MAX_MOVE_M} m per move"]})]
    speed = CARRY_MPS if _box.memory.get("plate_hold") is not None else WALK_MPS
    return _content(await _in_thread(_box.move, distance_m=distance_m, speed_mps=speed), {"speed_mps": speed})


@mcp.tool()
async def turn(angle_deg: float) -> Content:
    """Turn the base in place by angle_deg degrees (positive: left), at most 180 per call. Blocks until stopped; the
    result carries a head image from where it stopped."""
    if abs(angle_deg) > MAX_TURN_DEG:
        return [json.dumps({"ok": False, "code": "LIMIT", "reasons": [f"at most {MAX_TURN_DEG:.0f} deg per turn"]})]
    return _content(await _in_thread(_box.turn, angle_deg=angle_deg))


@mcp.tool()
def stop() -> str:
    """Stop whatever moves now (a move, a turn or a running step). The robot keeps its pose and holds what it holds."""
    _box.stop()
    return json.dumps({"ok": True, "stopped": True})


@mcp.tool()
async def get_status() -> str:
    """Where the base is (odometry), the arms, grippers and lift, and which task step comes next."""
    res = await _in_thread(_box.get_status)
    done = sequence.progress(_box.memory)
    nxt = sequence.STEPS[done].title if done < len(sequence.STEPS) else None
    payload = {**res.payload(), "steps_done": done,
               "next_step": {"n": done + 1, "title": nxt} if nxt else None}
    return json.dumps(payload, ensure_ascii=False, separators=(",", ":"), default=str)


@mcp.tool()
async def run_step(n: int, pixels: Optional[Dict[str, List[float]]] = None) -> str:
    """Run task step n (1-9, see SKILL.md). Steps run in order; a done step may be run again. Blocks until the step
    ends (up to several minutes; step 6 first waits out the heating). pixels: only after a step failed to find the
    microwave or the plate, rough [u, v] points in the current head image: for the microwave named corners, e.g.
    {"front_top_left": [412, 230], "front_bottom_right": [655, 418]} (a bad_pixels failure lists the names); for the
    plate {"plate": [u, v]}."""
    out = await _in_thread(sequence.run, _box, n, pixels)
    return json.dumps(out, ensure_ascii=False, separators=(",", ":"), default=str)


def main() -> None:
    global _box
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--nic", default="eth10", help="network interface of the robot's DDS")
    ap.add_argument("--log", type=Path, default=None, help="append every tool call and step as JSON lines here")
    args = ap.parse_args()

    from robot.r1d import make_r1d_real  # imports the robot SDK: not needed for --help or the tests
    from motion.toolbox import ToolBox

    _box = ToolBox(make_r1d_real(args.nic), RealClock(), log_path=args.log)
    mcp.run()  # stdio


if __name__ == "__main__":
    main()
