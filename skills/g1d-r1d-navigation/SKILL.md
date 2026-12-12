---
name: g1d-r1d-navigation
description: "Navigate a Unitree R1-D or G1-D wheeled base from natural-language instructions: the agent observes camera frames and issues move, turn, submit_sequence, or navigate_to actions through MCP tools, with lidar safety layers and an offline stub for dry runs. Use for indoor driving tasks such as going to a landmark, returning to a saved place, or patrolling waypoints on R1-D / G1-D."
compatibility: "Python 3.10+ for the offline stub and preview; real-robot mode requires the robot on the local network, a supported MCP host (DeepSeek-Harness by default) and an API key for a vision-capable LLM."
---

# R1-D / G1-D natural-language navigation

English | [中文](SKILL.zh.md)

Safety boundary of this skill: [safety.md](safety.md).

Installation, deployment, tool semantics and configuration are in the [README](README.md).

Drive the R1-D / G1-D wheeled base with natural-language instructions. The agent reads camera frames, chooses motion actions, and verifies outcomes in a closed loop. An offline stub reproduces every tool signature and return field without hardware.

## Before motion

Confirm authorization for the task, clear the driving area, and confirm the operator can stop the robot. Keep the default speed (0.3 m/s) for first runs. The `stop` tool is not a hardware e-stop. [Safety](safety.md)

## Operation

1. Start with `scripts/start.sh` (use the `stub` target for dry runs; select `r1d` / `g1d` to match the actual robot), or connect any MCP host directly to `src/navi_agent/navi_mcp_server.py`. [README](README.md)
2. Run `observe` and inspect the current frame. Identify the target and clearance. Check `get_status` for the lidar corridor and sector clearance, and `get_localization` for position only when its `ok` flag is true. Never treat `get_odometry` as arrival evidence.
3. Choose one motion action from the current evidence: `move` or `turn` for a discrete step, `submit_sequence` for continuous motion. Respect the documented limits (move ≤ 5 m; turn 10°–360°; G1D 0.5 / R1D 1.0 m/s).
4. Inspect the frame returned after each action. On `status="blocked"` or a `spin` warning, re-observe and pick a different direction or stop. Update the task board with `update_tasks` in parallel with motion.
5. To return to marked places, save with `save_place`, then call `navigate_to` (onboard SLAMWARE planner on G1D) or use `list_places` and drive manually (R1D). Confirm arrival with `get_localization`, not odometry.
6. Verify the outcome from the final observation: the robot is stationary and the reached pose matches the instruction. Run `stop` to clear sequences and cancel navigation. Report unverified outcomes when the evidence is insufficient.

## Verification without hardware

```bash
python -m src.main --instruction home        # symbolic waypoint preview, no robot / no model
python -m unittest discover -s common/tests -t . -p 'test_*.py'
python -m unittest discover -s tests -t . -p 'test_*.py'
(cd src/navi_agent && python -m pytest -q)   # real-robot runtime tests, no hardware needed
```

Real-robot validation is outside automated tests; follow the README field checklist and the repository safety notes before operating.
