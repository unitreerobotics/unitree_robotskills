---
name: g1d-r1d-navigation
description: Drive a Unitree G1-D or R1-D wheeled base toward natural-language goals through MCP tools, judging every step from camera frames and lidar status - bring up the offline stub or the real-robot sidecar, check status before moving, choose between discrete moves, velocity sequences and map navigation, react to lidar blocks and spin warnings, mark places and return to them, and report only verified arrival. Use when the user asks the robot to go somewhere, explore, patrol or come back, or asks to start, self-check or troubleshoot this navigation stack.
license: Apache-2.0
compatibility: Python 3.10+. The offline stub needs no robot. Real-robot mode needs a host on the robot's internal network, unitree_sdk2_python (plus GStreamer for R1-D), an MCP host and a model that accepts images.
---

# G1-D / R1-D natural-language navigation

English | [中文](SKILL.zh.md)

Safety boundary of this skill: [safety.md](safety.md). Installation, configuration and the full tool reference are in the [README](README.md); this file describes how the agent works.

Run all commands from this skill directory. The real-robot server `src/navi_agent/navi_mcp_server.py` and the offline stub `src/navi_agent/tools/stub_mcp_server.py` expose the same tools, names and return fields; in DeepSeek-Harness they appear as `mcp__robot__<name>`. The agent reads the images and decides every motion. The server enforces parameter limits, runs the lidar reflex layer and the watchdogs, and executes. Nothing in this skill drives the robot to a goal by itself.

## Choosing the task and reading the material

- **Trying the flow without a robot**: README section 2. `scripts/start.sh` equals `gpt stub`; `--dry-run` prints the commands, `--headless "<instruction>"` runs one instruction without the web UI.
- **First run on a robot or at a new site**: README section 3 - SDK, `src/navi_agent/config.yaml` (at least `net` and `camera.host`), the read-only camera check, then `scripts/start.sh real` (R1-D) or `scripts/start.sh real g1d`. The `r1d`/`g1d` argument selects the persona and must match the actual robot. Walk through the [on-site checklist](README.md#36-on-site-checklist) with the user before the first motion.
- **Map navigation on G1-D**: README section 3.5. It is off by default and needs a site map built with the vendor tools.
- **Another MCP host**: README section 10. Give the model `host/navi-persona-<g1d|r1d>.txt` as its system prompt.
- **Faults** (no image, lidar `no_data`, `*_stale` in preflight, `stalled`): README section 12 and the diagnostic tools it names. Stop the server first when a tool requires it.

Reading documents, editing configuration or running the stub does not authorise moving the real base. Move it only for a motion task the user has asked for, with someone confirmed at the hardware emergency stop.

## The two robots

| | G1-D | R1-D |
|---|---|---|
| Camera | Monocular stream; the white arc of the base in the image helps judge distance | Head left eye; each frame gives a ~66° view for distance and the ~105° full view for searching |
| Lidar | SLAMWARE 2D scan; with the default `navi.lidar.require: false`, a dropped scan does not block forward motion | Front Mid-360; sees nearby objects from ~5 cm high, misses overhangs above its view; missing data blocks forward motion |
| Sequence speed caps | 0.5 m/s, 0.5 rad/s | 1.0 m/s, 0.4 rad/s |
| Returning to a place | `navigate_to` with the onboard planner | `list_places` gives distance and bearing; drive back with motion tools (`navigate_to` is unsupported) |

The default speed of `move` is 0.3 m/s on both robots. Keep it on first runs.

## Driving loop

1. **Check before moving.** `get_status` must show `robot_connected`, `camera_connected` and `lidar.ok` as true. Split the instruction into subtasks and show them with `update_tasks`; resubmit the full list alongside later motion calls.
2. **Observe.** Call `observe` and find the target, a free corridor as wide as the base, people, low objects and glass. A stale-frame error means observe again; never act on an old image.
3. **Choose one motion mode.**
   - `move` (`forward`/`backward`, at most 5 m) and `turn` (10°-360°, positive is left) for short alignment and tight spaces. They block and return a settled frame.
   - `submit_sequence` for continuous driving in open areas, corridors and detours. It returns at once with a frame taken in motion. Submit the next plan before the current one runs out, or the sequence watchdog brakes the robot.
   - `navigate_to` only for a place already saved, on G1-D with navigation enabled. `running` only means the goal was accepted; poll `navigation_status` until `state=arrived` and `active=false`.
   While `navigate_to` is active the other motion tools are rejected. `stop` works in every mode.
4. **Read every result before the next action.** `status="blocked"` means the lidar stopped forward motion: observe again and take another route, or stop; do not push the same way. A `spin` warning means 360° of turning without leaving the spot: pick a heading and drive away. `stalled`, `timeout` and `fault` from navigation are failures. Reversing and in-place turns are not protected by the lidar, so look before doing either.
5. **Mark and return.** Call `save_place(name)` only while stationary and with `get_localization` reporting `ok=true`. On R1-D, drive back using `distance_m` and `bearing_deg` (positive is left) from `list_places`. `get_odometry` only integrates commands; never use it as evidence of arrival.
6. **Finish.** Call `stop`, observe once more, mark the subtasks `done` or `dropped`, and report.

## When to stop

- The user says stop, reports a collision or says not to move: call `stop` immediately, then pause the task goal (`update_goal(pause)` in DeepSeek-Harness). The UI stop button only ends model reasoning; a running sequence continues until it ends or the watchdog brakes it.
- Every route keeps getting blocked, localization reports `lost`, the camera or lidar disconnects, a tool returns an error you cannot explain, or a person stands in the path closer than about 1 m: stop and report.
- When the image cannot rule out something the lidar may miss (see below), stop rather than guess.

## Known limits

- Lidar blind spots: directly behind the robot; floor-level objects such as cables and thresholds (on R1-D anything below about 5 cm); glass and mirrors; on R1-D, overhangs above about 0.4 m at 0.5 m away or 0.6 m at 1 m. The base fitting underneath does not mean the upper body does.
- On R1-D, a covered lidar window or an obstacle within 3 cm of the front edge can read as a clear path.
- R1-D lidar SLAM has no loop closure, drifts over long runs, and cannot localise in areas it has never visited.
- `stop` is a software stop. Only the hardware emergency stop is guaranteed.

## Reporting

Report the actions actually taken, what the final frame shows, the final localization when available, the state of each subtask and the run log path (`logs/run-<timestamp>.jsonl`). If the image and localization do not both confirm arrival, say the goal is unverified; never claim an arrival you did not see.

## Offline checks

```bash
python -m src.main --instruction home                          # symbolic preview: no robot, no model
python -m unittest discover -s common/tests -t . -p 'test_*.py'
python -m unittest discover -s tests -t . -p 'test_*.py'
(cd src/navi_agent && python -m pytest -q)                     # runtime tests, no hardware or SDK
(cd host/navi-observer && node --experimental-strip-types --test *.test.ts)   # Node >= 22.6
```

These checks do not replace a supervised run on the real robot.
