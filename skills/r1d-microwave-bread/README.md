# R1-D: heat bread in the microwave

English | [中文](README.zh.md)

The agent workflow is in [SKILL.md](SKILL.md).

An R1-D wheeled humanoid with two Dex1 grippers takes the full task in one go. It drives to the microwave, opens the door, takes the bread plate from the worktop, puts it in, closes the door and starts heating. One minute later it opens the door, takes the plate out, closes the door, drives to the dining table and sets the plate down. The agent drives the base by looking at the head camera; the hand work runs as nine fixed steps. Every step measures the microwave, its door and the plate from head images by fitting a model of them, with no depth camera. Every arm motion is planned with IK on the R1-D's own URDF and checked against the robot's own body.

<p align="center">
  <a href="https://www.youtube.com/watch?v=-fgTYV2K5ZQ"><img src="../../assets/r1d-microwave-bread/preview.webp" alt="Demo: a full run" width="100%"></a><br>
  <sub>A full run, sped up. Click for the video.</sub>
</p>

This is the method worked out on one real robot and one kitchen, published as a reference. The lessons from those runs, failures included, are in [references/lessons.md](references/lessons.md). On a new robot, test one step at a time first (see "First run").

## Hardware and scene

| Part | Notes |
| --- | --- |
| Robot | R1-D (wheeled base, lift, waist, two 7-joint arms, pan-tilt head) |
| Grippers | Dex1, both hands. The left hand opens and closes the door; the right hand carries the plate. |
| Cameras | Head camera (the fits use only this one); USB wrist cameras, named in `config/robot.yaml` |
| Base pose | Wheel odometry (`rt/state_vel`) plus the IMU heading (`rt/secondary_imu`); no lidar, no map. **The base must be in its mid gear**: the wheel speed is read normalized and scaled by that gear's top speed. |
| Microwave | On a worktop, door hinged on the left, control panel to the right of the door, handle bar on the door |
| Plate | A round plate with the bread, on the worktop to the right of the microwave |
| Dining table | Clear glass top, 0.39 m high |


## Before you start

Everything below, and the MCP server itself, runs on the R1-D's built-in Orin NX: the server reads the head camera's stream (UDP 5002) and the USB wrist cameras there.

1. **Python 3.10+** and `pip install -r requirements.txt`.
2. **GStreamer**: the head camera's H.264 stream and the USB wrist cameras are read with `gst-launch-1.0`. Without it there are no images:

   ```bash
   sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-libav
   ```

3. **The robot SDK**: [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) with CycloneDDS, installed from its repository. The Orin NX must reach the robot's DDS network on the interface you pass as `--nic`.
4. **The R1-D URDF**: fetched with git on the first start from Unitree's `unitree_ros`, at a pinned commit and checked by checksum, into `R1D_ASSETS` (default `~/.cache/agentlib/assets`). A machine without internet access needs that directory copied over.
5. **Calibration files** in `R1D_CALIBRATION` (default `~/.config/agentlib/calibration`):
   - `r1d_head.json` (required): head camera intrinsics, distortion and its pose on the head link.
   - `r1d_left_wrist.json`, `r1d_right_wrist.json`: the wrist cameras.
   - `r1d_joint_offsets.json`: encoder zero offsets.
   - `r1d_base_tilt.json`: how the robot stands tilted.

   The formats are in [src/robot/calibration.py](src/robot/calibration.py). This skill does not include the calibration tools: prepare these files yourself, in those formats. A calibration belongs to one robot: on a different R1-D, the files may need calibrating again. Without the head calibration no step can measure anything.

## Starting the MCP server

One long-running process serves the agent's tools over stdio. It must stay up for the whole task, for two reasons: the arms are held by its continuous command stream, and the base pose is odometry that starts at zero when the process starts.

```bash
python src/server.py --nic eth0 --log runs/task.jsonl
```

`--log` appends every tool call and step as JSON lines. Any MCP host that can run a stdio server works. For Claude Code:

```bash
MCP_TOOL_TIMEOUT=900000 claude mcp add r1d-microwave -- python /path/to/src/server.py --nic eth0
```

For a host configured by JSON:

```json
{"mcpServers": {"r1d-microwave": {"command": "python", "args": ["/path/to/src/server.py", "--nic", "eth0"]}}}
```

- **Allow long tool calls.** A step blocks for up to 7 minutes; step 6 first waits out the heating. Set the host's tool timeout to at least 15 minutes. For Claude Code, that is `MCP_TOOL_TIMEOUT` in milliseconds, as above.
- Then give the agent [SKILL.md](SKILL.md) (or SKILL.zh.md) as its skill or instructions.

## First run on a robot

Someone stands at the emergency stop throughout. Go in this order, and do not go on until each check passes:

1. `get_status` only: no motor faults; the lift, arm and head angles look right.
2. `observe`: the head image is sharp and current.
3. Odometry: `move(0.5)` and measure the distance with a tape; it should drive straight, within a few percent. `turn(90)` must turn **left** by 90°, within a few degrees. A wrong distance means the base is not in its mid gear. A straight move that curves, or a turn off by more than a few degrees, points to the IMU's yaw sign (assumed counter-clockwise positive) or its waist correction: stop and check those in `src/robot/r1d.py` first.
4. Steps one by one with the robot at the microwave. Check each result and the image before running the next.
5. Last, the drive to the table and step 9.

## Safety

This skill's safety limits are in [safety.md](safety.md). The requirements shared by every skill are in the [Safety](../../README.md#safety) section of the repository README.

## Layout

| Path | Contents |
| --- | --- |
| [SKILL.md](SKILL.md), [SKILL.zh.md](SKILL.zh.md) | The agent's workflow: order, the two drives, parking at the table, failures |
| [references/lessons.md](references/lessons.md) | What the real robot taught, step by step |
| `config/scene.yaml` | Dimensions of the microwave, worktop, plate and table |
| `config/steps.yaml` | Tuned values of each step |
| `config/robot.yaml` | R1-D profile: limits, postures, cameras, base |
| `src/server.py` | The MCP server: observe, move, turn, stop, get_status, run_step |
| `src/steps/` | The task: `sequence.py` (the nine steps), `microwave.py`, `plate.py`, `table.py`, `moves.py` (shared motions), `scene.py`, `world.py` (what was measured, and where the base stood then), `runtime.py` |
| `src/perception/` | Fitting the microwave, its door and the plate in head images (`measure.py`); camera frames |
| `src/motion/` | The tools the steps call: IK planning, guarded moves, base moves, self-collision and view checks |
| `src/robot/` | R1-D over DDS: arms, grippers, lift, waist, head, cameras, odometry base; model, URDF assets, calibration, config |
| `tests/` | Tests that run without the robot: `python -m pytest -q tests` |
