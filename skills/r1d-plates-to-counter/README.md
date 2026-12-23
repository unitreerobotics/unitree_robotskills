# R1-D Plates to Counter

English | [中文](README.zh.md)

A Unitree R1-D picks three plastic plates (blue, pink, purple) off the dining table in front of it one at a time, turns 180° and lays each one flat on the kitchen counter behind it.

The grasp is a two-handed side pinch on the rim. An LLM agent (tested on real hardware with Claude Code, model Claude Fable 5.2) drives the robot verb by verb through `scripts/r1.sh` (dock, approach, nudge, close, carry, place, return). Before each grasp it looks at the two wrist-camera images itself and decides how many millimetres to move each hand. Motion, collision checks and turn verification are done in code; judgements that need a look at the image are left to the agent.

On 2026-11-14 the real robot placed all three plates in a single take: 64 minutes in total, blue 17, pink 22.5 and purple 16.5 minutes.

## Demo

[`../../assets/r1d-plates-to-counter/demo.mp4`](../../assets/r1d-plates-to-counter/demo.mp4) (52 s, variable speed: fine manipulation about ×12, moving about ×20, waiting much faster; the speed is shown at the bottom right of the main picture). Third-person view with a head-camera inset, a progress panel and the run log. This is the 3/3 take of 2026-11-14; a failed first docking attempt on the pink plate (about 7.5 min) is cut out, so the end card says 57 min instead of 64.

Wrist-camera view just before closing:

| Ready to close | Not ready (closing like this squeezed the plate away) |
|---|---|
| ![ok](assets/wrist_ok_held.jpg) | ![bad](assets/wrist_bad_squirt.jpg) |

In each image the bottom row is the last frame before closing; the left half is the left wrist, the right half the right wrist.

## Hardware and software

**Robot**
- Unitree R1-D (wheeled base, lift, waist, two 7-DoF arms), two Dex1 grippers, head stereo camera, two wrist cameras. The base drives forward, backward and turns in place; it cannot move sideways.
- On-board computer: Jetson Orin NX ("NX"). Controller, perception and the recording dashboard run on the NX.
- Upper body (waist, arms, head, grippers) is commanded through `rt/lowcmd`, base and lift through `rt/cmd_vel`; `arm_sdk` has no effect on this robot. The controller uses `unitree_sdk2py`.

**Operator side**
- A laptop with ssh access to the NX and a bash shell (git-bash on Windows during development).
- An LLM agent that can run terminal commands and view images.
- Optional: a third-person camera that starts together with each recording (attached to the laptop during development).

**Scene** (the only one validated)
- Pick table 0.755 m high, kitchen counter about 0.855 m high, front edges about 1.6 m apart with an aisle in between.
- Plates: pink and blue R 100 mm with a 27.5 mm rim, purple R 97.5 mm with a 25 mm rim; worked with rim gaps of about 8–10 cm between neighbours; rim no more than about 20 cm from the table edge.
- An operator next to the robot with the hardware emergency stop at hand; the dashboard stop button working.

## Quick start

1. Read [`safety.md`](safety.md).
2. On the laptop, from this skill directory: `python -m pip install -r requirements.txt` (the robot side uses the vendor environment on the NX; see the comments in that file).
3. Copy `.env.example` to `.env` and fill in the NX host, user, password and network MAC (the scripts identify the robot by MAC). Never commit `.env`.
4. Copy `config/site.example.json` and `config/robot.example.json` and fill them in for your site.
5. Push `src/r1d_plates/` to the NX with `scripts/deploy.sh` and start the controller on the NX with `scripts/start_controller.sh` (exactly one instance). `deploy.sh` refuses while a recording is running **and** while the recording dashboard does not answer with a readable state (since 2026-12-21 the answer must be valid JSON that says `"recording": false`), and its exit code tells you whether the push happened. Requirements for the perception service and the recording dashboard: [`docs/operation_manual.md`](docs/operation_manual.md).
6. Offline check: `python scripts/check_package.py`.
7. Have the agent read [`SKILL.md`](SKILL.md), then ask it to put the three plates on the counter behind. It runs `preflight` → `rec-start` → `start` → 10 cm odometry check → three trips → `park` → `rec-stop`.

A single command looks like this:

```bash
NOTE_T='Dock blue' NOTE_D='leftmost plate, take it first' bash scripts/r1.sh dock blue
```

## Layout

```
r1d-plates-to-counter/
├── README.md / README.zh.md
├── SKILL.md / SKILL.zh.md          workflow for the agent
├── safety.md / safety.zh.md        skill-specific safety
├── .env.example                    NX host, user, password, MAC (placeholders)
├── ruff.toml                       lint settings: keeps the original code layout (format off, pyflakes on)
├── assets/                         two wrist reference images
├── config/
│   ├── site.example.json           site dimensions (table, counter, gap)
│   ├── robot.example.json          robot-specific parameters
│   ├── poses.json                  operator-taught initial arm pose
│   └── plans/side_blue.json        pre-computed side-pinch plan (shared by all three plates)
├── docs/
│   ├── operation_manual(.zh).md    setup and every verb
│   ├── architecture(.zh).md        layers and data flow
│   ├── experience(.zh).md          experience log and run history
│   ├── script_inventory(.zh).md    file-by-file inventory and differences
│   └── validation(.zh).md          per-verb results on the real robot
├── scripts/
│   ├── r1.sh                       the single command entry point (runs on the laptop)
│   ├── _nx_common.sh               .env and SSH helpers (sourced by r1.sh / nxs.sh / deploy.sh)
│   ├── nxs.sh, nx.py               SSH: run a script on the NX
│   ├── nx_peek.py, nx_put.py       SSH: get snapshots, put a file
│   ├── nx_preflight.sh             the read-only checks `r1.sh preflight` runs on the NX
│   ├── start_controller.sh         starts the controller on the NX
│   ├── deploy.sh                   pushes the code to the NX (refuses while a recording runs or the dashboard does not answer)
│   └── check_package.py            offline checks
├── src/r1d_plates/
│   ├── controller/r1ctl_ff.py      real-time control daemon (NX, owns the motors, TCP 7777)
│   ├── perception/see.py           head-camera perception (plates, table edge, table height)
│   ├── planning/side_pick.py       side-pinch planner (generates plans/*.json offline)
│   ├── client.py                   controller client
│   ├── guard.py                    collision guard, contact stop, odometry factor
│   ├── kinematics.py               inverse kinematics
│   ├── grasp.py                    grasp stages: look / go / nudge / abort
│   ├── stages.py                   chained stages: dock / grasp / carry / carry2 / leg / ret
│   ├── counter.py                  counter: shift / waist / place
│   ├── startpark.py                engage, back off, raise arms, park
│   ├── edge_cam.py                 counter edge from the head image
│   ├── events.py                   process log / subtitles to the dashboard
│   ├── paths.py                    paths and constants
│   ├── recover.py                  what the dashboard stop button runs after a stop (`bin/stop_recover.py`)
│   ├── bin/                        same-named launchers the dashboard's stop button finds by process name
│   └── models/                     robot URDF
└── tests/
    ├── run_all.py                  runs every test file (pytest)
    ├── _util.py, fake_ctl.py       paths of the 11-14 originals; a fake controller for the transport tests
    ├── test_r1sh_dry.py            r1.sh's dry run sends the original NX-side text plus the status lines
    ├── test_r1sh_status.py         r1.sh's exit status is the status of the command on the robot
    ├── test_chain_equivalence.py   the verb chain against the original
    ├── test_transport.py           login / MAC refusal, fake controller round trip
    ├── test_config.py              every number pulled out of the code has its 2026-11-14 value
    ├── test_imports.py             every module imports; launchers keep the 11-14 names; the controller is the 11-14 one
    ├── test_guard.py, test_kinematics.py   collision model and FK / IK, number for number against the originals
    ├── test_counter_dry.py         plan / place / shift / waist sequences are the original ones, character for character
```

## Offline validation

From this skill directory:

```bash
python scripts/check_package.py          # layout, secrets scan, offline tests (a few minutes)
python scripts/check_package.py --all    # also replays the full verb chain against a fake controller (about 9 min with the 11-14 originals present)
```

The tests that compare with the original 2026-11-14 files need that snapshot: set `$R1D_ORIG_SRC`, or put it at `../../_src_1114` (two directories above this one). It is not part of this repository, so without it they are reported as SKIP. None of these checks opens a camera, starts DDS or contacts the robot. Lint: `ruff.toml` in this directory keeps the original code layout (format check off, pyflakes on).

## Results

| Date | Take | Result | Time |
|---|---|---|---|
| 2026-11-14 16:58–18:03 | `v1_1114_1658` | **3/3** flat, none on top of another | 64 min (blue 17, pink 22.5, purple 16.5) |
| 2026-11-14 15:20–16:05 | `v1_1114_1520` | 2/3 on the counter; after the pink plate the guard refused the back-off, operator pressed stop | 45 min |
| 2026-11-14 13:58–14:39 | `v3_1114_1358` | 1/3; pink plate held but the turn did not happen, operator stopped | 41 min |
| 2026-11-14 12:54–13:38 | `v2_1114_1254` | 2/3 (blue 19, pink 14 min); purple not attempted | 44 min |
| 2026-11-14 16:44 | `v1_1114_1644` | 0/3; blue plate squeezed away, operator stopped the take | about 10 min |

Earlier results (with a different command chain) and the cause of every failure: [`docs/experience.md`](docs/experience.md). Per-verb results on the real robot: [`docs/validation.md`](docs/validation.md).

**Note**: the code in this directory is a re-organisation of the code that ran on the robot on 2026-11-14 (renamed, split into folders, hard-coded addresses and passwords removed). The controller on the robot was changed on 2026-11-20, after that success (gripper speed cap 4.0 → 1000); the package ships the 11-14 value 4.0 plus comments and a URDF fallback ([`docs/script_inventory.md`](docs/script_inventory.md)).

## Limitations

- Succeeded in one scene with one set of plates; 3/3 happened in a single take.
- Start hand heights and close-in amounts are empirical; they differed between the afternoon and the evening of the same day (cause not found).
- Head-camera lateral perception can be off by 8–9 cm and is used for coarse docking only; fine alignment relies on the agent reading the wrist images.
- The odometry factor must be checked every session; wheel slip during straight driving is not detected; the heading reading drifts and jumps.
- 16–23 minutes per plate. In the 64.4-minute 3/3 take, 33.8 minutes were spent waiting for the agent.
- The base cannot move sideways; repositioning means "turn 90°, drive, turn back", which is slow.
- Relies on an operator on site and an emergency stop.
- This package and `r1d-meeting-room-tidy` cannot both run their controller on the same robot: both use the tmux session `ctl`, the same "is a controller process running" check and port 7777, so the second one refuses to start while the first one's controller code is the one running. Stop one controller before starting the other.

## License

The code in this package is Apache-2.0, as the rest of this repository. Two bundled files (the two URDFs in `src/r1d_plates/models/`) come from Unitree's `unitree_ros` and keep their original BSD-3-Clause license; their origin, what was changed and the full license text are in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md). The controller uses `unitree_sdk2py`, which is not bundled and keeps its own license.
