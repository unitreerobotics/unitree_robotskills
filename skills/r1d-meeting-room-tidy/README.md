# R1-D tidies the meeting room

English | [中文](README.zh.md)

A Unitree R1-D tidies a meeting room by itself. The entry is one sentence — "tidy the meeting room" — and from there the agent decides everything from the pictures: what is on the table, which job to do first, where to stand, how to walk there, how many jobs to do and when to stop. The package prescribes no route, no order and no place names (apart from the names the program's own `stops make` gives to the places it works out from the map): a room is mapped the first time it is used (see `references/mapping.md`), and its other places are named by whoever uses it.

**The loop**: look at the whole room → identify the jobs → do the nearest / most obstructive one first → look again from where the robot stands → when nothing is left, finish: out of the door, light off, door closed, `park`.

An LLM agent drives the robot one command at a time through `scripts/mr.sh`. The manager session looks at the pictures, picks the next job and hands it to a sub-agent, which follows the steps of that kind of job in `references/jobs/`. Motion, collision checks and localisation are done in code; judgements that need a look at the picture (where a thing is, whether it is gripped, whether it went in) are left to the agent.

| Kind of job | What it does |
|---|---|
| `door_open` | pushes the door open and goes in |
| `pen` | puts a pen lying on the table into the pen holder |
| `water` | takes a new bottle from the box and puts it at a seat that has none |
| `remote` | puts the air-conditioner remote into the box on the wall |
| `brochure` | pushes offset brochures into one stack |
| `bottle` | throws a lying empty bottle into the bin |
| `light` | goes out and switches off the light |
| `door_close` | closes the door |

Which of these a room has is read from the pictures: the agent does what it sees and leaves out what is not there.

## Demo

[assets/demo_meeting_room_r1d.mp4](../../assets/demo_meeting_room_r1d.mp4) (4 min 30 s, 1280×720, 60 fps). A recorded run, cut from handheld footage: the waits are cut out, the camera position differences are spread out as pans, no frame is skipped where there is motion, and the speed is shown at the bottom right. Preview picture: [assets/preview_meeting_room_r1d.webp](../../assets/preview_meeting_room_r1d.webp).

**These two files are not in this skill directory**: they are in the repository's `assets/` directory, two levels up (`../../assets/`; the video is 27 MB). Copy them next to the skill, or change the two links, if the package is published on its own.

## Hardware and software

**Robot**
- Unitree R1-D (wheeled base, lift, waist, two 7-DoF arms), two Dex1 grippers, head stereo camera, two wrist cameras. The base drives forward, backward and turns in place; it cannot move sideways.
- On-board computer: Jetson Orin NX ("NX"). The controller, perception and the camera snapshot service all run on the NX. **A camera snapshot service is required** (default port 8099, `R1_NX_POV_URL`; not part of this package): the wrist picture of every grasp and the pictures of the `door` verbs are fetched from it, so without it grasping and opening the door cannot be done. `view`, `point` and `scan` take their pictures from the raw head stream, not from the service (`preflight` does not check that stream; row below), but `scan` and a `view` with angles ask the service for the recording state (`need_rec()`) before they move - a plain `view` and `point` do not. It also serves the recording state (`/rec/status`); the verbs that move refuse while no recording is running (`bash scripts/mr.sh rec-start <name>` starts one).
- The NX also needs the raw head camera stream (RTP/JPEG on UDP 5004 / 5005, read with `gst-launch-1.0` into `/dev/shm`), the Livox Mid-360 point cloud and IMU (UDP 56301 / 56401), and `tmux`, `python3`, `curl`, `pgrep`, `sha256sum`, `tar`. `mr.sh preflight` does not check these; `docs/operation_manual.md` section 1 lists what fails without each.
- Upper body (waist, arms, head, grippers) is commanded through `rt/lowcmd`, base and lift through `rt/cmd_vel`; `arm_sdk` has no effect on this robot. The controller uses `unitree_sdk2py`.
- The calibration model (`src/model.json`), the kinematics model (`src/r1d.urdf`, or `R1D_URDF`) and the constants in `src/` are the numbers of the robot this package was built on; another R1-D uses its own calibration model and URDF (see "Another room / another R1-D"). The calibrated URDF `src/models/r1d_calibrated.urdf` belongs to the optional gravity feed-forward only.

**Operator side**
- A laptop with ssh access to the NX and a bash shell.
- An agent that can run terminal commands and view images.

**Venue: what a typical meeting room needs**
- A long table (the room this package was built in has two tables pushed together into 4.02 × 1.22 m) with chairs round it, and gaps between the chairs that the base can stand in.
- A double door: two leaves of about 0.87 m (doorway 1.3–2.2 m wide) swinging into the room, springing open when the lever of the right leaf is pressed. The door and light verbs support this type of door only.
- A light switch on the corridor side beside the door frame: a panel of two rockers (86 mm square), the upper half switching off.
- A box on the wall for the air-conditioner remote, opening upward, rim about 1.47 m above the floor, about 3 cm clear depth.
- A waste bin (rim about 0.30 m above the floor) and a box of new water bottles, each somewhere the robot can stand in front of.
- A table top whose height can be measured with a tape (`site table_h M`, set before the first `survey`).
- Floor and table clear of anything that is not in the map: the robot only avoids what the map holds.

The things on the table (pens, pen holder, brochures, water bottles, remote) are placed by people without thinking about it and are in a different position every time; where they are is read from the pictures of the moment.

## Another room / another R1-D

**Another room.** The package ships no site: no map, no saved places, no keep-out areas. For a room of your own, build the site as in `references/mapping.md` ("Build the map of your room"):

1. `bash scripts/mr.sh room new <name>` — opens a new site and moves the map, the keep-out areas and the state on the robot aside.
2. `site table_h M` — the table top's height above the floor in metres, measured with a tape, **before the first `survey`** (the lidar looks for the table top only in a band around this height; with the wrong height the map has no table and `stops make` fails).
3. `survey new` once from where the whole table is in sight, then `survey` from outside each table corner and from the middle of each long side.
4. `stops make` — works out the stops from the table in the map (the middle of each edge, the point before each gap between chairs, a look-out outside each corner, a place in front of each bin the lidar sees) and saves them. **It overwrites a saved place of the same name** (except a bin place, which is written only when there is none yet), so run it before you mark places by hand, or use names the map does not produce (`references/mapping.md`).
5. `mark <name>` — the places a run needs and `stops make` does not produce: the two sides of each seat, in front of the water box, in front of the box on the wall, inside and outside the door, the standby point. **The names are yours**, and the agent uses the names you saved. One exception: `stops` / `stops make` look for the four place names of the room this package was built in (`charge`, `bin_a`, `water`, `acbox`) and print `NOT SAVED YET: …` for the ones that are missing - they are fixed in `src/mr.py`, nothing is refused, and a room that does not use them can ignore that line; `bin_a` is the one `stops make` can create by itself (`references/mapping.md`).
6. `nogo <name> X0 Y0 X1 Y1` — keep-out rectangles `go` must not enter or cross (stairwell, other rooms); leave them out when the venue has none.
7. `bin X Y [H]` at the bin, `site wall_box X Y RIM` when the room has a box on the wall for the remote (map metres of its opening, rim height above the floor; without it `into HAND box` refuses), then `bash scripts/mr.sh room save <name>`; `room use <name>` puts a saved site back on the robot (it reads the copy on the robot, so run `bash scripts/deploy.sh` once more after a `room save`).

A new venue also needs the venue constants in the code (the door leaf and lever of `src/mrdoor.py`, the place names `stops` asks for) and the site numbers in `references/` rewritten for it; `references/mapping.md` lists them.

**Another R1-D.** The numbers below come from the robot this package was built on; for another R1-D use that robot's own values:

| What | Where | Why it matters |
|---|---|---|
| Calibration model | `src/model.json` (read by `src/r1model.py`), the kinematics model `src/r1d.urdf` (`R1D_URDF` for another one) | every reach, landing point and wrist-image alignment |
| Link masses of the optional gravity feed-forward | the calibrated URDF `src/models/r1d_calibrated.urdf` (read by `src/armff.py`, which `src/r1ctl_ff.py` imports only when `R1CTL_FF` is above 0; it was fitted on another R1 unit) | nothing while `R1CTL_FF` is 0 (the default): no reach, no landing point |
| Gripper reading → millimetres | `GRIP_MM` in `src/mrlib.py` | "held" and the jaw widths the job steps expect |
| Pelvis height at lift 0 | `PELVIS_Z0` in `src/mrlib.py` and `src/mrsee.py` | table height, cap height and bin rim are turned into lift and arm heights with it |
| Stereo depth scale | `STEREO_K` in `src/mrsee.py` | `point` turns pixels into table coordinates |
| Head camera intrinsics | `HEAD_K` / `HEAD_D` in `src/cams.py` and `src/mrsee.py`, `HEAD_BASELINE` in `src/cams.py` (a `head_cam_robot.json` under `$R1D_SELF_DATA` replaces K and D) | same |
| Network interface | `eth10` (`R1_NX_IFACE` for the scripts, `R1CTL_IFACE` for the controller) | the scripts and the controller must find the robot's DDS network |

`R1CTL_IFACE`, `R1D_URDF`, `R1D_MODEL`, `R1D_SELF_DATA`, `R1D_FLOOR_CACHE`, `R1CTL_REST_FILE`, `R1D_POV_EVENTS` and `MR_NO_REC` are robot-side settings: set them in `.env` (`.env.example` lists them) and every command exports them on the NX, `mr.sh ctl` passes them to the controller's session. A value that starts with `~/` is expanded to the NX login's home by the NX shell; write any other path absolute.

The calibration tools are not part of this package.

## Quick start

The robot-side task code and the job procedures in this package ran on a Unitree R1-D in a meeting room in the whole run of 2026-12-04 (`whole_1204_1749`). The package's `src/` is that run's code with the paths made general (runtime directories and module references are environment variables or the same directory) and with the defects found in the review fixed on 2026-12-18. `docs/script_inventory.md` lists every file and what was changed.

Besides the eight kinds of job the robot has the whole verb set of that run (48 verbs; `bash scripts/mr.sh help` prints the table of `src/mr.py`, from the `status` line to the `park` line, and then its own lines for `view` and `charge`, which that table does not have; `docs/operation_manual.md` describes them): the patrol loop round the table (`patrol`), finding the table (`search` / `approach`), looking round the room (`inspect`), notes for things seen but not doable from here (`todo`), the charging draft (`charge`), and the first-version door verbs (`door push` / `grab` / `pull` / `release`, never run on the robot) next to the door verbs the jobs use, the closing verbs (`door close`, one command for the whole closing; `door rest`, `door latch`).

1. Read [`safety.md`](safety.md).
2. In this skill directory: `python -m pip install -r requirements.txt` (the robot side uses the vendor environment on the NX; see the comments in that file).
3. Offline check: `python tests/run_all.py` (run it **before** `.env` exists, see "Offline checks").
4. Copy `.env.example` to `.env` and fill in the robot address, user, password and network MAC (the scripts identify the robot by MAC). Never commit `.env`.
5. `bash scripts/deploy.sh` puts `src/` and `config/` into `~/r1d_tidy` on the NX; `bash scripts/mr.sh ctl` starts the controller (only one instance; if a controller is already running on the robot it reports "already running" and leaves it alone).
6. The package ships no site: the first time, build one. `bash scripts/mr.sh room new <name>` → measure the table top with a tape and set it with `site table_h M` → `survey new` once, then `survey` from the other positions → `stops`, then `stops make` → `mark <name>` for the places the run needs → `site map_only 1` → `bash scripts/mr.sh room save <name>`; `bash scripts/mr.sh room use <name>` puts a saved site on the robot. The steps are in `references/mapping.md` ("Build the map of your room").
7. Have the agent read [`SKILL.md`](SKILL.md), then say "tidy the meeting room". It runs `preflight` → `here` → `start` → the loop → finish → `park`.

The robot also needs the camera snapshot service on the NX (default port 8099, `R1_NX_POV_URL`; not part of this package) for the wrist picture of every grasp and the pictures of the `door` verbs, and it answers `/rec/status` as well: the verbs that move ask it whether a recording is running and refuse while none is (`RECORDING NOT RUNNING - refusing to move the robot`). `view`, `point` and `scan` take their pictures from the raw head stream, not from the service, but `scan` and a `view` with angles ask it for the recording state before they move; a plain `view` and `point` do not ask. 37 of the 48 verbs ask; the 11 that only read or register (`status` `todo` `bin` `point` `survey` `mark` `here` `thing` `wall` `stops` `nogo`) do not, and `view` asks only when it is given an angle. Start one before step 7 with `bash scripts/mr.sh rec-start <name>` (`rec-status` shows it, `rec-stop` ends it; `MR_NO_REC=1` in the robot-side environment skips the check, debugging only).

A single command looks like this:

```bash
MR_WHO=pen1 bash scripts/mr.sh pick pp left 70 pen
```

## Layout

```
r1d-meeting-room-tidy/
├── README.md / README.zh.md
├── SKILL.md / SKILL.zh.md          workflow for the agent
├── safety.md / safety.zh.md        safety requirements of this skill
├── .env.example                    robot address, user, password, MAC (placeholders)
├── ruff.toml                       lint settings: pyflakes only, keeps the original code layout
├── assets/                         three reference pictures: two of a water bottle placed on the table (by the operator / by the robot), one of the door shut
├── config/                         empty: where `room save` keeps the sites you build, one directory `config/<name>/` each
├── docs/
│   ├── operation_manual(.zh).md    environment, services, every verb
│   ├── architecture(.zh).md        layers, state files, data flow
│   ├── validation(.zh).md          what a venue must satisfy, what the skill can do, known limits
│   └── script_inventory(.zh).md    where every file came from and what was changed
├── references/
│   ├── whole_run(.zh).md           the manager's page for one run
│   ├── patrol(.zh).md              manager: look, identify jobs, choose, hand them out, watch, check
│   ├── base_rules(.zh).md          rules that apply to all jobs, saved places, limits, general failures
│   ├── subagent_rules(.zh).md      general rules and the hand-back format for sub-agents
│   ├── mapping(.zh).md             map and saved places: putting them back, keeping a copy, building another room
│   ├── side_grasp(.zh).md          side grasp on the bottle body
│   ├── job_template(.zh).md        how to write a new job
│   ├── jobs/<job>(.zh).md          the steps of each kind of job
│   └── briefs/<job>(.zh).md        the brief of each kind of job
├── scripts/                        laptop side
│   ├── mr.sh                       the single command entry point (runs on the laptop)
│   ├── _nx_common.sh               .env and SSH helpers
│   ├── nxs.sh, nx.py, nx_get.py, nx_put.py    SSH: run scripts, get files, put files
│   ├── mrd.py, mrd_start.sh        persistent connection (commands and picture copying share one ssh)
│   ├── mrf.py, mrf_start.sh        fast path (one command starts only one process)
│   ├── deploy.sh                   puts src/ and config/ on the robot
│   ├── room.sh                     which site is on the robot; new site, saved copy, putting one back
│   ├── start_controller.sh         starts the controller on the robot
│   └── watch_job.sh                check script that watches the sub-agent after a job has been handed out
├── THIRD_PARTY_NOTICES.md          origin and license of the bundled third-party files (the URDFs)
├── src/                            robot-side code
│   ├── mr.py                       all verbs
│   ├── mrdoor.py                   door, light switch
│   ├── mrcharge.py                 the charging draft (`charge` verb): the right hand over the charge port
│   ├── mrlib.py                    robot object: controller, cameras, state
│   ├── mrarm.py                    inverse kinematics, collision checks, posture tables
│   ├── mrsee.py                    head stereo: table edge, points, top view
│   ├── mrmap.py, mrnav.py          lidar mapping and localisation, path finding
│   ├── r1c.py, d4run.py            controller client; ends a command on stop
│   ├── r1ctl_ff.py, armff.py       real-time controller
│   ├── reach.py                    offline tool: prints the map of where a hand can grasp from above (imported by no other module)
│   ├── sc.py, r1model.py, cams.py, kin.py, lidar_reg.py, livox_cap.py, temps.py
│   └── model.json, r1d.urdf, models/    calibration model and URDF of the robot the package was built on
└── tests/
    ├── run_all.py, check_package.py    offline checks
    ├── dry.sh                          dry-run verbs on the laptop (does not touch the robot)
    ├── offline/                        controller, camera, event-poster, HTTP-helper and lidar stand-ins for the dry run
    └── cap0/                           filmed state and images for the dry run
```

## Offline checks

In this skill directory:

```bash
python tests/run_all.py            # layout, secrets scan, syntax, imports, dry run, check script (about 1 minute); site and route planning are skipped: no site ships
python tests/run_all.py --quick    # skips the dry run and route planning
bash tests/dry.sh status           # dry-runs a single verb (needs a Python with numpy / scipy / opencv); exit code = the walk-through's (a refused verb exits non-zero)
```

**Order:** run `python tests/run_all.py` **before** you create `.env` (step 3 of the quick start) - its layout check refuses a directory that holds a `.env`, and `bash tests/dry.sh` belongs after `run_all.py` as well. If `.env` already exists, move it out of the directory while the checks run. `tests/dry.sh` keeps its state in a `.home` directory under `tests/` (in `.gitignore`); remove that directory after the checks if you pack or publish the directory.

These checks open no camera, start no DDS and do not connect to the robot; they cover layout, secrets, syntax, imports, the dry-run verbs and the watcher. Lint: `ruff.toml` enables pyflakes only (undefined names, unused imports) and does not change the layout.

## Limitations

- **The camera snapshot service on the NX (default port 8099, `R1_NX_POV_URL`) is separate from this package**; the wrist picture of every grasp and the pictures of the `door` verbs come from it, and so does the recording state the verbs that move check before they move (37 of the 48 verbs; `safety.md` lists the 11 that only read or register). `view`, `point` and `scan` take their pictures from the raw head stream, not from the service; `scan` and a `view` with angles ask the service for the recording state before they move, a plain `view` and `point` do not. `bash scripts/mr.sh rec-start <name>` starts a recording on it, `rec-status` shows it and `rec-stop` ends it.
- **The NX prerequisites are not checked by `preflight`** (raw head stream on UDP 5004 / 5005 read with `gst-launch-1.0`, `/dev/shm`, the Livox point cloud and IMU on UDP 56301 / 56401, `tmux`); `docs/operation_manual.md` section 1 lists what fails without each.
- The door and light verbs support one type of door and switch only (double door of about 0.87 m leaves swinging into the room, two-rocker switch beside the frame); the positions of the box on the wall, the switch, the door and the bin are site numbers that have to be measured again in another room.
- The calibration model and the constants in `src/` are those of the robot this package was built on; another R1-D uses its own calibration model and kinematics model ("Another room / another R1-D").
- Slow: the robot is really moving for less than half of a run, the rest is waiting for the model between commands; the fixed overhead of each command is about 2–5 seconds.
- The hands reach only about 25 cm in from the table edge; the middle of the table is out of reach from every side.
- While standing and working, the controller's heading reading drifts by itself (a few degrees to tens of degrees); the position is whatever the lidar measures.
- The robot cannot pick up things that have fallen on the floor.
- **This package and `r1d-plates-to-counter` cannot both run their controller on the same robot** (both use the same controller port and the same "already running" guard): stop one controller before starting the other.
- Relies on an operator on site and an emergency stop.

## License

Apache-2.0, as the rest of this repository. The two bundled URDFs come from Unitree's `unitree_ros` (BSD-3-Clause); their origin, the full license text and what was changed are in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md). The controller uses `unitree_sdk2py` (BSD-3-Clause), which is not bundled.
