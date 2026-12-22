# Architecture

English | [中文](architecture.zh.md)

## 1. Layers

```
Laptop                                   Robot computer (NX)
┌────────────────────────────────────┐            ┌────────────────────────────────────────────────────┐
│ scripts/mr.sh                      │  ssh /     │ src/d4run.py  → src/mr.py (verbs)                   │
│  .env (address, password, MAC)     │───────────▶│   ├─ src/mrlib.py   robot object, state             │
│ scripts/mrd.py persistent conn.    │  port 8096 │   ├─ src/mrarm.py    IK, collision, postures        │
│ scripts/mrf.py fast path           │  port 8094 │   ├─ src/mrsee.py    head stereo, points, top view  │
│ scripts/watch_job.sh               │            │   ├─ src/mrmap.py    lidar mapping, localisation    │
│  reads runs/cmd_live.log           │            │   ├─ src/mrnav.py    path finding, narrow gaps       │
│ peek/  ← pictures of every command │◀───────────│   ├─ src/mrdoor.py   door, light switch             │
│ runs/  ← command log               │   sftp     │   └─ src/sc.py, cams.py, r1model.py, kin.py        │
└────────────────────────────────────┘            │        │ 127.0.0.1:7777                              │
                                                  │        ▼                                           │
                                                  │ src/r1ctl_ff.py  real-time controller (owns motors)│
                                                  │ src/r1c.py       controller client                 │
                                                  └────────────────────────────────────────────────────┘
                                                  │ rt/lowcmd (upper body)  rt/cmd_vel (base, lift)
                                                  ▼
                                             R1-D body
```

- **Laptop**: only sends commands, receives pictures and reads logs. `mr.sh` assembles the verb and its arguments into one command line on the robot side (`python $R1D_PKG/src/d4run.py $R1D_PKG/src/mr.py <VERB> …`) and sends it over ssh; when the command has finished it copies the pictures that changed in the robot's `peek/` back to the laptop's `peek/` and writes one line to `runs/cmd_live.log`.
- **Persistent connection** (`mrd.py`): commands and picture copying share one ssh; when it is not running every command logs in again, about 6 seconds slower, with the same result. **Fast path** (`mrf.py`): "send the command + copy the pictures + write the log" become one process on the laptop.
- **Robot side**: every verb is one process: `d4run.py` wraps `mr.py` so that a stop sent to the controller can end it (before every motion command it first checks whether the controller has a recent "operator stop" event, or whether the controller's `stop_n` count of client holds has changed since this process started).
- **Controller** (`r1ctl_ff.py`): a separate real-time process that owns the motors exclusively; verbs send joint targets, base speeds and lift heights through `r1c.py` (TCP 7777) and wait for it to finish.

## 2. What one command does (taking `pick pp left 70 pen` as the example)

1. `mr.sh` builds the robot-side command with the environment (the vendor environment, `R1D_PKG`, `R1D_CTL_HOME`, `R1D_MR_HOME`, the address of the camera snapshot service).
2. `Task()` in `mr.py` creates an `mrlib.Bot`: connects to the controller, reads the calibration model (`src/model.json`), reads `state.json`.
3. The verb `pick`: first `mrlib.need_rec()` asks the camera snapshot service on port 8099 (`/rec/status`) whether a recording is running and raises `RECORDING NOT RUNNING - refusing to move the robot` if none is - the verb sends no motion - then plans the grasp.
4. Approach the table: `mrnav` / `mrmap` give the base its target, `mrarm` works out the arm posture (inverse kinematics + collision checks against the torso, the base, the table and the other hand), `Bot.move` sends it to the controller and waits until it is there.
5. Stops 9 cm above the pen: `Bot.peek("wrist_pre")` takes one right-wrist / left-wrist picture from the camera snapshot service and saves it to `peek/`, result line `PICK DONE WAITING …`.
6. The agent reads `peek/wrist_pre.jpg` and sends `pick go U V`: the program works out the sideways correction from the pixels, takes another picture and is still `WAITING`.
7. `pick go`: goes down, closes the jaws (`Bot.close_on` reads until the fingers stop), lifts 9 cm (a side grasp of a bottle lifts 5 cm), returns to the carry pose; the result line carries the jaw width.
8. When `mr.py` ends it turns the head back to straight ahead (except after `view` `point` `status` `todo` `bin` `mark` `here` `wall` `stops` `nogo`, and while a grasp is waiting at its pre-position), saves `state.json`, writes one line to `log.jsonl` (verb, arguments, whether it succeeded, time taken) and leaves one head picture - except after `status` `scan` `patrol` `todo` `inspect` `view` `point` `bin` `floor` `site` `search` `survey` `wall` `stops` `nogo` and in a dry run.
9. `mr.sh` copies the pictures that changed in `peek/` back to the laptop and writes `runs/cmd_live.log`.

## 3. State files

| File | Where | What it holds | Who writes it |
|---|---|---|---|
| `state.json` | `$R1D_MR_HOME` | The site (table height, approach gap, `map_only`), the map frame, saved places, bin registrations, what each hand holds, the last scan, the to-do notes (`todo`) and the patrol state (`patrol`), the doorway / handle / switch measurements | at the end of every verb (`mrlib.jsave`) |
| `data/map.npz`, `data/map.json` | `$R1D_MR_HOME` | The lidar point-cloud map and its metadata | `survey` (not sent during this package's whole run) |
| `data/nogo.json` | `$R1D_MR_HOME` | Keep-out rectangles | `nogo` |
| `data/seeds_left_v1.npz` | `$R1D_MR_HOME` | The table of random seeds for the arm inverse kinematics (generated on first use, about 40 seconds) | `mrarm.seed_table` |
| `log.jsonl` | `$R1D_MR_HOME` | One line per verb: start time, verb, arguments, whether it succeeded, time taken, result line | `mrlib.run` |
| `peek/*.jpg` | `$R1D_MR_HOME` → laptop `peek/` | `view` (head picture with a scale), `head`, `wrist_pre`, `wrist_grasp`, `into`, `gather`, `map`, `stops` … | `Bot.peek` inside the verbs |
| `runs/cmd_live.log` | laptop | One line per command: time, who, time taken, command, result line | `mr.sh` / `mrf.py` |
| `runs/cmd_seen_<who>`, `runs/cmd_busy_*` | laptop | The "still alive" and "a command is running" markers | `mr.sh` / `mrf.py`; read by `watch_job.sh` |
| `rest_pose.json`, `log/*.jsonl` | `$R1D_CTL_HOME` | Controller: the posture of the arms hanging naturally; a 10 Hz record of every command and every event | the controller |

"What each hand holds" in `state.json` is the program's own bookkeeping, not a sensor reading: after grasping, look at a picture to confirm whether it is really in the hand.

## 4. Perception: who measures, who recognises

- **Lidar** (`mrmap.py`, `lidar_reg.py`, `livox_cap.py`): mapping, localisation, path finding, measuring walls and the doorway, finding the table edge and the chairs.
- **Head stereo camera** (`cams.py` takes the raw frames, `mrsee.py` rectifies, aligns and computes depth): `view` takes a picture, `point U V` turns a pixel into table coordinates (when a height is given it takes the intersection of the line of sight with the plane "H above the table top"), `scan` produces a top view.
- **Wrist camera** (a snapshot from the camera snapshot service): when the hand stops above something, look at "is the thing between the two fingers"; used only to correct sideways.
- **The program does not recognise things.** What something is, whether it should be touched, whether it was grasped, whether it went in — the agent judges all of that from the pictures.

## 5. Rules for motion (written into the code)

- Reach and collision checks are done for a grasp, a place and a push (`reach()`, `go_arm()`); moves that are not aimed at a thing (`down`, `start`, `home`, `park`, `front`, `drive`, `turn`, the lift) have none. The waist is limited to ±0.55 rad; head pitch −0.09 … 0.57 rad.
- Reaching is three segments: to above the target → straight down → back up the same way; the controller uses minimum-jerk trajectories and makes no small-step corrections.
- The jaws close until the fingers are read as stopped; when pushing brochures the fingertips are pressed onto the table top first, then pushed.
- Arms hang down when driving and patrolling; they are raised only while working; after looking, the head goes back to straight ahead, and the base never drives with the head turned.
- Base speed limits 0.50 m/s and 0.70 rad/s, with a soft start; `go` picks the speed of each leg by how close things are along the way.
