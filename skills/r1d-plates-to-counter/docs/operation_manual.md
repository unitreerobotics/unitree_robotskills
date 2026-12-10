# Operation manual

English | [中文](operation_manual.zh.md)

Applies to: Unitree R1-D with Dex1 grippers and an on-board Jetson Orin NX. This document covers setting up the environment and the arguments, ranges and effects of every `scripts/r1.sh` verb. The workflow itself (which verb when) is in [`../SKILL.md`](../SKILL.md).

## 1. Components and where they run

| Part | Runs on | How | Port / file |
|---|---|---|---|
| Controller `src/r1d_plates/controller/r1ctl_ff.py` | NX | tmux session `ctl`, started by `scripts/start_controller.sh` | TCP `127.0.0.1:7777`; log `~/r1ctl/log/<start time>.jsonl` |
| Perception `src/r1d_plates/perception/see.py` | NX | systemd service `r1d-see` (`see.py --loop`, about 1 Hz, `Restart=always`) | writes `~/r1see/latest.json`; the only reader of the head RTP streams on UDP 5002/5003 |
| Task code `src/r1d_plates/*.py` | NX, `~/r1ctl/` | launched over ssh by each `r1.sh` call, exits when done | state files in section 4 |
| Recording dashboard (not in this package) | NX | resident service | port 8099 |
| `scripts/r1.sh` | laptop | called by the agent | snapshots copied to the laptop |
| Third-person camera (optional) | laptop | starts automatically with each recording | `localhost:8098` during development |

## 2. Setup

### 2.1 Network and login

- Copy `.env.example` to `.env` and fill in the NX host, user, password and the MAC of the NX wired interface. The scripts check the MAC before sending anything: Unitree images share the same SSH host keys, so the host key cannot identify the robot.
- `.env` is never committed. No real addresses, passwords or MACs in docs or code.
- Every remote command from the laptop is wrapped in a timeout; per-verb timeouts are listed in section 3.

### 2.2 Environment on the NX

- A Python environment that can `import unitree_sdk2py`, plus the vendor camera streams (head stereo, two wrists). During development these came from the robot's own software stack, activated on the NX with an `env.sh`, with the variable that would let the vendor stack claim `rt/lowcmd` cleared (`unset R1D_ARM_LOWCMD`).
- Push `src/r1d_plates/`, `config/poses.json` and `config/plans/side_blue.json` to the NX with `scripts/deploy.sh`. `preflight` compares file hashes on the laptop and the NX and prints `CODE MATCH` only when they agree.

### 2.3 Controller

- **Exactly one controller process.** `r1.sh ctl` and `scripts/start_controller.sh` both check for a running process first and never start a second one.
- The controller owns the motors: the upper body through `rt/lowcmd` (waist 13, left arm 15–21, right arm 22–28, head 29 pitch / 30 yaw, grippers 31 left, 33 right), base and lift through `rt/cmd_vel`. Main loop 200 Hz, base and lift at 50 Hz.
- Speed caps: 0.20 m/s linear, 0.40 rad/s angular. The task uses much less: 0.04–0.05 m/s carrying, 0.02–0.03 m/s for the small steps at the counter, 0.10–0.18 rad/s turning.
- Built-in protection: any joint with |setpoint − measured| > 0.35 rad freezes at the measured pose; `lowstate` older than 0.1 s stops streaming; no client message for 3 s during an action stops the base / holds the arms; base and lift commands time out; a turn whose heading changes by less than 0.02 rad in 3 s is reported as stalled (`BaseStall`).
- **If the `rt/lowcmd` stream stops, raised arms fall.** Before stopping the controller, bring both arms to the hanging pose and release them.
- The controller on the robot was changed on 2026-11-20, after the 2026-11-14 success; the packaged file keeps the 11-14 setting but has not run on the robot, so it must be re-validated there (see [`validation.md`](validation.md)).

### 2.4 Perception service

- `see.py --loop` computes from the head stereo camera, about once per second: colour, centre and radius of each plate, table height, table edge position and yaw. Results go to `~/r1see/latest.json`, overlays to the dashboard. Read-only; it never commands motion.
- Accuracy: lateral error up to 8–9 cm (measured 2026-11-13). Used for coarse docking only; from `above` on the image decides.
- The counter edge is also measured directly from the head image by `edge_cam.py` (works while a held plate hides the middle of the view).

### 2.5 Recording dashboard (not included)

The skill depends on a recording dashboard resident on the NX that provides:
- `GET /snap/head.jpg`, `/snap/wrist_left.jpg`, `/snap/wrist_right.jpg`: current snapshots;
- `GET /rec/start?label=…`, `/rec/stop`, `/rec/status`: start, stop and status of a recording (`recording`, state and frame rate per source);
- an event endpoint: `events.py` posts the process log there, and `NOTE_T` / `NOTE_D` become subtitles this way;
- **a stop button**: ends the running task script and releases the controller, so both arms hang with motors unpowered (a held plate drops). It only knows the scripts on its list; steps outside the list have to run through a wrapper to be stoppable.

Every command that moves the robot checks the recording state first and refuses if nothing is being recorded (`RECORDING NOT RUNNING - refusing to move the robot`).

### 2.6 Before starting

- Unplug the charging cable. On 2026-11-12 the motors lost torque once while charging (cause not proven; on 2026-11-18 about 1.5 hours of motion while charging went without loss).
- The third-person view must show the robot, the three plates and the counter behind.
- At power-up, before engaging, both arms should hang freely; `start` checks this.

## 3. `r1.sh` verbs

Call: `[NOTE_T='title' NOTE_D='detail'] bash scripts/r1.sh <verb> [args]`. `R1_DRY=1` prints the script that would run on the NX and sends nothing. Without arguments it lists all verbs.

Conventions: `nudge` moves the hands in the torso frame, X forward, Y left, Z up, in millimetres; `shift` uses the same frame in metres. Angles in radians, + = left (counter-clockwise).

Except for `preflight`, `ctl`, `rec-*`, `note`, `snap` and `status`, every verb copies the three snapshots to the laptop when it finishes.

### 3.1 Read-only and services

| Verb | Args | Effect / output |
|---|---|---|
| `preflight` | — | Controller process present; motor faults and max temperature; battery; controller state; perception age and plate readings; recording state; NX vs laptop code hashes → `CODE MATCH` or `CODE DIFFERS` |
| `ctl` | — | Starts a controller in tmux `ctl` only if none is running, waits 7 s and prints `CTL ok … active … lowstate age …` |
| `rec-start` | `LABEL` (letters, digits, underscore) | Starts one recording; refuses a second. Prints `REC recording True …` |
| `rec-status` | — | Recording or not, sources |
| `rec-stop` | — | Stops the recording; only at the very end |
| `status` | — | Controller engaged, lift height, waist, gripper readings; pick state (docked, next checkpoint, holding, accumulated nudges); counter state (carried, place phase) |
| `snap` | — | Refreshes the snapshots only |
| `note` | needs `NOTE_T` | Posts a note to the dashboard only |

### 3.2 Start and finish

| Verb | Args | Effect |
|---|---|---|
| `start` | — | If the controller is not engaged: clears the previous run's state files (backups `.bak_<time>`) and moves aside previously learned start values → engages from the hanging pose, moves the head to confirm the motors have torque, straightens the waist → measures the table edge and, if the base front is less than 0.32 m away, backs off to about 0.40 m (at most 0.38 m) → both arms to the initial pose, lift 530. Last line on success `INIT: active True`. If the table edge cannot be read, the arms are not raised (`STOP: could not read the table distance`) |
| `park` | `[M]`, 0–0.38 m, default 0.30 | Checks first: refuses with a plate in the hands or with the arms not at the initial pose (`STOP: …`). Then backs off M metres, lowers the arms to the hanging pose and releases. Success `PARKED: active False`. With less than half a metre behind the robot use `park 0` |
| `abort` | — | Opens the jaws → backs the hands out along the approach (about 4 cm) → up about 6 cm → initial pose. Success `ABORTED` |

### 3.3 Picking

| Verb | Args | Effect |
|---|---|---|
| `look` | — | Current perception: `[forward, lateral]` per plate (m, lateral + = left), table edge. Also updates the guard's table model |
| `dock` | `blue\|pink\|purple` | Puts the base square in front of that plate: if the lateral offset is outside ±7 cm it sidesteps (turn 90°, drive, turn back; at most twice per call), then drives straight to the planned distance with a small waist correction; loads the grasp plan with both hands starting about 3.5 cm wider than the rim. Success `DOCKED <colour> waist … resid … edge …`. Failures: `plate not seen`, `did not converge`, `plate out of reach` (rim more than about 20 cm from the table edge). Timeout 300 s |
| `go` | `1\|2`, default 1 | Advances one or two checkpoints: `ready → above → pre → insert`. Stops at `insert` (the next step closes the jaws and must be `grasp`). Success `CHECKPOINT <name>`; otherwise `STOPPED - no checkpoint reached` |
| `nudge` | `left\|right\|both DX DY DZ`, mm, each ≤ 20 | Moves the hand(s) now and applies the same offset to the remaining waypoints. Relative to the commanded position. Too large or at a joint limit → `refused` |
| `grasp` | — | Closes (command 0.54, held about 2.5 s) → checks the reading and stops if empty (`GRASP NOT CONFIRMED`) → hold command = reading where the close stalled + 0.02 → lifts 3 cm → pulls the plate 9 cm toward the body → plans the carry. Success `GRASP DONE held True plan True`. Gripper readings: fully closed 0.50, empty 0.50–0.52, holding a plate 0.62–0.78 |

### 3.4 Carrying and placing

| Verb | Args | Effect |
|---|---|---|
| `carry` | — | Lifts, waist to 0, backs off to mid-aisle (measured about 0.40 m, computed from the table edge measured at docking) → turns 90° + 90° (left by default, two segments on absolute heading, each checked; if it does not turn, backs off 12 cm more and retries, then tries the other direction) → head camera measures the counter edge slope and, if off by 1.5°–17°, turns back and measures once more (`SQUARE slope A -> B`) → drives the first leg by the measured edge, leaving about 10 cm → stops. Success `CARRY DONE edge_now … stand … remaining R`. Does not drive forward if the camera did not see the counter edge (`COUNTER EDGE NOT SEEN`). Measured 60–66 s |
| `leg` | `D`, m, + = forward, \|D\| ≤ 0.12 | One small guarded base step. Success `LEG DONE moved …` |
| `shift` | `DX DY`, m, each ≤ 0.06 | Moves the held plate with both hands (+Y = left). May be repeated. Too large → `refused` |
| `waist` | `RAD`, + = left, 0 = straight | Turns the waist, swinging the held plate about the waist axis. Re-declares the counter edge and rear space before and after (turning the waist changes the heading reading). Success `WAIST DONE +0.xxx`. The script accepts \|RAD\| ≤ 1.0, but the waist's mechanical stops were measured at +0.596 / −0.620; stay within ±0.55 |
| `side` | `D`, m, + = left, 0.03–0.60 | Moves the base sideways with the plate held: back to the aisle → turn 90° toward that side → drive → turn back → square up → approach again. Success line as for `carry`. **Never run on the robot** |
| `turn` | `RAD`, + = left, 0.02–0.40 | Small in-place heading correction, checked against the heading. Success `TURN DONE ±0.xxx`. **Never run on the robot** |
| `head` | `PITCH YAW`, rad; pitch + = down, yaw + = left | Turns the head, then refreshes the snapshots. Pitch range −0.10 … 0.578 (0.80 was refused). Standard angles: `0.35 0` at the pick table, `0.30 0` at the counter. **The verb itself never ran on the robot** (the head step it calls did) |
| `place` | — | Lowers onto the counter until contact, opens, moves both hands out level, backs off 15 cm, arms to the initial pose; also straightens the waist if it was turned. If the planned retreat is refused it switches to "left hand back 4 cm toward the plate, both hands straight up 6 cm". Success `PLACE DONE` |
| `ret` | — | Straightens the waist if needed → back to the aisle → turns 90° + 90° (right by default, each checked) back to the pick table → lifts to travel height. Success `RET DONE`. Measured 32–33 s |

## 4. State files on the NX (`~/r1ctl/`)

| File | Content |
|---|---|
| `desk.json` | Table height, edge position and yaw, rear space, odometry reference (the guard's table model) |
| `sidepick_state.json` | Current plan, next checkpoint, holding, accumulated nudges, waist, docked / carried |
| `kitchen_state.json` | Carry plan, place phase (hover / done / …) |
| `runlog.jsonl` | Duration and result of each stage, appended |
| `log/<time>.jsonl` | Controller log: every command, every event, state at 10 Hz |

`start` clears the pick and counter state files (with backups). Plate positions, table edges, headings and hand offsets from a previous run must never be reused.

## 5. Common output lines

| Line | Meaning |
|---|---|
| `GUARD REFUSED …` | The collision guard refused the step (would hit the table / too close / base front past the edge). Nothing moved |
| `CONTACT STOP` | A joint's tracking error exceeded 0.07 rad during a move, treated as contact; the arm holds at once. Setting the plate down relies on this |
| `refused: X mm, dq Y` | Inverse kinematics or joint limits do not allow the step |
| `TURN +1.57 rad -> heading changed +1.5x` | One turn segment and its heading check |
| `SQUARE slope A -> B` | Squaring the body to the counter edge |
| `REAR NOT CHECKED drive …` | Backward moves do not check the rear space; this line is printed instead; not an error |
| `RECORDING NOT RUNNING - refusing to move the robot` | Not recording; nothing moved |
