# Architecture

English | [中文](architecture.zh.md)

## 1. Layers

```
LLM agent (reads SKILL.md, looks at snapshots, decides the next verb)
   │  bash scripts/r1.sh <verb> [args]             laptop
   ▼
scripts/r1.sh  ── ssh (MAC checked first) ──►  short-lived script on the NX
   │   (1) posts NOTE_T / NOTE_D to the dashboard (subtitles)
   │   (2) runs the task module (with a timeout)
   │   (3) refreshes the three snapshots and copies them to the laptop
   ▼
Task layer (NX, one short process per verb)
   grasp.py      look / checkpoint go / nudge / abort, pick session state
   stages.py     dock / grasp / carry / carry2 / leg / ret, writes the run log
   counter.py    carry planning / shift / waist / place
   startpark.py  engage / back off / raise arms / park
   edge_cam.py   counter edge from the head image
   events.py     process log to the dashboard
   ▼
guard.py  collision checks + contact stop + odometry factor (every arm / lift / base motion goes through it)
kinematics.py  inverse kinematics
   ▼
client.py  controller client (JSON lines over TCP, 127.0.0.1:7777; turn stall detection)
   ▼
controller/r1ctl_ff.py  real-time daemon, owns the motors, 200 Hz
   │  rt/lowcmd (waist, arms, head, grippers)   rt/cmd_vel (base, lift)
   ▼
R1-D motors (unitree_sdk2py / DDS)

Side paths: perception/see.py (systemd service, ~1 Hz) ──► ~/r1see/latest.json ──► task layer, guard
            recording dashboard (port 8099, not in this package): snapshots, recording, events, stop button
            planning/side_pick.py (offline) ──► config/plans/side_blue.json
```

## 2. What each layer does

**Agent**: makes only the judgements that need a look — which plate next, whether the grippers are on both sides of the plate in the head image, whether the upper finger has cleared the rim in the wrist images, whether a hand is pushing the rim, whether there is enough room at the counter. It never sends joint angles, only `r1.sh` verbs.

**`r1.sh`**: the single entry point. Fixed arguments live here (turn direction, per-verb timeouts) and malformed arguments are refused. It runs on the laptop and turns each verb into a script executed on the NX.

**Task layer**
- `grasp.py`: staged execution of the two-handed side pinch. A session loads a pre-computed plan (waypoints `ready → above → pre → insert → close → lift`, each carrying the waist angle and gripper opening); `go` runs to the next checkpoint, `nudge` adds an offset to the current and remaining waypoints (relative to the commanded position), `abort` opens, backs out along the approach, lifts and returns to the initial pose. The arms leave the operator-taught initial pose (`config/poses.json`) only for the grasp.
- `stages.py`: chains the stages. `dock` squares the base to the plate and sidesteps if needed; `grasp` closes, checks for an empty close, lifts, pulls in and plans the carry; `carry` backs off, turns in two heading-checked segments, squares to the counter edge and drives the first leg by the measured edge; `leg` small steps; `ret` returns. Each stage's duration and result is appended to `runlog.jsonl`.
- `counter.py`: planning with the plate held (swept radius during the turn, back-off), `shift` and `waist` at the counter, and `place` (lower to contact, open, move hands out, back off, straighten).
- `startpark.py`: start-up and shut-down steps (`start` and `park`). Runs through a wrapper so the dashboard stop button can end it; these are the only steps that first confirm that a recording is running. No other verb checks the recording.
- `edge_cam.py`: with a plate held, the middle of the view is blocked and the perception service's edge finder fails; this finds the dark line under the counter lip in side columns of the head image and computes the edge from the camera model.

**`guard.py`**
- Table model (`desk.json`: height, edge position and yaw, rear space) from perception or measured on the spot. After the base has moved, the edge is dead-reckoned with a margin that grows with distance driven.
- Arm motion: every hand / forearm point along the whole path must be either outside the table footprint or above the top by a clearance; checked in segments along the path.
- Driving forward: including about 1.5 cm of coasting after a stop, the base front must stay at least 3 cm from the table edge. Backing off does not check the rear; it prints `REAR NOT CHECKED`.
- Contact stop: during an arm move, any joint with |measured − setpoint| above that move's `tol` holds at once (`CONTACT STOP`). The default is 0.07 rad (`CONTACT_TOL`); the call sites pass 0.05 (`nudge`, `shift`, the `place` descent, the `go` waypoints next to the plate), 0.06 (`place` retreat, `abort`), 0.08 (`waist`, the 9 cm pull-in after `grasp`), 0.12 (return to the initial pose after `place`, `ret`'s waist) and 0.15 (`start`'s `init`). Placing relies on this to detect touching the counter (0.05 during the descent).
- Odometry: true metres / `odom_k_odo` (`config/robot.json`) are passed to the controller.

**`client.py`**: sends JSON commands, reads state. During a turn, less than 0.02 rad heading change in 3 s is a stall and stops the base; a final heading error above max(0.10 rad, 15% of the commanded angle) also raises `BaseStall`.

**Controller `r1ctl_ff.py`**: a separate process that owns the motors (so task and perception processes do not compete with the control thread for Python's GIL). Commands: `state`, `engage`, `release`, `move` (synchronised minimum-jerk to joint targets), `hold`, `base`, `turn` (closed loop on IMU heading), `drive` (closed loop on integrated base speed, holding the starting heading), `lift`, `stop`, `busy`. Protection: tracking error > 0.35 rad freezes; `lowstate` older than 0.1 s freezes the running motion segment and keeps streaming the hold setpoints (event `lowstate_stale_hold`), and only a gap longer than 1.5 s (`STALE_RELEASE_S`) stops streaming (event `lowstate_stale_release`); no client message for 3 s stops / holds; command timeouts; lift limits. Heading comes from `rt/secondary_imu`.

**Perception `see.py`**: head stereo, about 1 Hz. A colour blob says which plate and roughly where; the far and side outline is then projected onto the plane "fitted table + plate height" and fitted with a circle for centre and radius. It also outputs table height and table edge. Read-only, never commands motion.

## 3. State on the NX

| File | Written by | Read by |
|---|---|---|
| `~/r1see/latest.json` | perception service | task layer, guard, `edge_cam.py` |
| `~/r1ctl/desk.json` | guard (from perception or measured) | guard, counter |
| `~/r1ctl/sidepick_state.json` | grasp | stages, counter, `r1.sh status` |
| `~/r1ctl/kitchen_state.json` | counter, stages | stages, `r1.sh status` |
| `~/r1ctl/runlog.jsonl` | stages | humans |
| `~/r1ctl/log/<time>.jsonl` | controller | humans |

`start` clears the pick and counter state files (with backups). Design rule: plate positions, robot position, table edge, hand-to-rim offsets and heading are measured fresh every time and never carried over (reusing the previous run's hand offsets caused the repeated failures of 11-12 afternoon).

## 4. Data flow for one plate

1. `look`: reads `latest.json`, aggregates the fresh perception cycles (median per plate) and prints every plate it found, one line each; it neither sorts them nor picks one. Which plate to take first is the agent's decision (`SKILL.md`: the largest lateral value is the leftmost plate).
2. `dock colour`: reads plate position and table edge → if the lateral offset is outside ±7 cm, "turn 90°, drive, turn back" (each segment through guard) → drives straight to the planned distance (plate centre about 0.49 m from the waist axis: the plan's target radius `r0`, 0.488 m) → small waist correction → loads `side_blue.json`, hands starting about 3.5 cm wider than the rim. Prints `waist` and `resid` (the distance the base could not cover, added to the arm reach).
3. `go 2` twice: `ready → above`, the agent checks the head image; `pre → insert`, the agent checks both wrist images.
4. `nudge`: decided by the agent from the images, millimetre steps, through guard and the contact stop.
5. `grasp`: close at 0.54 → check reading for an empty close → hold command = reading + 0.02 → lift 3 cm → pull in 9 cm → counter plans the carry.
6. `carry`: lift, waist to 0 → back-off computed from the table edge measured at docking (about 0.40 m) → left 90° + 90° (client stall detection + per-segment check in stages; on failure back off 12 cm more and retry, then the other direction) → `edge_cam` measures the counter edge slope; if off by 1.5°–17°, turn back (`SQUARE`) → drive forward by the measured edge, leaving about 10 cm → stop.
7. `leg`: the agent decides the remaining distance from the head image.
8. At the counter: the agent checks the head image and uses `shift` / `waist` if needed.
9. `place`: lower until contact stop → open → hands out → back off 15 cm → waist and arms straightened.
10. `ret`: right 90° + 90° back to the pick table.

## 5. Stop paths

- Dashboard stop button: ends the listed task scripts → controller `release`: unless both arms are already low, the controller first drives them down to the hanging rest pose (event `release_lowering_first`; that move does not go through `guard.py`, so the hands can sweep past the table edge or objects), then stops streaming, so the motors end up unpowered. No retreat, no backing off, no gripper motion. A held plate can still drop.
- Steps not on the list (start-up, shut-down) run through a wrapper that checks the controller's events before each motion and exits when it sees a stop.
- The controller's own watchdogs (tracking error, stale lowstate, lost client, command timeouts) are independent of the dashboard.
- A software stop does not replace the hardware emergency stop.
