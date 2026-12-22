---
name: r1d-meeting-room-tidy
description: >-
  Operate a real Unitree R1-D (wheeled base, lift, waist, two 7-DoF arms, Dex1 grippers, head stereo camera and two
  wrist cameras) to tidy a meeting room: the operator says one sentence, then the agent looks at the pictures and
  decides what to do first, where to stand, how to walk there, how many jobs to do and when to stop - open the door
  and go in, put pens into the pen holder, take water from the box to the seats that have none, put the
  air-conditioner remote into the box on the wall, push offset brochures into one stack, throw a lying empty bottle
  into the bin, go out, switch off the light and close the door. Every motion goes through scripts/mr.sh; the manager
  looks at the pictures, chooses the next job and hands it to a sub-agent, which follows the steps of that kind of job
  in references/jobs/. Use when the operator says "tidy the meeting room".
license: Apache-2.0
compatibility: >-
  Requires a laptop with ssh access to the robot computer (Jetson Orin NX) and bash (requirements.txt), and a robot
  with the vendor environment, a camera snapshot service (default port 8099) and the camera stack. A site for the room has to be built
  first (references/mapping.md). Offline checks need no hardware.
metadata:
  robot: R1-D
  version: "1.0.0"
  language: en
---

# R1-D: tidy the meeting room (manager + sub-agents)

English | [中文](SKILL.zh.md)

Safety boundary: [safety.md](safety.md).

Use this skill directory as the working root. You are driving a real robot: send the commands below and decide the next step from the last lines of each command's output and from the pictures.

**Entry**: the operator says one sentence, "tidy the meeting room". That is the whole instruction. From then on you decide everything from the pictures: what is on the table, which job to do first, where to stand, how to walk there, how many jobs to do and when to stop. Nobody gives you an order of jobs or a route; if you find yourself waiting for one, take a picture instead.

**The loop**: look at the whole room → identify the jobs → choose the nearest / most obstructive one → hand it out → when it is done, look again from where the robot stands → repeat. When a look round the table shows nothing left, finish: out of the door → switch off the light → close the door → `park`.

**Preconditions**: `.env` filled in from `.env.example` (robot address, user, password, network MAC); the controller and the camera snapshot service are running on the robot; the site of this room has been built (`room new` → `site table_h` → `survey` → `stops make` → `mark`, see `references/mapping.md`) and is on the robot (`bash scripts/mr.sh room use <name>`).

**Two things to know first**:
- A camera snapshot service must be running on the robot (default port 8099, `R1_NX_POV_URL`; not part of this package): the wrist picture of every grasp and the pictures of the `door` verbs are fetched from it, so without it grasping and opening the door cannot be done. `view`, `point` and `scan` take their pictures from the raw head stream, not from the service (that stream `preflight` does not check), but `scan` and a `view` with angles ask the service for the recording state before they move - a plain `view` and `point` do not. It also answers whether a recording is running (`/rec/status`): **the verbs that move refuse while none is** (`RECORDING NOT RUNNING - refusing to move the robot`). 37 of the 48 verbs ask before they send anything; the 11 that only read or register (`status` `todo` `bin` `point` `survey` `mark` `here` `thing` `wall` `stops` `nogo`) do not, and `view` asks only when it is given an angle. After a refusal the verb itself sends no motion, but the cleanup at the end of the command may still turn the head back to the front. `bash scripts/mr.sh rec-start <name>` starts a recording on it, `rec-status` shows it and `rec-stop` ends it.
- No route, no order of jobs and no place names are prescribed (apart from the names the program's own `stops make` gives to the places it works out from the map: `n_mid`, `e_mid`, `w_mid`, `s_mid`, `<edge>_pre`, `ne` / `nw` / `sw` / `se`, `bin_a` … `bin_d`). The other places are the ones saved in the site on the robot (`mr.sh mark` lists them) and are called by the names the user gave them. The package ships no site: the first time you use it in a room, build one yourself with `room new` and `survey` as in `references/mapping.md`.

## 0. Two roles

| Role | Who | What it does | Reads |
|---|---|---|---|
| Manager | The main session | Starts the work, looks at pictures to identify jobs, chooses the next one, hands it out and watches it, checks, keeps the ledger and finishes. Does not grip things itself | `references/whole_run.md`, `references/patrol.md`, `references/base_rules.md` |
| Sub-agent | A new one for every job | Does one job following the steps of that kind of job: walk, approach the table, look at pictures, act, finish, hand back | `references/subagent_rules.md`, `references/briefs/<job>.md`, `references/jobs/<job>.md` |

Kinds of jobs: `door_open` open the door, `pen` pen into the holder, `water` refill water, `remote` remote into the box, `brochure` push the brochures into a stack, `bottle` lying bottle into the bin, `light` out and switch off the light, `door_close` close the door. A room has the kinds its pictures show; the kinds that are not there are not done.

## 1. Hard rules

1. **A verb that moves refuses while no recording is running** (`RECORDING NOT RUNNING - refusing to move the robot`): `bash scripts/mr.sh rec-start <name>` first (`rec-status` shows it, `rec-stop` ends it; `rec-start` refuses a second take); `MR_NO_REC=1` on the robot side skips the check (debugging only). **During a run do not change code, do not `bash scripts/deploy.sh` (it refuses while a recording runs), do not restart services.**
2. **Only use the verbs of `scripts/mr.sh`**; no ad-hoc scripts, no motion over raw ssh.
3. **Only one session drives the robot at any time.** After handing out a job the manager sends no command that moves the robot until the sub-agent hands back (the read-only `status` `stats` may be sent).
4. **Arms down while walking or just looking**; raise the arms only to work. With nothing in the hands, `down` first and then walk.
5. **With something in the hand** do not `park`, do not let the controller `release`, do not stand still thinking; if it really cannot be done, put the thing back on an empty patch of table and hand back.
6. **The program says "out of reach / no solution"** → change a number, switch hands, move half a step and keep trying, with no limit on the number of tries. **The program says "there is a motor fault" (`FAULTS` not empty)** → send nothing more and tell the operator at once.
7. **Where a person-placed thing is and which way it points is read only from this run's pictures**; fixed things such as the table, the saved places, the bin, the box, the door and the switch use the numbers saved in the site.
8. **Before grasping / placing, the head faces the target** (`view pitch yaw` to aim, then `point`).
9. **Emergency stop**: `bash scripts/mr.sh stop` (two commands to the controller on the robot, port 7777: `stop` ends the running command and zeroes the base, then `release` **drives both arms down to the hanging pose** without the guards of `down` and then stops streaming - nothing here checks that the motors are disabled after that or when whatever is in a hand drops; `safety.md` has the details). Afterwards `status`; to carry on, `start` first.

## 2. Sending commands

```bash
MR_WHO=<job name> bash scripts/mr.sh <verb> [args…]
```

- `mr.sh help` prints the verb table of `src/mr.py`, from the `status` line to the `park` line (`turn` and `drive` share one line), and then its own lines for `view` and `charge`, which that table does not have (`docs/operation_manual.md` has them); `mr.sh dry <verb> …` does a dry run on the robot and sends no motion.
- Beyond the verbs the jobs use, the robot has the whole verb set of the run this package was built on (48 verbs): the patrol loop round the table (`patrol`), finding the table (`search` / `approach`), looking round the room (`inspect`), to-do notes (`todo add …` / `todo done N`), the charging draft (`charge`), and the first-version door verbs (`door push` / `grab` / `pull` / `release`, never run on the robot); the closing side has `door close` (the whole closing in one command), `door rest` and `door latch`. The jobs below use `go`, `view`, `point`, `scan`, `near`, `pick`, `into`, `place`, `drop`, `gather`, `door …`; `docs/operation_manual.md` has every verb.
- `mr.sh keep name [picture name]`: keeps a copy of `peek/<picture name>.jpg` as `peek/keep/<month day>_<hour minute>_<name>.jpg` (the next command overwrites the picture of the same name in `peek/`).
- Read the last line of every command: `XXX DONE …` / `XXX FAILED: …`; `PICK DONE WAITING …` = stopped half-way, waiting for you to look at the picture. **`DONE` does not mean it worked; read the words after it** (`NOT HELD`, `NOT CLOSED`, `edges not understood`, `LOW MATCH`, `STOPPED: …`; only `STOPPED: SHUT` is good). `RECORDING NOT RUNNING` = nothing was sent, start a recording on the camera snapshot service first.
- Every motion command copies its pictures to `peek/` when it ends. **Read the pictures of this command**: Read them after the command has returned.
- Run motion commands in the background and poll the output at short intervals, so the operator's messages and "stop" can get through; for `go`, `door …` and `start` set the timeout of the terminal command to 300 s or more.
- Every command leaves one line in `runs/cmd_live.log` (time | who | time taken | command | result line).

Arguments, ranges and effects of every verb: `docs/operation_manual.md`.

## 3. Starting work (do not move the robot before the operator says "start")

1. `bash scripts/mrd_start.sh`: keeps one connection to the robot on the laptop (commands can still be sent when it is not up, each one is only about 6 seconds slower).
2. `bash scripts/mr.sh preflight`: `FAULTS []`, `CODE MATCH`, `SNAP ok` (the camera snapshot service answers; without it there are no head / wrist pictures), `REC ok` (a recording is running; without it the verbs that move refuse), last line `MRD ok`.
   - `CTL NOT RUNNING` → `mr.sh ctl`.
   - `SNAP NOT ANSWERING` → start the camera snapshot service on the robot (port 8099, `R1_NX_POV_URL`) and run `preflight` again.
   - `REC NOT RUNNING` / `REC UNKNOWN` → `bash scripts/mr.sh rec-start <name>` first; nothing was sent.
   - `CODE DIFFERS` → do not push code; tell the operator and let him decide whether to push (`bash scripts/deploy.sh`).
   - `PACKAGE NOT ON THE ROBOT` → `bash scripts/deploy.sh`.
   - `NO MAP on the robot` → `bash scripts/mr.sh room use <name>` (the site of this room; a room that has not been mapped yet is built as in `references/mapping.md`).
3. `mr.sh mark`, `mr.sh nogo`, `mr.sh status`, `mr.sh site`: the places a run needs are there (both sides of each seat, in front of the water box, in front of the box on the wall, in front of the bin, inside and outside the door, the standby point), the keep-out areas are the ones the venue needs, and `map_only ON` is at the end of the `site` result line. If it is not there: send `mr.sh site map_only 1` (this skill assumes `go` plans on the saved map alone, see `references/mapping.md`), then `site` again.
4. Tell the operator "ready", **then stop and wait for him to say "start"**.

After the operator says "start":

5. `mkdir -p pics/<run name>` → in your first sentence tell the operator the picture folder. From now on a recording must be running on the camera snapshot service (port 8099, `R1_NX_POV_URL`) — the verbs that move refuse while none is (`RECORDING NOT RUNNING - refusing to move the robot`); `bash scripts/mr.sh rec-start <name>` starts one, `rec-status` shows it, `rec-stop` ends it.
6. `mr.sh here <the saved place where the robot is>` (or `here X Y heading`): it needs `confirmed by the lidar` and a match of 90 % or more.
7. `mr.sh start` → `mr.sh down`, then `mr.sh grip left`, then `mr.sh grip right`, then `mr.sh front`.
8. If the robot is still outside the room: go to the saved place in front of the door (or `go X Y heading`), `view 0.05 0` to see the door and both leaves → send "start" to the door-opening sub-agent. If it is already in the room: start the loop from where it stands.

**Do not send any `survey`, any `stops make`, or `scan` to start over during the run.**

## 4. The loop (no fixed order, no fixed route)

1. **Look at the whole room** from where the robot stands: `view` from the saved places round the table until the whole table has been seen. A distant look only lists "what might be there".
2. **Identify the jobs** from the pictures: pens outside the holder, seats without water, a remote on the table, brochures not in one stack, a lying empty bottle. Before concluding "nothing here", take a picture with that spot within 1 m straight ahead.
3. **Choose the next one yourself**: the nearest to the robot, and of equal distance the one that blocks another job or sits closest to a table edge the hand can reach (the middle of the table is out of reach from every side). One job at a time.
4. **Hand it out** (section 5), watch it, check it. A job that did not work stays on the list; change one thing and try again, or leave it and say so.
5. **Look again from where the robot stands** and repeat. Walk round the table one station at a time when nothing within reach is left, until a full lap shows nothing.
6. **Finish** when the lap is clean (section 6).

## 5. Handing out jobs

- **Open a new sub-agent for each new job**; an agent that did the previous job is not reused for a new job. **If the same job did not work: keep using the same window**, tell it which point to change and let it carry on.
- At the thing: `view 0.5 0` → identify the job → `keep` → say one sentence to the operator → send "start", within 1 minute. The manager does not send `point` and does not send `go` to get the thing in front: that is the sub-agent's job.
- **Send only the two fixed texts** (section 4 of `references/whole_run.md`: the pre-warm text and the start text, each with its brief file name), fill in only what is in angle brackets, add not a single word more. That page is the only place the two texts are written; do not retype them from memory. The job name (`MR_WHO`) is the file name of the brief without `.md`: `door_open`, `pen`, `water`, `remote`, `brochure`, `bottle`, `light`, `door_close` (the table at the end of section 4 of that page).
- Right after sending "start", start in the background `WATCH_QUIET_S=120 bash scripts/watch_job.sh 12 <job name>`, and look at its last three lines every minute. If it stops to think or hands back to ask: **tell it on the spot which command to send next** (the one further on, in the order of its own brief); do not pull the hand back for it, do not make up numbers.
- The sub-agent hands back `RESULT / DID / STATE / LEFT / PICTURE / NEW`. For jobs that put something into a container (pen holder, box, bin) also look at the floor. A job whose picture is not good enough is handed out again on the spot.

## 6. Finishing

The lap shows nothing left → the light sub-agent (it walks out of the room by itself) → read the picture of the room (dark) → the door-closing sub-agent → read the `door_held` picture → `park` (sent on its own) → `stats`.

- Run ledger `runs/<month day>_<run name>_<hour minute>.md` (one line per place and per job, clock times copied from `runs/cmd_live.log`); confirmation pictures in `pics/<run name>/`; the report as the last message (result first, how many minutes each job took).
- What this run taught: if the way of doing things changed, change the steps in `references/`; write the course of events and the reasons into the run ledger and the report. Change only documents and the code on the laptop; do not touch the robot, do not push code.

## 7. When things go wrong

| Seen | What to do |
|---|---|
| `not engaged` with `FAULTS []` | The controller has not taken over (after `park`, after `stop`, after a controller restart, or it let go by itself). The manager: `status` → `start` → `down`, then carry on. Sub-agent: hand back at once |
| `MOTOR FAULT` / `FAULTS` not empty | Stop sending motion commands, tell the operator at once (it needs a power cycle) |
| `joints did not arrive` | `status` to see `FAULTS`; no fault and the arm is in place: write it into `NEW` and carry on |
| `GO FAILED: no way …` / `only 0.NN m from something` | `view 0.25 0` to look at that patch of floor; if the picture shows it empty, send the same command with `force` added. No `survey`, no `scan` |
| Position lost (`LIDAR FIX REFUSED`, `LOW MATCH`) | `view` to see clearly where it is → `here` without a name → `here X Y heading`, needs 90 % or more |
| `kept back: tall thing` | Something registered is in the way: with both arms in the INIT pose send one `scan` with no arguments to clear the registrations, point again, approach again |
| Something was knocked over / fell off the table | Stop, look at one picture, hand back, write clearly which command it was after; the robot cannot pick up things on the floor |

## 8. Limits

- No route, no order of jobs and no place names are prescribed (apart from the names the program's own `stops make` creates); the run is driven by the pictures. The other places are the ones saved in the site on the robot; the package ships no site, so the first time you use it in a room build one yourself with `room new` and `survey` (`references/mapping.md`).
- The door and light verbs support one type of door and switch only (double door of about 0.87 m leaves swinging into the room, two-rocker switch beside the frame); the positions of the box on the wall, the switch, the door and the bin are site numbers to be measured again in another room.
- The calibration model and the constants in `src/` are those of the robot this package was built on; another R1-D uses its own (`README.md`, "Another room / another R1-D").
- The camera snapshot service on the robot (default port 8099, `R1_NX_POV_URL`) is separate from this package; the wrist picture of every grasp and the pictures of the `door` verbs come from it, and so does the recording state the verbs that move check before they move (37 of the 48 verbs; the 11 that only read or register are listed in `safety.md`). `view`, `point` and `scan` take their pictures from the raw head stream, not from the service; `scan` and a `view` with angles ask the service for the recording state before they move, a plain `view` and `point` do not. `bash scripts/mr.sh rec-start <name>` / `rec-status` / `rec-stop` talk to that same service.
- The hands reach only about 25 cm in from the table edge; the middle of the table is out of reach from every side.
- While standing and working, the controller's heading reading drifts by itself (a few degrees to tens of degrees); the position is whatever the lidar measures.
- The robot cannot pick up things that have fallen on the floor.
- Relies on an operator on site and an emergency stop.

## 9. Further reading

- `references/whole_run.md`: the manager's page for one run: starting work, handing out jobs, finishing, and the two fixed hand-out texts.
- `references/base_rules.md`: the rules that apply to all jobs, saved places, locating from pictures, measured limits, the general failure table, the hand-back format.
- `references/patrol.md`: how the manager looks at the room, identifies jobs, chooses the next one, hands it out, watches and checks.
- `references/jobs/*.md`, `references/briefs/*.md`: the steps and the brief of each kind of job.
- `references/mapping.md`: how to build the site of a room, put one back, keep another copy.
- `docs/operation_manual.md`: environment, services, arguments and ranges of every verb.
- `docs/architecture.md`: layers, state files, the data flow of one job.
- `docs/validation.md`: what a venue must satisfy, what the skill can do, known limits.
- `safety.md`: the safety requirements of this skill.
