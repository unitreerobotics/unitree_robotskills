---
name: r1d-plates-to-counter
description: >-
  Operate a real Unitree R1-D (wheeled base, lift, two 7-DoF arms with Dex1 grippers) to pick three plastic
  plates (blue, pink, purple) off the dining table in front of it one at a time with a two-handed side pinch
  on the rim, turn 180 degrees and lay each one flat on the kitchen counter behind it. Every motion goes
  through scripts/r1.sh; before each grasp the model judges the wrist-camera images itself and nudges the
  hands. Use when the user asks to clear the three plates to the counter with this repository.
license: Apache-2.0
compatibility: >-
  Requires a laptop with SSH access and bash (plus requirements.txt) and a Unitree R1-D running the controller,
  perception service and recording dashboard on its Jetson Orin NX. Offline checks need no hardware.
metadata:
  robot: R1-D
  version: "0.1.0"
  language: en
---

# R1-D: three plates from the table to the counter behind

English | [中文](SKILL.zh.md)

Safety boundary of this skill: [safety.md](safety.md).

Use this skill directory as the working root. You are driving a real robot: send the commands in the order below and decide the next step from the last lines of each command's output.

**Done when** all three plates lie flat on the counter, none dropped, none on top of another. No dishwasher alignment, no stacking.

**Preconditions**: `.env` filled in from `.env.example` (NX host, user, password, network MAC); the controller, the perception service and the recording dashboard are running on the robot (see `docs/operation_manual.md`). The code in this directory is a re-organisation of the version that succeeded on the real robot on 2026-11-14 (see `docs/validation.md`).

## 0. How to work

- **No preliminary tests or calibration** (camera offset, hand height, gripper opening, trial grasps). The first plate is the test; if it is not held, follow section 5. The only start-up measurement is the 10 cm odometry check in section 3, step 5.
- **Work autonomously; do not ask the operator for confirmation.** The operator watches next to the robot and presses stop if something is wrong; no stop and no message means carry on. Say in the chat what you did, what you saw and what comes next, but do not end on a question, do not wait for a reply, and never make "ask the operator to move something" a step. Only when the robot really cannot continue (a plate in the hands and a command failing, or a plate truly out of reach) describe the situation and hold still.
- **Distances and counts in this file are measurements from earlier runs, not prescriptions.** For `nudge`, `shift`, `leg`, `waist` and re-`dock`, decide direction, size and number from the images and keep adjusting until the image looks right. A `refused` command means that step was too large or that direction is at its limit: change the step, the direction or the method; it is not a reason to stop. Do not invent your own limits or safeguards.
- **If it is roughly graspable or placeable, act.** In the 64-minute 3/3 run of 2026-11-14 about 34 minutes went to waiting for the model, about half of the 30 `nudge` commands were unnecessary, and the one extra nudge pushed the pink plate away. Once the next command is decided, send it; do not re-derive the geometry in every reply.

## 1. Hard rules

1. **Never move the robot unless a recording is running.** One take runs from start to finish; during a take do not edit code, push files to the robot or restart services. Only `start` and `park` check the recording and return `RECORDING NOT RUNNING`; every other verb does not check it, so it is on you to start the take with `rec-start` before the first motion command and to keep it running.
2. **Only use the verbs of `scripts/r1.sh`.** No ad-hoc scripts, no motion over raw ssh. If one verb is not enough, combine existing verbs; only stop and say what is missing when there is really no way.
3. **One controller and one session drive the robot at any time.**
4. **With a plate in the hands**: no `park`, never let the controller `release`, no long pauses to think. If you cannot continue, put the plate down yourself and start over: if the head image shows the table or the counter under the plate, send `nudge both 0 0 -20` repeatedly until the plate rests on it (done once on 2026-11-14, six commands) → `abort` → `dock` that plate again. Only if there is no surface under the plate (middle of the aisle) hold still and describe the situation.
5. **If the same command fails the same way twice, do not send it a third time**: use another existing method (re-`dock`, `abort` and redo, another step size or direction, look at the images first). The grasp itself (both hands pinching the rim from the sides) is not changed.
6. **After a failed base-moving command (`dock` `carry` `leg` `ret`) do not resend it as is**; run `status` first to see where the robot ended up.
7. **The initial arm pose and the grasp were designed by the operator; do not change them.** During base motion, lift, waist turns and observation both arms stay in the initial pose; they leave it only for the grasp, and the lifted grasp pose is the carry pose.
8. **The base cannot move sideways**; it can only drive forward, back and turn in place. A sideways move is "turn 90°, drive, turn back"; `dock` does this itself, which is normal. `shift` moves the plate in the hands, not the base.
9. If the arms are raised and empty and you are **just waiting** for more than a few minutes, `park`, and run `start` again before resuming. Motor limit is 80 °C; the right shoulder reaching about 68–70 °C after 40 minutes of continuous work is normal.
10. Before every motion command write one line in `NOTE_T` / `NOTE_D` (what, based on what, result of the previous step); these become the subtitles of the recording. Do not put byte-truncated Chinese text in them.
11. When grasping and placing the head faces the target: pitch 0.35 at the pick table and 0.30 at the counter, yaw 0 — `dock`, `carry`, `place` and `ret` turn the head themselves, no separate command.

## 2. Sending commands

```bash
NOTE_T='Dock blue' NOTE_D='perception (0.71, +0.33), leftmost, take it first' bash scripts/r1.sh dock blue
```

- After every motion command three snapshots (`g_head.jpg`, `g_wrist_left.jpg`, `g_wrist_right.jpg`) are copied to the laptop; the path is printed at the end. **Look at images only where section 4 says so.**
- `status`, `snap` and `rec-status` are read-only and can be used at any time. `r1.sh` without arguments lists all verbs; `R1_DRY=1` prints what would run on the NX and sends nothing.
- Run motion commands **in the background** and poll the output at short intervals, so the operator's messages and "stop" can get through.
- Chain the steps that need no image into one background command: `dock`, then `go 2` if it succeeded; several `nudge` commands followed by one look at both wrist images; `grasp`, then `carry` if held, then `leg` by `remaining`. Since 2026-12-22 `r1.sh` exits non-zero when the command on the robot failed or the robot did not answer, so `&&` stops the chain; before that every failure still exited 0, which is why the filter below matters. When filtering a chain with `grep`, **always keep** `refused|REFUSED|RECORDING NOT RUNNING|TURN|NOT SEEN|Error|Stall|STOP`. Do not add your own "stop if a number exceeds X" gates to a chain.
- Each `r1.sh` call takes about 30–40 s including the snapshots; time is saved by sending fewer commands.
- Arguments, ranges and effects of every verb: `docs/operation_manual.md`.

## 3. Start (about 3 minutes)

| Step | Command | Pass | Fail |
|---|---|---|---|
| 1 | (do not ask the operator; just start, the scene is the operator's responsibility) | — | — |
| 2 | `preflight` | `FAULTS []`; `CODE MATCH` | `CTL NOT RUNNING` → `ctl`, expect `CTL ok True`; a faulted motor or max temperature ≥ 75 °C → report and stop; `CODE DIFFERS` → push with `scripts/deploy.sh` (old files on the robot are kept as backups) and say which files were pushed |
| 3 | `rec-start v1_<MMDD_HHMM>` | `REC recording True`, head and both wrists present | do not continue without a recording |
| 4 | `start` | `INIT: active True` in the output (one more line `  desk: edge …` follows it) | quote the printed reason (table edge not measured / arms not hanging / guard refused, too close to the table) |
| 5 | `look`, note the forward distance x1 of any plate → `leg 0.10` → `look`, note x2 of the same plate | x1 − x2 between 0.09 and 0.11 m (mean of the three plates) | see below |

Why step 5: the leg to the counter is driven by odometry. The factor "true metres per odometry metre" was measured against head-camera perception on different days as 1.54, 1.25 and 0.99. With a wrong factor the robot stops a dozen centimetres short of the counter or overshoots while holding the plate. Skip the step if it already passed since this power-up and the factor has not been changed since.
**On failure**: do not grasp. `park`, `rec-stop`, set `odom_k_true`, `odom_k_real` and `odom_k_odo` in `config/robot.json` (copied from `robot.example.json`) all to "current `odom_k_true` × (x1 − x2) / moved reported by the program" (on the laptop and on the robot), get `preflight` back to `CODE MATCH`, restart from step 3 and say the new value in the chat.

What `start` does: clears the previous run's state files (with backups) → engages from the hanging pose → if the base front is less than 32 cm from the table edge, backs off first (raising the arms needs ≥ 30 cm; at 23 cm the guard refused) → both arms to the initial pose, lift 530.

## 4. Each plate (left to right, three trips)

`look` first: it prints `[forward, lateral]` for each plate. **The largest lateral value is the leftmost plate**; take it first. Run `look` again after each trip. `look` often misses a plate (right after a turn, after `ret`); identify the colour in the head image and send `dock <colour>` directly, it measures again by itself.

| Step | Command | Success line | Then |
|---|---|---|---|
| 1 | `dock <colour>` | `DOCKED <colour> waist … resid … edge …` | check `waist` and `resid` (below) |
| 2 | `go 2` | `CHECKPOINT above` | **Image check A** |
| 3 | `go 2` | `CHECKPOINT insert` | **Image check B**, close in with `nudge` |
| 4 | `grasp` | `GRASP DONE held True plan True` | — |
| 5 | `carry` | `CARRY DONE edge_now … stand … remaining R` | note `R`; check the `TURN` / `SQUARE` lines (below) |
| 6 | `leg R` (≤ 0.12 per call, split larger values) | `LEG DONE moved …` | **Image check C** |
| 7 | `place` | `PLACE DONE` | head image: plate flat on the counter |
| 8 | `ret` (not after the third plate; go to section 6) | `RET DONE` | next plate |

### Docking (`dock`)

`dock` puts the base square in front of the plate: if the plate is not within ±7 cm of straight ahead it sidesteps by itself (at most twice per `dock`; if still off, send another `dock`), then drives straight in, with only a few degrees of waist correction. Blue and purple usually need a sidestep, pink usually not. Measured 67–135 s.

Check two numbers on the `DOCKED` line:
- `|waist|` within about 0.16 rad (0.12 and 0.155 both led to a successful grasp);
- `resid` within ±0.010. A larger value means the base reached its closest allowed position to the table and the remainder was added to the arm reach; `insert` will be refused (blue plate: waist 34°, resid 0.012, left wrist at its limit). Do not continue; `dock` again. If it keeps happening, the plate is too far from the table edge; describe the situation.

**Perception numbers are only for coarse docking** (lateral error up to 8–9 cm). From `above` on, the image decides. The head image is an undistorted wide-angle view: objects near the edges look larger; to judge a gap, use the width of the plate right next to it as the ruler.

### Image check A (`above`, head image)

- The two grippers are on the left and right of the plate, neither above it; the plate is roughly centred between them.
- **The plate between the hands must be the colour you are picking** (after a sidestep a distant pink plate was once read as blue).
- The hand that goes down between two plates (the right hand when working left to right) must not hover above the neighbouring plate: with a gap of about 8–10 cm, first `nudge right 0 10 0` so it sits in the middle of the gap, then descend.
- If off, shift both hands: `nudge both 0 ±20 0` (+Y = left) or `nudge both ±20 0 0` (+X = forward), ≤ 20 mm per call, may be repeated. The head camera tends to see things too far left, so the fix is usually to the right (−Y).

### Image check B (`insert`, both wrist images, 640 px wide and 360 px high)

In the left wrist image the fingers are on the left (upper finger top left, lower finger bottom left) and the plate comes in from the right; the right wrist image is mirrored. References: `assets/wrist_ok_held.jpg` (bottom row: what it looks like just before a good close) and `assets/wrist_bad_squirt.jpg` (bottom row: closing like this squeezed the plate away).

Procedure (all three plates were held this way on the evening of 2026-11-14):
1. **At `insert`, raise 7 mm first**: `nudge both 0 0 7`. The start heights in the code are left 30 mm, right 37 mm; that evening they were too low and the upper fingers pressed on the rim and pushed the blue plate away. After +7 mm (left 37 / right 44) all three were held.
2. **First close-in round**: right 20 + 15 mm (`nudge right 0 20 0`, `nudge right 0 15 0`), left 18 mm (`nudge left 0 -18 0`); the right hand already moved in 10 mm at `above`. They may be chained; **look at the images right after this round**. The upper fingertips should just reach the rim outline, with the plate not moved.
3. **Second round: only 4–6 mm** (right 4–5, left 6), then look. Counted from `insert`, the totals for the pink and purple grasps were about right 40, left 24 mm. Do not chase the older pixel targets from the lower daytime hand height (left x≈90–120, right x≈475–490): the first try on pink added right 12, left 10 and the lower fingers squeezed the plate 3–4 cm forward; it needed an `abort` and a new dock.
4. **Ready to close**: the upper fingertip is past the outer rim outline and over the inside of the plate (about 80–100 px), the lower finger is mostly hidden by the plate, and no table shows between the lower finger and the plate. At closing, the rim point nearest the hand was at about x≈150–165 in the left image and x≈430–445 in the right. → `grasp`.
5. **Pushing against the rim**: after a 10 mm close-in the rim did not move in the image (the background did), or the rim stops outside the upper fingertip and hides one of its corners, or the plate's shape or position changed — the hand is too low and the upper finger is pushing the rim wall. **Do not close in further.** Move that hand out and up, then in again: left `nudge left 0 5 7` → `nudge left 0 -13 0`; right `nudge right 0 -5 7` → `nudge right 0 13 0`.
6. Cross-check: the rim moves about 6 px per mm in the image. Previous position + millimetres moved × 6; if it does not match, the plate has been pushed.
7. Once a hand straddles the rim, never drag it along X.

Only move again if an upper finger is still outside the rim or the plate has clearly moved; do not add steps "to be a bit deeper". An empty close is reported by `grasp` as `GRASP NOT CONFIRMED`.

### Carrying (`carry`)

The output should contain two `TURN ±1.57 rad -> heading changed ±1.5x` lines (more `TURN` lines mean it re-tried or switched direction; fine as long as `CARRY DONE` follows), and possibly `SQUARE slope A -> B` (squaring the body to the counter edge; |B| should be smaller than |A|, within about 0.03 is square; no such line means it was already square or the slope was not measured).

- `COUNTER EDGE NOT SEEN` at the end: the camera did not see the counter edge and the program did not drive forward. **Look at the head image**: only if the counter (back panel, water purifier, toaster) is ahead, continue with `leg` in parts; if you see the pick table (sofa, tripod), the turn did not happen; do not `leg`.
- The `CARRY DONE` line itself carries no slope (it prints `edge_now`, `stand`, `remaining` only). The counter-edge slope of this trip is printed earlier in the output: the second number of the `SQUARE slope A -> B` line when there is one, the `[搬运] … 台沿斜率 …` line, and the `LOG {...}` line (key `slope`, the record the run log is written from). If that `slope` differs from the previous trip by more than 0.05, expect the drop point to be off (the turn centre is about 1 m from the drop point; 0.09 rad is about 9 cm sideways).
- Turn direction is free: by default left 90° + 90° to the counter and right 90° + 90° back, each quarter checked against the heading; if it does not turn, the program backs off 12 cm more and retries, then tries the other direction.

### Image check C (at the counter, head image)

`place` only when both hold:
1. The whole plate is above the counter over a flat surface (not the sink), and its near edge is past the counter's front edge. If not, step forward with `leg 0.02–0.05`; if past, `leg` with a negative value.
2. About 14 cm of free space outside each rim (each hand moves out about 8 cm when opening), with no other plate, tall cabinet or wall in it. Enough is enough; no extra margin.

Two ways to adjust, alone or combined. **Decide once from one image, chain the adjustments with `place` into one command** (one trip that looked at an image after each of four steps took 13 minutes from `carry` to `place`):

| Method | Command | Range / measured |
|---|---|---|
| Arms | `shift DX DY` (m, +Y = left, ≤ 0.06 per call) | Smallest. Reached 12 cm left (6 + 3 + 3); after 6, a further 6 was refused and 3 passed; another time 3 was refused after 6 + 3. On refusal try a smaller step first. If two steps are not enough, switch to `waist` |
| Waist | `waist RAD` (+ = left, 0 = straight) | Plate centre about 0.47 m from the waist axis (the number of the 2026-11-14 skill file, which the `waist 0.30` measurement below matches), 0.1 rad ≈ 4.7 cm. Measured: 0.30 then 0.40 rad moved the purple plate from touching the pink one to about 15–19 cm away, then placed fine. Before turning, check the arc the plate sweeps is free of tall objects. The head image rotates with the waist, so the counter edge looks slanted; that is normal. `place` straightens waist and arms at the end. Stay within ±0.55 rad (mechanical stops measured at +0.596 / −0.620) |

- Plates already placed are always on the robot's right, so the adjustment is usually to the left; the left side must still be flat counter. The first (leftmost) plate lands closest to the right wall.
- If shifting left is exhausted and the plate still touches the previous one, offset in depth: one or two more `leg 0.03` so this plate lands further back (used once: it went down, but the previous plate had moved afterwards).
- After a large left shift the planned retreat in `place` may be refused; `place` then switches by itself to "left hand back 4 cm toward the plate, both hands straight up 6 cm". That is expected.

## 5. When something goes wrong

| You see | Do |
|---|---|
| `dock`: `plate not seen` / `did not converge` | Resend `dock`; if it persists, look at the head image (plate in view? hidden by a gripper?), if needed `leg` backwards and `dock` again |
| `dock`: `plate out of reach` | The rim is more than about 20 cm from the table edge. `dock` again to confirm; if it persists, describe the situation (this is the case where a person has to move the plate) |
| `go`: `STOPPED - no checkpoint reached` with `GUARD REFUSED` / `CONTACT STOP` | `abort`, `dock` again |
| `go`: `shift … refused` + `STOPPED` | The arm cannot reach (usually `resid` too large). Pull that hand's reach back with `nudge`, then `go` (`nudge left -12 0 0` worked once); otherwise `abort` and re-`dock` |
| `nudge`: `refused` | Smaller step; if that also fails, `abort` and re-`dock` |
| `nudge`: `ValueError: slot … outside` | Resend; if repeated, move the other hand first, or `abort` and re-`dock` |
| `grasp`: `GRASP NOT CONFIRMED` | `abort` → `dock` → redo, comparing both wrist images to find the cause (not far enough in, or too low and pushing the rim) |
| `grasp`: `held False` / `plan False` | Hold still and describe |
| `carry` / `ret`: `TURN FAILED: commanded … heading changed …` | The program already backed off, retried and tried the other direction. No `leg`, no `carry` again. `status` + head image to find the heading; with a plate in the hands and no table below, hold still and describe |
| `start` / `park`: `RECORDING NOT RUNNING - refusing to move the robot` | Each step of `start` checks the recording in its own process, so a later refusal leaves the earlier steps done; which step refused is shown by the lines around it (an `ENGAGED:` or `BACKED:` line before it means that step finished). Refused in `engage`: nothing moved, only the previous run's state files were reset. Refused in `back`: the controller is already engaged (head test done, waist straightened). Refused in `init`: engaged, and the base may already have backed off. `park` checks before any motion: nothing moved. In all cases the arms are hanging and no plate is held. `rec-start` a new take, then send `start` again (it goes on from what is already done: an engaged controller is not reset) or `park` again. Only these two verbs check the recording; the others do not check it, so keep the take running yourself |
| `place` exits with `shift … refused`, plate down, jaws open | `nudge left 0 -20 0` ×2 → `nudge both 0 0 20` ×3 → `leg -0.12` → `leg -0.03` → `abort`; `ret` will then refuse; describe the situation |
| State stuck at `place hover` | Do not rerun `place` (it would lower the empty hands again) |
| Plate in the hands and a step fails or times out | Do not resend as is. `status` + head image; continue with another method if possible, otherwise put the plate down per rule 4 and redo |
| `park`: `STOP: …` | Do what it says (plate in the hands: put it down first; arms not at the initial pose: `abort` first). With less than half a metre behind the robot use `park 0` |
| `REAR NOT CHECKED drive …` | Not an error; the backward move goes ahead |
| Motors without torque, no reaction | Most likely the charging cable is plugged in. Stop sending motion and tell the operator |
| Operator says "stop" or presses the dashboard stop button | Stop sending commands at once. The button ends the task script and sends `release`: unless both arms are already low, the controller drives them down to the hanging rest pose first (event `release_lowering_first`, a plain move that does not go through the guard, so the hands can sweep past the table edge), then stops streaming, so the motors end up unpowered; a held plate can still drop. The controller is then released: `status`, wait until the operator says to continue, restart from `start` |
| The operator stopped the take mid-run and the robot sits at `docked … next waypoint close` | `rec-start` a new take → `abort` → `dock` again |

## 6. Finish

1. After the third `PLACE DONE`: `park` (expect `PARKED: active False`).
2. `rec-stop`.
3. Report how many plates were placed, the time per plate and which step took longest.
4. Add what was learned (techniques, limits, causes of failure) to `docs/experience.md`, for successful and failed takes alike, with date and measured numbers; correct older entries that new measurements contradict instead of keeping both.

## 7. Capability boundaries

- Validated in one scene only: pick table 0.755 m high, counter about 0.855 m, front edges about 1.6 m apart; plates R 97.5–100 mm with a 25–27.5 mm rim, all three using one grasp plan (`config/plans/side_blue.json`). A new site or new plates need new planning and validation.
- A rim more than about 20 cm from the table edge is out of reach; with a rim gap under about 6 cm between neighbours, take the outer plate first.
- No stacking, no dishwasher alignment.
- The leg to the counter is driven by odometry and corrected by the head camera measuring the counter edge and by image checks; wheel slip while driving straight is not detected.
- The heading reading is unreliable (drifts about 0.016 rad/min at rest, jumped 0.87 rad while only the arms moved); never trust a table position dead-reckoned from heading, use the freshly measured edge and the image.
- 3/3 happened in a single take; empirical values such as the start heights and close-in amounts may not hold in another scene.
- Relies on an operator on site and a hardware emergency stop.

## 8. Further reading

- `docs/operation_manual.md`: environment, services, every verb with arguments and ranges.
- `docs/architecture.md`: layers, state files, data flow for one plate.
- `docs/experience.md`: techniques, limits, causes of failure, run log with dates and numbers.
- `docs/validation.md`: what was validated on the real robot and what was not.
- `safety.md`: safety requirements specific to this skill.
