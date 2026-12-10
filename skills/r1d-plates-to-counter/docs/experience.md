# Experience log

English | [中文](experience.zh.md)

Techniques, limits and causes of failure seen on the real robot, each with a date and measured numbers. Inferences are marked "inferred". Take names look like `v1_1114_1658` (version_MMDD_HHMM).

**Maintenance rule**: after every take (successful or not) add what was learned below; when a new measurement contradicts an entry, correct the entry instead of keeping two versions. Only record what was seen on the robot.

## 1. Run log

| Date | What | Result | Time | Key cause / lesson |
|---|---|---|---|---|
| 11-11 night | First side pinch on the rim | 1 of 5 closes held | — | No per-hand height calibration yet |
| 11-12 noon | Three plates flat on the counter (older chain: manual docking + pre-computed plan + hand-tuned from wrist images) | 3/3 (purple needed two closes) | 76 min | Hand heights calibrated that morning; 1–5 hand adjustments per plate from the wrist images, almost all 10–25 mm sideways |
| 11-12 afternoon | Second round + first stacking attempt | Blue and pink held once each; pink then failed repeatedly; stacking not completed | about 3.8 h | Reused the previous run's hand-tuned lateral offsets; motors lost torque at 15:53 (cause not proven) |
| 11-13 all day | New steps: fixed height, close-in, gripper opening 2.4, centring | 3 of 8 closes held; both placements failed; 0 placed | about 8.5 h | Head camera lateral offset about 9 cm; new steps went into real takes without separate testing; deep grasps would not release |
| 11-14 morning | Checks, stop-button test, engage, back off and raise arms; two real takes | 0; both stuck at docking | 40 + 27 min | Newly written sidestep steps went untested into real takes; odometry factor about 1.0 that day (not 1.25); raising the arms needs ≥ 30 cm from the table |
| 11-14 11:54 | First use of `r1.sh`: preflight, recording, `start`, 10 cm odometry check | 0; check failed, arms parked and take stopped as specified | 11 min | `leg 0.10` logged 9.4 cm while perception saw the plates 7.7 / 7.0 / 7.6 cm closer → factor about 0.99 |
| 11-14 12:11 `v1_1114_1211` | Factor set to 1.00; blue docked by "turn the waist to reach" | 0; `insert` refused | 29 min | Waist 34°, base 7 cm from the table still 1.2 cm short → left wrist at its limit; start heights 19 / 25.5 mm too low |
| 11-14 12:54 `v2_1114_1254` | Base square to the plate, hand height 30 mm, `nudge` relative to the commanded position | **Blue and pink placed flat**; purple not attempted | 44 min (blue 19, pink 14) | Right hand needed 37 mm to clear the rim; closing with the rim at left x≈100 / right x≈480 held twice; pink shifted 6 cm left left a 16 cm gap to blue; right shoulder 58 → 68 °C after 40 min with arms raised |
| 11-14 13:58 `v3_1114_1358` | Three plates from scratch, fully autonomous | **Blue placed** (18 min); pink held but the turn did not happen and the robot drove 43 cm toward the pick table; operator stopped | 41 min | See "pink plate did not turn" below; light hold (reading − 0.02) still deformed the plate |
| 11-14 15:20 `v1_1114_1520` | First run of the 90° + 90° checked turn and related changes | **Blue and pink on the counter**; after pink the guard refused the back-off, operator pressed stop; purple not attempted | 45 min | Each turn segment 1.55–1.56 rad, back-off 0.40 m; hold + 0.02 gave readings 0.71–0.78, plates level; pink arrived almost above blue and took about 13 min at the counter |
| 11-14 16:44 `v1_1114_1644` | Three plates | 0; blue squeezed away by both upper fingers on the rim; operator pulled the robot back and stopped the take | about 10 min | Start heights too low that session; two close-in rounds sent at `insert` without looking |
| 11-14 16:58 `v1_1114_1658` | Three plates | **3/3 flat on the counter, none on another** | 64 min (blue 17, pink 22.5, purple 16.5) | Raise 7 mm at `insert`; second round only 4–6 mm; first use of `waist`; right shoulder 67 °C at the end, battery 34% → 14% |

The 11-12 noon run used a different chain (manual sidestep docking, per-hand height calibration + 3 mm, `sidepick` closing directly, `kitchen` carrying), not the chain in this package. This package's chain ran only on the afternoon and evening of 11-14.

## 2. Techniques (directly usable)

**Docking**
- `dock` squares the base to the plate (lateral within ±7 cm) and sidesteps when needed. Measured 67–135 s (`v1_1114_1658`: 67 / 80 / 94 s, sidesteps +8 / −38 / −39 cm; a re-dock without sidestep 30 s). Waist −2.7° … +8.9° all led to successful grasps. (11-14)
- Count plates in the head image, not only from `look`: the first `look` after `start` reported only pink and purple although blue was in view; one `look` after `ret` reported only pink, with the table height read as 0.92. Sending `dock <colour>` directly re-measured correctly all three times. (11-14)

**Hand height and close-in**
- Start heights in the code are left 30 mm, right 37 mm (4 grasps held during the day on 11-14; at 30 mm the right hand pushed the rim). The same evening these were too low: in `v1_1114_1644` the upper fingers pressed the blue rim and squeezed the plate away. In `v1_1114_1658`, `nudge both 0 0 7` at `insert` (left 37 / right 44 mm) before closing in held blue, pink and purple once each, readings 0.74 / 0.68, 0.73 / 0.67, 0.73 / 0.69. Why afternoon and evening differed was not found (inferred: perceived table height varied between 0.739 and 0.760 that session). The start values in the code were not changed. (11-14)
- The hand that goes down between two plates first moves 10 mm toward the target plate at `above`, then descends; with rim gaps of 8–10 cm the neighbour was not touched. (11-14, 4 times)
- Close-in at 37 / 44 mm (`v1_1114_1658`, from `insert`): first round right 20 + 15, left 18, after which both upper fingertips just reached the rim outline (same for all three plates) with the plate unmoved; second round only right 4–5, left 6, then close; pink and purple held. At closing the rim point nearest the hand was at x≈150–165 (left image) and x≈430–445 (right), upper fingertip about 80–100 px over the inside of the plate. Blue went deeper (right 54, left 21 in total) and was held too, but the right lower finger had already dragged the plate about 4 mm left. The rim moves about 6 px per mm in the image (left hand in 6 mm: rim from 185 to 150). (11-14 evening)
- Older numbers at 30 / 37 mm (daytime, blue and pink held): right 42–49 mm, left 23–33 mm in total, rim at left x≈90–120, right x≈475–490. Pink got there in three rounds from `insert`: right 20 / 18 / 6, left 15 / 12 / 5 mm. Following these numbers in the evening squeezed the plate away. (11-14)
- Never send two rounds without looking: look after the first round. (11-14)
- What both images look like before a good close: upper finger over the inside of the plate, lower finger hidden by the plate. Closing like this held 4 times, readings 0.65–0.73. (11-14)
- Moved in but the image did not change = upper finger pushing the rim: out 4–6, up 5–9, in again 12–14 mm (11-12 method; the bottom row of `assets/wrist_ok_held.jpg` is a grasp held after exactly this).

**Placing**
- Where the second plate lands differs every time; only the image tells: in `v2_1114_1254`, after 6 cm left, the rim gap to the first plate was 14–16 cm; in `v1_1114_1520` the pink plate arrived almost above the blue one (centres about 12 cm apart) and even at the left limit (9 cm) the gap was only about 2 cm. The rule "counter gap = table gap + extra shift" did not hold; do not rely on it. (11-14)
- Arm shifts used: `v1_1114_1658` blue `shift 0 0.05` in one step; pink 6 + 3, both passed, rim gap to blue from about 8 to about 17 cm, neither plate moved. After 9 cm left the planned retreat in `place` was refused (`refused: 1.5 mm, dq 0.273`), it switched to "left hand back 4 cm toward the plate, both hands straight up 6 cm", the following 15 cm back-off passed, `PLACE DONE`. (11-14)
- First use of `waist` (purple, `v1_1114_1658`): at the counter the purple rim touched the pink rim, about 14 cm needed to the left. `waist 0.30` → `WAIST DONE +0.300`, gap in the head image from about 0 to about 15 cm (matches "plate centre 0.47 m from the waist axis × angle": 0.1 rad ≈ 4.7 cm); then `waist 0.40` → `+0.399` and straight to `place`: planned retreat, `PLACE DONE`, waist and arms straightened by themselves, purple flat, about one plate width from pink. Each `waist` took under a minute; `CARRY DONE` to `PLACE DONE` 5.4 min including two image checks. After a waist turn the head image rotates and the counter edge looks slanted; that is normal. (11-14)
- When shifting left is exhausted and the second plate still touches the first, offset in depth: two more `leg 0.03` (actually 2.6 + 2.8 cm) so this plate lands further back. Pink went down flat without touching blue, but afterwards blue had moved in the head image (inferred: touched by the right hand moving out, hidden by the arm). About 7 cm to the flower pot ahead was the limit of this. (11-14 `v1_1114_1520`)
- Do the counter adjustments in one go: one image, one chained command, one more image, `place`. In `v1_1114_1520` four steps with an image each took about 13 minutes from `carry` to `place`, the slowest part of that trip. (11-14)

**Carrying**
- 90° + 90° turn: heading change +1.55 / +1.56 per segment (return −1.56); `carry` 60–66 s with a 0.40 m back-off; `ret` 32–33 s. (11-14)
- Hold command = reading where the close stalled + 0.02: readings blue 0.74 / 0.71, pink 0.78 / 0.75, plates level, no sag. (11-14 `v1_1114_1520`)
- First use of squaring to the counter edge (`SQUARE`): the blue and pink trips were already square (`slope` −0.009, +0.012), no `SQUARE` line. The purple trip: `TURN -0.09 rad -> heading changed -0.07`, `SQUARE slope +0.086 -> +0.069` — smaller, but corrected only once and not within 0.03. (11-14 `v1_1114_1658`)

**Pace**
- Chaining the steps that need no image: one plate from docking to arriving at the counter in 10.5 min. (11-14)
- The slowest part is image check B (wrist-image adjustments): blue 9.5, pink 6.4, purple 7.6 min. Each `r1.sh` call takes about 30–40 s with snapshots. Folding the raise into the first close-in (`nudge right 0 20 7`, `nudge left 0 -18 7`) was not tried. (11-14)
- Of the 64.4 minutes of `v1_1114_1658`, 33.8 were waiting for the model and 30.5 were robot and commands; about half of the 30 `nudge` commands were unnecessary. The operator after watching it: if it is roughly good enough to grasp or place, that is fine. (11-14)

**Resuming after an interruption**
- After the operator pulled the robot back and stopped the take: `status` showed `active True`, state `docked blue … next waypoint close`, not recording → `rec-start` a new take → `abort` (open, back 4 cm, up 6 cm, initial pose, `ABORTED`) → `dock` again. (11-14, start of `v1_1114_1658`)

## 3. Limits (switch methods when you hit them)

- The held plate went up to 12 cm left by arm shift (6 + 3 + 3), further not tried; after 6 cm a single 6 cm step was refused, 3 cm passed. In `v1_1114_1520` pink reached only 9 cm: after 6 + 3 another 3 was refused (`refused: 0.2 mm, dq 0.480`). For more than 10 cm use `waist` directly (0.40 rad, about 19 cm, was used). (11-14)
- Waist mechanical stops measured at +0.596 / −0.620 rad; stay within ±0.55. (11-18 self-calibration)
- At 37 / 44 mm, after the first round (right 35, left 18) the second round may add at most 4–6 mm. The first try on pink added right 12, left 10: the lower fingers gripped the plate wall and pushed the plate 3–4 cm forward. (11-14)
- Turning in place with the base front 29 cm from the table: wheels spun, body did not turn; at 54 cm normal. Sidestep turns were all at ≥ 34 cm and normal. (11-14)
- The base gets as close as about 13–14 cm to the table edge (where docking converges); at 7 cm the arm reach margin is gone. (11-14)
- Raising the arms from hanging to the initial pose needs ≥ 30 cm to the table edge (at lift 329, 23 cm was refused); after `park` at 0.8–1.1 m a new `start` also works. (11-14)
- Head pitch −0.10 … 0.578 rad; 0.80 was refused by the controller. (11-14)
- A rim more than about 20 cm from the table edge is out of reach; with neighbouring rims less than about 6 cm apart take the outer plate first.
- Motor limit 80 °C (given by the operator); 40 min of continuous work took the right shoulder from 58 to 70 °C; on 11-13 waiting 1 h 40 min with empty raised arms took it to 77 °C.
- The heading reading is unreliable: it jumped 0.87 rad with the base still and only the arms moving; at rest it drifts, +0.21 rad in about 13 min in `v1_1114_1520` (about 0.016 rad/min). The IMU sits above the waist, so turning the waist changes the heading reading too (waist +0.12 → 0 changed the reading by −0.12). Never trust a table position dead-reckoned from heading. (11-14)
- Odometry factor (true metres / odometry metres) measured against head-camera perception: 11-11 1.54, 11-12 1.25, 11-14 0.99. Over four days the controller logs show "reported base speed ÷ commanded speed" at 1.10–1.15 every day, so the difference more likely comes from the perception used as the ruler (inferred, not confirmed with a tape measure). Do the 10 cm check every session.
- Standing very close to the counter (base front about 4 cm from its edge), do not `abort` or retract the arms without backing off first: in the initial pose the right hand would reach where the toaster / water purifier stand. (11-14, inferred from the head image, not tried)

## 4. Causes of failure (symptom → cause → current prevention)

- Upper finger under the rim, pushing the plate further with every close-in → start heights 19 / 25.5 mm too low → 30 / 37 mm, and in the evening +7 mm at `insert`. (11-14)
- `insert` refused, left wrist at its limit → no sidestep, reaching with a 34° waist turn, base 7 cm from the table still 1.2 cm short, the rest added to the arm reach → base square to the plate; re-dock when `resid` in `DOCKED` exceeds ±0.010. (11-14)
- A right-hand nudge refused by the controller → the left hand, not moving, read exactly at a joint limit → `nudge` relative to the commanded position. (11-14)
- Holding pink, the robot did not turn and drove 43 cm toward the pick table → (1) the heading reading jumped 0.87 rad and the carry plan put the table edge 26 cm too far, backing off only 15 cm; (2) turning too close to the table, wheels spun for 73 s; (3) the turn check of the time did not report it (cause not found); (4) without seeing the counter edge the program still drove by odometry → back-off now uses the table edge measured at docking; each turn segment is checked against heading, backs off 12 cm more and retries, then tries the other direction; no driving without a seen counter edge. (11-14 `v3_1114_1358`)
- After placing blue the retreat was refused and the hands stayed on both sides of the plate → plate shifted 12 cm left, the left arm could not do the planned retreat → alternative retreat added to `place`. (11-14 `v3_1114_1358`)
- After the turn with the first plate the right hand was against the right wall → a single 180° turn ended about 6° off, and the first plate is the rightmost anyway → back to 90° + 90°; shift left at the counter after looking. (11-14)
- Plate deformed by the grip → closed fully to 0.50 and held, hold command tighter than the contact position (−0.04, later −0.02) → close at 0.54, hold = reading + 0.02. (11-14)
- A chained command waited a whole round for nothing → the take had been stopped and the command refused, but `grep` filtered out that line → chains must keep `refused|REFUSED|RECORDING NOT RUNNING|TURN|NOT SEEN|Error|Stall|STOP`. (11-14)
- A subtitle was lost and the chain did not read `remaining` → subtitle text byte-truncated into broken UTF-8 → `r1.sh` no longer fails on bad bytes; no truncated Chinese in notes. (11-14)
- Second plate (pink) arrived almost above the first (blue) → after this turn the body was about 9° off the counter edge (`slope` −0.156 vs −0.068 on the blue trip); 0.088 rad difference at about 1 m from turn centre to drop point is about 9 cm sideways (inferred, close to what the image showed) → square to the counter edge after turning (`SQUARE`); check `slope` in `CARRY DONE`, a difference of more than 0.05 from the previous trip means the drop point will be off; if arm shift is not enough use `waist` or `side`. (11-14 `v1_1114_1520`)
- After putting pink down the robot stayed at the counter without `PLACE DONE` → (1) after 9 cm left the planned retreat was refused; the alternative ran and lifted both hands about 8 cm off the plate; (2) the following 15 cm back-off was refused with `GUARD REFUSED … heading changed +0.21 rad` (about 13 min spent adjusting at the counter, heading drifted). State stuck at `place hover`; rerunning `place` would lower the empty hands again; `ret` refused → backing off is no longer refused for "rear space", it only prints `REAR NOT CHECKED` (operator: someone is watching, this kind of protection must not block motion). (11-14 `v1_1114_1520`)
- Blue squeezed away by both hands on the rim (`v1_1114_1644`, 10 min in) → (1) start heights too low that session, upper fingers landed on the rim instead of clearing it; (2) at `insert` right 20 + 20, left 18 were sent without looking, then right 8, left 10 more to reach the x targets; (3) in the second look the rim was already under the upper fingertips and the plate's shape had changed, not recognised as pushing → raise 7 mm at `insert`; look after the first round; check "where the rim should be" (previous position + mm moved × 6 px); a mismatch means the plate moved, stop closing in. (11-14)
- Pink pushed out 3–4 cm on the first try → after the raise the first round had already reached the rim, but right 12, left 10 were added to reach the old x targets, too deep → second round only 4–6 mm. (11-14 `v1_1114_1658`)
- Third plate (purple) arrived with its right rim touching the second (pink) → body `slope` +0.086 after the turn, `SQUARE` corrected only to +0.069; about 7 cm sideways (inferred) → fixed on the spot with `waist`. A real fix would loop `SQUARE` until within 0.03 (not done). (11-14 `v1_1114_1658`)
- 0 plates on all of 11-13 → new steps (fixed height, close-in, opening 2.4, centring) went into real takes untested; with the opening at 2.4 grasps were unstable and plates would not release; deep grasps would not open → test new steps in a trial take before a real one; use the plan's gripper opening. (11-13)
- Repeated failures on 11-12 afternoon → the previous run's hand-tuned lateral offsets were used as the next starting point → plate positions, robot position, table edge, hand-to-rim offsets and heading are measured fresh every time, never reused. (11-12)
- Both real takes on 11-14 morning stuck at docking → newly written sidestep steps untested, refused three times by their own preconditions → same as above. (11-14)
