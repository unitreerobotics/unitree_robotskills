# Validation record

English | [中文](validation.zh.md)

"Run on the real robot", "tested offline only" and "never run" are kept apart. All real-robot results come from the same R1-D at the same site (pick table 0.755 m, counter about 0.855 m, front edges about 1.6 m apart), in 2026.

## 1. Status of this package

- The code in this directory is a **re-organisation** of the code that ran on the robot on 2026-11-14: files renamed and moved into folders (`sidepick.py` → `grasp.py`, `run2.py` → `stages.py`, `kitchen.py` → `counter.py`, `d4step.py` / `d4run.py` → `startpark.py`), hard-coded addresses, passwords and paths moved to `.env` and `config/`.
- The controller on the robot was **modified on 2026-11-20**, after the 11-14 success (gripper speed cap 4.0 → 1000). The packaged `controller/r1ctl_ff.py` keeps the 11-14 value 4.0 and adds comments and a URDF fallback ([`script_inventory.md`](script_inventory.md)); this packaged file has not run on the robot either.
- Therefore **the packaged version has not run on the real robot yet**. Until it completes one full three-plate run, the results in section 2 show what the 11-14 code achieved, not what this package achieves.
- 2026-11-23: an offline lint (ruff F823) found that the packaged `perception/see.py` could not start (`main()` failed before parsing its arguments, a name clash introduced by the move). Fixed and covered by a test; see [`script_inventory.md`](script_inventory.md). The robot still runs its original `~/r1see/see.py`, which does not have this problem.
- The offline checks (`scripts/check_package.py`, `tests/`) touch no camera, no DDS and no robot, and do not replace a real-robot run.
- A self-calibration was done on 2026-11-18 (arms 4–5 mm, head looking at the table 3–5 mm); **this skill's code does not use that model**.

## 2. Validated on the real robot (11-14 code)

| Capability | Take | Count / numbers |
|---|---|---|
| Whole task 3/3 | `v1_1114_1658` (16:58–18:03) | once, 64 min; blue 17, pink 22.5, purple 16.5 min |
| 2/3 (blue, pink) | `v2_1114_1254`, `v1_1114_1520` | twice |
| `preflight`, `rec-start` / `rec-stop`, `start`, `park` | every take on 11-14 | used in every take; `start` refused to raise the arms at 23 cm from the table, passed at about 30 cm |
| 10 cm odometry check | 11-14 11:54 | once; failed, factor measured at about 0.99, set to 1.00 |
| `dock` (base square to the plate, automatic sidestep) | `v2_1114_1254`, `v3_1114_1358`, `v1_1114_1520`, `v1_1114_1658` | 67–135 s; largest sidestep −39 cm; waist −2.7° … +8.9° |
| `go` / `nudge` / `grasp` (side pinch on the rim) | same | 9 grasps held on 11-14 (4 during the day, 2 in `v1_1114_1520`, 3 in `v1_1114_1658`); readings 0.65–0.78 |
| Purple plate with the blue plate's plan | `v1_1114_1658` | once, held at the first close, level |
| Hold = reading + 0.02 | `v1_1114_1520`, `v1_1114_1658` | 5 plates, level, no sag |
| `carry` (90° + 90°, each segment checked, back-off from the table edge measured at docking) | `v1_1114_1520`, `v1_1114_1658` | 5 times, 1.55–1.56 rad per segment, 0.40 m back-off, 60–66 s |
| `SQUARE` (square to the counter edge) | `v1_1114_1658` | triggered once: slope +0.086 → +0.069 (one pass only, not within 0.03) |
| `leg` | same | many; `leg 0.03` actually moved 2.6 / 2.8 cm |
| `shift` | `v3_1114_1358`, `v1_1114_1520`, `v1_1114_1658` | up to 12 cm left (6 + 3 + 3) |
| `waist` | `v1_1114_1658` | once (purple): 0.30 then 0.40 rad, moved about 15–19 cm, straightened automatically after placing |
| `place` (including the alternative retreat after a left shift) | `v1_1114_1520`, `v1_1114_1658` | alternative retreat taken automatically twice (pink shifted 9 cm) |
| `ret` (90° + 90° back) | `v1_1114_1520`, `v1_1114_1658` | −1.56 rad per segment, 32–33 s |
| `abort` | start of `v1_1114_1658`, after the pink plate was pushed | twice |
| Stop button | tested on 11-14 morning; pressed by the operator in `v1_1114_1520` | replaced at 16:15 by a "release only, arms hang" version; no record of it being pressed after that change |

Also: on 11-12 noon a different command chain placed 3/3 (76 min); that does not count as validation of this package.

## 3. Tested offline only

- Turn direction switching and the two-segment turn on absolute heading: 13 cases on the laptop with a fake base.
- Backing off no longer refused for "rear space": three cases on the robot against a fake base interface.
- Controller patch (gravity feed-forward and other switches): with default settings, output identical bit for bit to the original controller (replay test). The task always ran the controller with default settings.

## 4. Never run on the real robot

| Item | Note |
|---|---|
| `side D` | Moving the base sideways with the plate held. Estimated 1.5–2 min |
| `turn RAD` | Small heading correction |
| `head PITCH YAW` (the verb itself) | The head step it calls ran on 11-14 morning |
| Turn does not happen → back off 12 cm more → other direction | All turns on 11-14 afternoon and evening succeeded at the first try |
| `REAR NOT CHECKED` (back-off without rear check) | Never printed; every back-off passed the original check |
| Setting `grip_hold_open` to 0.0 after `held False` | `held False` never occurred |
| Folding the raise into the first close-in (`nudge right 0 20 7`) | Proposal only |
| Offsetting neighbouring plates front/back with `shift ±X 0` | Proposal only; offset once with `leg 0.03` instead |
| Waist beyond 0.40 rad | Not tried |
| Arm shift beyond 12 cm | Not tried |
| The packaged version, including its controller file | See section 1 |

## 5. Known open issues

1. **Reproducibility**: 3/3 happened in a single take.
2. **Start hand heights**: the code has left 30 / right 37 mm; in the evening a manual +7 mm was needed to hold the plates; why afternoon and evening differed was not found. The values in the code were not changed.
3. **`SQUARE` corrects once only**, and treats under 1.5° as square; it should loop until the slope is within 0.03. Not done.
4. **No real-time slip detection while driving straight**: distance is integrated from the base's reported speed (inferred to come from wheel speed) and keeps growing when the wheels slip; only the start-up check and re-measuring the counter edge after each leg correct it.
5. **Unreliable heading**: drifts about 0.016 rad/min at rest, jumped 0.87 rad while the arms moved, and changes when the waist turns. Straight driving holds the starting heading, so a jump steers the wrong way (limited to ±0.1 rad/s).
6. **Odometry factor varies by day** (1.54 / 1.25 / 0.99); the real cause was not confirmed with a tape measure.
7. **Head camera lateral offset of 8–9 cm** (measured 2026-11-13), cause unknown.
8. In `v3_1114_1358` the controller's stall detection did not fire when the turn did not happen; cause not found (the task layer's per-segment heading check covers it since).
9. After placing the second plate with a depth offset, the first plate had moved; whether a hand touched it was not seen.
10. Two takes on 11-14 were stopped from outside; cause not investigated.
11. No acceleration ramp at start-off; slip is avoided only by low speeds.
