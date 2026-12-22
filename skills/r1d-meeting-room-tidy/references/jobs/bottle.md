# R1-D: lying empty bottle → bin

English | [中文](bottle.zh.md)

Operator's decision: **a bottle lying on its side is an empty bottle**; the way to do it is "grab the body, make sure the mouth ends up pointing up, then drop it in the bin". His reminder: **an empty bottle is very light, and the gripper knocks it away the moment it touches** — so the hand first stops above the bottle, look at the wrist image and line the two fingers up on the exact middle of the two sides of the body, then go straight down.

**Read first:** `references/base_rules.md`. Every command is `bash scripts/mr.sh <verb>`.

## What the brief must contain

- Where the lying bottle is: which table edge, which side of which seat, and roughly which way the cap points.
- Which place you marked for the bin (its name).

## When it can be gripped (sizes of the robot and of the bottle)

- After approaching the table the middle of the bottle is **0.40–0.44 m** in front of the waist axis (the command approaches the table to 0.41 by itself), **0.20–0.26 m in front of one shoulder** (left hand positive). If it is off, move along the table edge first: `go X Y heading`.
- You do not write which hand to use; the command picks the one with the smoothest posture itself. The command reporting `no posture for the lying bottle` is exactly this case: it did not move; change where you stand and point again.
- Nothing else within 5 cm on either side of the bottle; not at a table corner (if it rolls off the table it cannot be picked up).

## Steps

**1. Get beside it, look, point** (the manager only brought the robot to the table edge; getting the thing in front is your job: start from `view 0.5 0`, point at the middle of the bottle body, and only move once along the table edge if it is off to the side of the left shoulder — no `stops p`, and if refused add `force` as in base rules section 4; base rules section 5 "getting the thing in front")
```
go <along the table edge>    arms down
view 0.5 0                head toward the bottle (if it is off to one side: view 0.5 ±0.3)
point U V 27              first the exact middle of the bottle's bottom end (27 = the bottle's axis above the table, mm)
point U V 27              then the cap
```
No need to `scan` / `near` first: the command in step 2 approaches the table by itself. Things placed by people on the table (standing water bottles, pen holder, tissue box) are **not registered with `thing`** (base rules section 5) — just watch the picture as the hand passes beside them, and do not knock them over.
The order cannot be reversed: **bottle bottom first, cap second** (the hand's orientation is set by it; reversed, the bottle ends up mouth-down after the turn). The two points should be 150–180 mm apart (the command checks, and refuses if not within 110–240 mm — by then it may already have approached the table edge; do `view 0.57 0` again and point again).

**2. Stop the hand above the bottle**: `pick pp lying` (to specify the hand, `pick pp left lying`)
The robot raises the arms by itself, approaches the table (middle of the bottle 0.41 m in front of the body), sets the lift to the height the plan chose, opens the jaws 66 mm, and the hand stops 9 cm above the middle of the bottle body. Result `PICK DONE WAITING 9 cm above the lying bottle …`. Read the lines it prints:
- `plan:` which hand, `cap toward … deg`, `camera side (…)` — the camera side must point toward the cap;
- `wrist roll / pitch / yaw …`: all three numbers within 1.70 / 0.66 / 1.15 (the command guarantees it); if **all three are at their limits at once**, do not do it, move along the table edge;
- `largest joint step … lifted -> carry pose N rad`: above about 1.5 means turning it mouth-up needs a big swing — `pick back`, then change where you stand or the hand.

**3. Centre it on the wrist image (cannot be skipped)**
Open `peek/wrist_pre.jpg`: the bottle lies between the two black fingers, the cap at the top of the picture. Measure the gaps between the bottle body's left and right edges and the inner edges of the two fingers:
- About the same on both sides (differing by less than about 20 columns) → step 4;
- Not the same → `pick go U V`, with U V on **the ridge down the exact middle of the bottle body, on the section to be gripped** (middle of the label). The hand moves over and stops again.
- **The `wrist_pre.jpg` saved after `pick go U V` may still be the old frame from before the move** (the hand moved 17 mm and the picture did not change). The code waits longer and fetches one more frame. If unsure, check: if the bottle's position in the picture is exactly the same as in the previous one = stale frame; do not correct once more from the old picture, send the next command.
- One round only removes about 60 % of the error: two rounds is usual. Still wrong after three rounds → `pick back`, start again from step 1.

**4. Grip, lift, turn**: `pick go`
The hand goes straight down, stopping steadily every 8 mm, stops when it touches the table → close the jaws → lift 9 cm → the hand turns into the side-grasp carry pose.
- Success: `PICK DONE held True … turned into the carry pose` (empty bottle jaw width 36–43 mm). `felt the table False` in the result line does not count as a failure: go by the jaw width and the picture. **Open `peek/head.jpg`: the bottle stands in the hand, cap up.** Mouth down or nothing in the hand: do not drop it, hand back.
- `PICK FAILED: the hand met something NN mm above the table`: one finger landed on the bottle. The jaws did not close, the hand went back above and is still waiting: look at the picture; if the bottle is still there, centre again; if it was knocked away → `pick back`, step 1.
- `PICK FAILED: jaws closed on nothing`: the hand went back above and is still waiting. Look at `wrist_grasp.jpg` / `wrist_pre.jpg` and centre once more; empty again the second time → `pick back`, hand back.

**5. Measure the bin before dropping** (the bin gets knocked out of place; dropped with an old registration the hand releases above the near side of the bin mouth and it does not go in; measured first and then dropped it goes in)
```
go <the place you marked for the bin>   the bin is about 1 m straight ahead
view 0.57 0               see the whole bin opening (off to one side: view 0.57 ±0.3)
point U V -435            point at **the middle of the bin opening**. -435 = how far the rim is below the table top, mm
                          (rim 0.30 m above the floor, table 0.735 m: numbers of this room; for another table height keep the
                          same rule: the rim's height below the table top)
                          the result line must read about `0.30 m above the floor`; if not, the point hit the bin wall
                          or the floor - point again
bin X Y                   X Y as printed by the last point: the bin is registered again where it stands now
                          (stays valid until the next registration)
drop left|right           walks up by itself, lowers the body, holds the hand level over the bin opening and lets go
                          (mouth up), then backs off the same way
`mr.sh view 0.57 0`, then `mr.sh keep bin_after_drop`, then `mr.sh down`, then `mr.sh front`, then `mr.sh status`      keep this one picture of the bin and go
```
**Leave once it is dropped** ("just leave after dropping the rubbish; if you miss, the video is useless anyway"): keep only the one picture above, do not turn the head to shoot the left and right of the bin. Read this one (it captures the floor in front of the bin and on both sides): **"the hand that held the bottle is empty (name it in `DID`); no bottle on the floor in front of, left of or right of the bin, and none near the bin mouth either" = it went in** (three clear sides does not mean it went in: the hand can stop above the near side of the bin mouth with no bottle on the floor and it has in fact not gone in); write `DID` that way ("this reasoning can be written in"). A bottle on the floor in the picture: write honestly which side it fell on, hand back, do not go and pick it up. Write into `NEW` how far the position `bin X Y` reports is from the one registered before. The step of measuring the bin cannot be skipped.

## How to report the result

`RESULT / DID / STATE / LEFT / PICTURE / NEW` (base rules section 8). In DID write: which hand, which way the cap pointed, how many centring rounds, jaw width, mouth up after the turn (from the picture), whether it went into the bin (judged from the picture).

## Failure table

| Seen | What to do |
|---|---|
| `the two points are NN mm apart - a bottle is 150-180 mm long` | Pointed wrong: `view` again, bottle-bottom centre first, then the cap, height 27 for both |
| `no posture for the lying bottle …` | It did not move. Move along the table edge as the hint says (bottle 0.20–0.26 m in front of the shoulder), or go to the other side of the table; if neither works, hand back and write which way the cap points |
| The bottle is knocked / rolls away while centring | Do not chase it. `pick back` → `view` + the two points again. Rolled off the table: the robot cannot pick it up — if the operator is present ask him to; if not, or you are a sub-agent, hand back and write where it fell |
| Mouth down after the turn | The order of the two points was reversed. Do not drop it: `place hand p` puts it back on the table (it will be upside down and most likely will not stand) — handing back is safer |
| `drop` reports it cannot reach | Most likely the bin's registration is far from the real position: the bottle is still in the hand — go back to the bin, measure and register the bin again as in step 5, then `drop` again |
| A bottle outside the bin | Hand back: where the bottle is, and the two pictures before and after the release. The robot cannot pick things up off the floor |

## Code and basis

- `src/mr.py`: `_pick_lying` (stop above), `_lying_plan` (chooses the hand, body height, finger forward tilt; the three wrist joints stay within `WRIST_SAFE`), `_pick_pp_go` (centre, go down, close the jaws), `_lying_up` (turns it mouth-up and records the holding state as a side grasp `kind: "side"`, after which `go` / `drop` / `place` behave as for a side-grasped bottle).
- When gripping, the fingers point down and tilt forward 25–35° along the bottle, the closing direction crosses the bottle body, and **the wrist-camera side faces the cap**; in the carry pose the camera side faces up, so the bottle stands up with its mouth up. The pose above tilts about 15° more than the gripping one (the straight-up-and-down pose has all three wrist joints at their limits at once).
- Which orientations and which body heights have a solution was scanned offline (the constants are the `LYING_*` ones in `src/mr.py`).
