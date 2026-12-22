# Brief: open the door and go in (fixed)

English | [中文](door_open.zh.md)

Job skill: `references/jobs/door_open.md`. About 7 minutes. The robot is in front of the door (at the place you marked in front of it), both leaves shut tight, arms down.

**Order (each command once; the left hand is raised only once):**

1. `mr.sh door look`, then `mr.sh door face 1.0`, then `mr.sh view 0.05 0.3` — it only counts as having measured the door once you read `door … m ahead | robot … m left of the right edge`.
2. Open `view.jpg`, find the middle of the handle lever of the right leaf → `door handle U V`. Look at the `lever 0.NNN m left of the right edge` it reports, work out `DY` = −(0.NNN − the lever's design distance from the right door frame, as the job skill gives it) × 1000 (millimetres).
3. `mr.sh door ready 0.52`, then `mr.sh door press DY 0 down 180 push 0` — press as soon as it is ready, no pause in between, no looking at pictures.
4. `mr.sh door open 0.35 sweep 0`, then `mr.sh door open 0.15 sweep -0.5`, then `mr.sh door angle`. **After these two pushes, if `door angle` is under 80°, add one `door open 0.10 sweep -0.5`; after adding one, 75° or more is enough to go in, do not fine-tune back and forth** ("once it is open about right, just … push against it").
5. `mr.sh down`, then `mr.sh drive 1.0`, then `mr.sh front`, then `mr.sh here <the place you marked inside the door>` — needs 90 % or more and the `doorway kept in the map frame` line (turning the lights off needs it).

**When it does not work (do not hand back)**: step 3's `door ready` reports `FAILED`: `door look` once, then send `door ready 0.52` again, this once only.
- The door did not spring open: change `DY` / `DZ` or go deeper from the picture; then `door press DY DZ down NNN push 0` — after a press that did not open the door the press stays armed (`THE DOOR DID NOT OPEN: press again with …`), so the next `door press …` puts the hand back on the lever by itself and `door ready` is not needed; `door ready first` appears only when no press is armed (a fresh start, or after the door did open).
- The door opens only 1–2° (the force did not go in): deepen the press to `down 200` (210 at most), add `push 5`, move the press point 4–5 cm lower, send again; if it still does not open, keep changing where you press (move DY 5–8 mm towards the tip of the lever, retake the picture and point at the handle again), **no limit on the number of tries**.
- `door ready 0.52` reports `too much sideways`: `turn 180` → `drive 0.5` → `turn 180` → `door face 0.90`, then ready. For anything else follow the job skill's failure table.

**Counts as done**: the robot is inside at the place you marked inside the door, `here` 90 % or more, the right leaf open, arms down. Confirmation picture: `keep door_open_in`.
