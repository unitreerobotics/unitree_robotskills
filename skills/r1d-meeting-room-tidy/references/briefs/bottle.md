# Brief: throw the lying empty bottle into the bin (fixed)

English | [中文](bottle.zh.md)

Job skill: `references/jobs/bottle.md`. About 8 minutes. Lying = empty bottle. The robot stands at the table edge beside the bottle, arms down; the bin is at the place you marked for it (the name you gave it in the start message).

**Order (each command once; write the commands as the job skill does):**

1. `view 0.5 0` → `point U V 27` point at the bottom end of the bottle → `point U V 27` point at the cap end.
2. `pick pp lying` (to specify the hand, `pick pp left lying`) → Open `wrist_pre.jpg`, off → `pick go U V` (at most two rounds) → `pick go`.
3. Open `peek/head.jpg`: the bottle stands in the hand the command chose (the `plan:` line and the result line name it), mouth up. `keep lying_grasp`.
4. `go <the place you marked for the bin>` → `view 0.57 0` → `point U V -435` point at the centre of the bin opening (the result line must read about the height of the rim above the floor) → `bin X Y` (copy the x y printed by the previous command).
5. `drop left|right` — the hand that holds the bottle.
6. `mr.sh view 0.57 0`, then `mr.sh keep bin_after_drop`, then `mr.sh down`, then `mr.sh front`, then `mr.sh status`.

**Leave as soon as it is dropped** ("once the rubbish is dropped just walk away"): keep only the one picture in step 6, no more pictures to the left of the bin or to the right of the bin. **"The hand that held the bottle is empty; no bottle on the floor in front of the bin, to its left or to its right" = in**, write `DID` like that and name the hand. A bottle on the floor: write plainly which side it fell on, hand back, do not go and pick it up.

**Counts as done**: the hand that held the bottle is empty (name it in the report), no bottle on the floor around the bin in the confirmation picture.
