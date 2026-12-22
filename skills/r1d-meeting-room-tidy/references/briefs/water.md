# Brief: refill water (fixed)

English | [中文](water.zh.md)

Job skill: `references/jobs/water.md`. About 12 minutes. Right hand pinches the cap and lifts the bottle out → hand over to the left hand → put it down at the right-hand side of the seat the manager names. The robot starts from where the last job ended, arms down, both hands empty.

**Order (each command once; write the commands as in steps 1–13 of the job skill):**

1. `go <the place you marked for the water>` → `view 0.50 0` → `point U V` point at the cap of the bottle to take (how to choose is in step 2 of the job skill; do not take a lying one).
2. `pick p right neck` (move in) → `view 0.57 0` → `point U V` the same cap → `pick p right neck` (hand goes above the cap).
3. Open `wrist_pre.jpg` → `pick go U V` (usually one round) → `pick go` (lift it out).
4. `handover` → Read the left wrist `wrist_pre.jpg` → `pick go L R` only if it is off → `pick go` (left hand grips it) → Open `peek/head.jpg`: the bottle stands in the left hand.
5. `go <the place you marked beside the seat the manager names>`. **When there, do not approach the table: send no `scan`, send no `near`** ("why go forward first every time you put water down, and come back at the end to place it" "you can put it down right where you stand").
6. `view 0.5 0` to see where the chair is → **`go` once 20–25 cm along the table edge towards the chair side** (change only the coordinate along the table edge) → `view 0.5 0` look again → `point U V 0` point at the landing spot: **right next to the outside of the right armrest, 5–15 cm from the table edge, nothing else within 6 cm around it**. The landing spot is decided by the picture; take the coordinate along the table edge at the reachable point closest to the chair (if it is nearer the middle than +0.24, retake). **The landing spot is whatever the picture shows. Do not hold the bottle and stop to think.**
7. `place left p`.
8. `mr.sh view 0.5 0`, then `mr.sh keep water_placed`, then `mr.sh down`, then `mr.sh front`, then `mr.sh status`.

**Counts as done**: in the confirmation picture the bottle stands at the right-hand side of that seat, and the things next to it have not been knocked about.
