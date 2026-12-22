# Brief: push the brochures into one stack (fixed)

English | [中文](brochure.zh.md)

Job skill: `references/jobs/brochure.md`. About 8 minutes. **Only two pushes: one left-right, one from outside the table edge.** The robot stands at the table edge beside the brochures, arms down; the chair is on your right.

**Order (each command once; send no `scan` at all during this job):**

1. `view 0.5 0` → `point U V 0` point at the middle of the stack front to back → `near p 0.31`.
2. `view 0.57 0` → `point U V 0` point at the nearest end of the stack, then at the farthest end (the end that hangs over the table edge cannot be pointed at, do not point at it again and again: use the other end ∓ the 30 cm length of the brochures). Centre line = average of the two:
   - 0.28–0.34: carry on.
   - More than 0.34: send `near p X` once more (X = 0.31 − the excess), make up this once only, measure again.
3. **On the line of the centre line** ("best to push the centre line"): `point U V 0` the leftmost edge of the whole stack → `point U V 0` the rightmost edge. The middle of the two points should be 2–5 cm to the right of straight ahead; more than 6 cm to the right, or the centre line not in 0.28–0.34: **do not `down`, do not back out** — make up one `near p X` only (X = 0.31 − the excess), measure again; if it is still out of range, hand back with the hands raised (a motor fault once happened on the arms-down movement beside the chair).
4. `dry gather pp out 30 width 216 tilt 20 rr 4 rl 4 zl -4 z -4 con 0.08 rel 0` → if it says `GATHER DONE`, drop `dry` and send it unchanged. **The dry run only tells you whether it has a solution and whether the program itself refuses; add no threshold of your own.**
   `rel 0` = after the push the two hands do not open outwards, they lift straight up.
5. Open `gather.jpg`. **After the two sides are aligned, push the near end (the lower edge) back to the table edge**: **straight away** (no `down`, no moving) push from outside the table edge: estimate how many millimetres the near end hangs over the table edge, add 20 → `dry gather near2 over <millimetres> back right past 60` → if it has a solution, drop `dry` and send it (reports `no posture … torso`: add `d 450` as in the job skill's failure table; reports `RAN TO ITS END WITHOUT FEELING THE EDGE`: if an edge still shows in the picture, push again with the new overhang + 20, do not hand back).
6. Open `gather.jpg`: **look at the near, far, left and right edges one by one**, and say for each edge whether you "can see / cannot see the colour of the brochure underneath"; one stack, no colour of the brochure underneath showing on any of the four sides, near end flush with the table edge. `mr.sh keep bro_g gather` (**before `down`**) → do not put the arms down at the table: if the chair is right beside the right hand, `mr.sh go <a place along the table where there is no chair>`, then `mr.sh view 0.57 0`, then `mr.sh keep bro_done`, then `mr.sh front`, then `mr.sh status` (`go` raises and lowers the arms by itself); use `down` only when there is no chair next to you.

**Do not**: lower `width` below 216 to "squeeze them tight" (if gripped, lifting the hands drags them askew), and do not leave `rel 0` out of the command (without it the default is `rel 10`: each hand lets go 10 mm outwards before it lifts, instead of lifting from where it pressed); do not change the row of points near the body to make the hands reach; do not put the arms down when the hands are raised and the chair is right beside the right hand.

**Edge still showing**: follow step 7 of the job skill and change one thing only, then push again; before every push, point at the outer edges on the centre-line row again. **No limit on the number of tries, do not hand back.**

**Counts as done**: no edge showing in the `gather.jpg` taken when approaching the table.
