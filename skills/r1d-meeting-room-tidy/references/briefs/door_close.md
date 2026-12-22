# Brief: close the door (fixed)

English | [中文](door_close.zh.md)

Job skill: `references/jobs/door_close.md`. About 6 minutes. Left hand, one hand only. The robot is in front of the light switch in the corridor (it has just turned the lights off), arms down, both hands empty, the right leaf open, lights off.

**Order (each command once):**

1. `mr.sh door in 0.42 0.49`, then `mr.sh door here`. Read the three numbers from `door here`: skewed by more than 3° → `mr.sh turn N`, then `mr.sh door here`; less than 0.39 m into the doorway → `mr.sh drive 0.0N`, then `mr.sh door here` (make it up to 0.41).
2. `door cpre left`.
3. `door cgrip 0 0 0 ins 50 look` → `door cgrip 0 0 0 ins 68` (9–15 mm = gripped; reports `tall end`: `door cgrip 30 0 0 ins 68`).
4. **Send as soon as it is gripped, do not pause for even one second:** `mr.sh door cpull -16 xt 0.40`, then `mr.sh door cpull -16 xt 0.40`, then `mr.sh door cpull -16 xt 0.40`, then `mr.sh view 0.25 0.45`, then `mr.sh keep door_held`.
5. Look at `base backed` on the three result lines: **the last two both under 0.02 m = it will not pull any more**. If one of them still backed more than 0.02 m: send `door cpull -16 xt 0.40` again unchanged, until two in a row are under 0.02 m. ("keep pulling back! until it won't pull".) **Do not let go before it will not pull.**
6. Open the `door_held` picture: the two leaves flush, no light through the middle gap, left hand still gripping the handle.
7. `mr.sh door crel`, then `mr.sh down`, then `mr.sh status`.

**Do not**: let go because it "looks closed" in the picture — a 3–4° gap still open does not show in the picture, the condition for letting go is step 5; do not hold the handle and stop to think.

**Counts as done**: step 5 will not pull any more + no light through the middle gap in the step 6 picture.
