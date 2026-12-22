# Brief: pen into the pen holder (fixed)

English | [中文](pen.zh.md)

Job skill: `references/jobs/pen.md`. About 9 minutes. Left hand. The robot stands at the table edge beside the pen, arms down; **which end the pen holder is at, look at the picture of the moment** (see in `view` which end of the table it is at, and which way round the table you get there from where you stand) — after gripping, go to that end to put it in.

**Order (each command once):**

1. `view 0.5 0` → `point U V 0` point at one end of the pen → `point U V 0` point at the other end. **Do this step while the arms are not yet raised and the pen is not blocked**: the measured length should be around 14 cm; only 7 cm = you only pointed at the half that shows, retake the picture and point again. → `near p 0.46` (approach only this once).
2. After approaching the table it is **normal** that the pen is hidden by your own hand: do not turn the head to take another picture, do not take another head image. Go straight to `pick pp left 70 pen` — it poses the left hand for a downward grasp, stops 9 cm above the pen, and saves `wrist_pre.jpg`. Refused (`cannot get there` / `different arm posture` / `off by` within 5 cm): **first look at the y midpoint measured in step 1** — > +0.28 = you are standing off: do not try 90/50, `down` → move along the table edge to a midpoint ≈ +0.20 → `view` and point at both ends again → `pick pp left 70 pen` again; only when y is within +0.10…+0.28 do you dry-run `90`, then `50`, and send whichever has a solution.
3. Open `peek/wrist_pre.jpg`: **look at this one picture only** to bring the pen to the exact middle between the two fingers, `pick go U V` once (at most two rounds). Pen between the two fingers → step 4.
4. `pick go` → Open `peek/head.jpg`: the pen is in the left gripper, gone from its place on the table. `keep pen_held`.
5. `go <the place you marked at the table end where the holder is>` → `view 0.5 0` → `point U V 0` point at the edge of the holder's base nearest to you. If the printed |y| is not more than 8 cm, do not move → `near p 0.41`.
6. `view 0.57 0` → `point U V 0 cup` (again the near edge of the holder's base).
7. `into left cup hold dx 40 dz 110 hang 71 lift 450`.
8. Take one `view 0.57 0` (one side of the holder rim visible, holder standing) → **within 30 seconds** `into left drop`. **Never send it downward** (the holder is very light); only if the pen is clearly outside the holder mouth, `into left nudge DX DY 0` to move it horizontally once.
9. `mr.sh view 0.57 0`, then `mr.sh keep pen_in_holder`, then `mr.sh down`, then `mr.sh front`, then `mr.sh status`.

**Do not**: register the water bottle standing next to it or the pen holder as `thing`; send `go` for a few centimetres; send `into left back`. **Do not put the arms down at the table**: if the chair is right beside the hand, `go` to a place along the table where there is no chair, then `down`.

**Counts as done**: in the confirmation picture the pen is in the holder, the holder is standing, and there is no pen fallen out on the table or on the floor.
