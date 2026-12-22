# Brief: remote into the box (fixed)

English | [中文](remote.zh.md)

Job skill: `references/jobs/remote.md`. About 15 minutes. Right hand. The remote is on the table; the box is on the wall (the place you marked in front of it is named in the start message). The robot stands at the table edge beside the remote, arms down.

**Order (each command once; write the commands and the numbers as in steps 1–8 of the job skill):**

1. `view 0.5 0` → `point U V 0` point at the middle of the remote. Only if it is out of the right hand's reach, `go` once along the table edge → `near p 0.45`.
2. After approaching the table, point at both ends → `pick pp right 55 0 24 14 look` → Open `wrist_pre.jpg`, correct only if it is off → `pick go` → Open `peek/head.jpg`: the remote is in the right gripper, screen end up.
3. `go <the place you marked in front of the box>` → `wall <the two numbers the job skill gives for this box>`.
4. `into right box hold gap 60` (raise the right hand only) → `into right wall` (keep going in until it touches the wall; "going in is nothing to be afraid of").
5. Only after it touches the wall look at left-right: look at the picture as in step 6 of the job skill, correct once if it is off, then touch the wall again.
6. Straight down: `into right nudge 0 0 -30`, look at the right wrist image after each one; **as soon as the lower end has gone a little way into the box mouth, `into right drop`, once it is in let go, no more nudging** ("once the remote is in the box just let go").
7. `mr.sh view -0.1 -0.55`, then `mr.sh keep remote_in_box` → Read: the screen end shows above the box mouth → `mr.sh down`, then `mr.sh view 0.57 0`, then `mr.sh keep remote_floor`, then `mr.sh front`, then `mr.sh status` (no remote on the floor).

**Send the next command within 30 seconds after each `nudge`** (each nudge takes 1–1.5 minutes of thinking if you let it).

**Counts as done**: in the confirmation picture the remote is in the box, screen end up; none on the floor.
