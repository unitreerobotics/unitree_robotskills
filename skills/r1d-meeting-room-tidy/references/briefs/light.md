# Brief: go out and turn off the light (fixed)

English | [中文](light.zh.md)

Job skill: `references/jobs/light.md`. About 5 minutes. Right hand. The robot is inside the room at the table edge it was left at, arms down, both hands empty, the right leaf open. The switch is on the corridor side, on the wall to the right of the right door frame; the upper half of the two rockers on the left panel = off.

**Order (each command once; the right hand is raised only once):**

1. `mr.sh go <the place you marked in front of the switch>`, then `mr.sh door face 0.72 0.03`, then `mr.sh view 0.0 -0.28` — **walk out of the room in one go** to the switch in the corridor. Do not go to the place inside the door first, do not look back, do not send `door out map` ("after the patrol just walk straight out and go and turn off the light and close the door"). `go` refused: same command with `force`.
2. Open `view.jpg`: two panels to the right of the door frame, the **left one** is the light → `door sw U V` (the vertical centre line of the left panel, 1/4 of the way down from the top edge).
3. `door swready`.
4. Open the right wrist `wrist_pre.jpg`: the centre line between the two fingers must fall on the middle gap between the two rockers of the left panel — the difference is `DY` (millimetres, + to the left; measure as in step 7 of the job skill).
5. `mr.sh door swpress <DY> -22 depth 40`, then `mr.sh view -0.09 0.7`, then `mr.sh keep light_off`.
6. Read that picture: the light above the room seen through the doorway is off = done. Still on: follow step 9 of the job skill, change one thing and press again (look at the result first and redo, do not judge by the program's `NO touch felt`).
7. `mr.sh front`, then `mr.sh down`. **Hand back where you are, do not back up, do not move** (the next job, closing the door, starts from here).

**Counts as done**: the room is dark in the confirmation picture.
