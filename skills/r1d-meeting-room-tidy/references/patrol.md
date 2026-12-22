# R1-D: meeting-room patrol (manager)

English | [中文](patrol.zh.md)

The manager does only five things: **start work, patrol, look at pictures and identify jobs, hand out jobs and watch / check them, keep the ledger and finish**. How to grip, how to place, and the navigation, approaching the table and looking at pictures while working, are all done in the sub-agent.

```
references/base_rules.md     everyone reads it: rules, the three kinds of numbers, sending commands, saved places, looking at pictures and approaching the table, limits, general failures, hand-back format
references/patrol.md         this page: the manager's flow
small skill (one per job)    the table in section 4; read by the sub-agent
scripts/mr.sh                the only command entry
scripts/watch_job.sh         the checking script that watches the sub-agent after a job is handed out (section 6)
run ledger                   runs/<month day>_<name>_<hour minute>.md
```

**The manager reads before starting work:** `references/base_rules.md` → this page. Do not read the steps of the small skills (those are the sub-agent's).

## 0. The whole-run flow

**Do the whole run according to `references/whole_run.md`** (the order is decided on site: see the whole table, do the nearest, look again). Where it differs from the text below, that page is what counts.

```
(starting point →) walk to where the table is in view → look at the whole table → do one job each time you see one → a lap with no jobs → light off → close the door → (finishing as the prompt says otherwise)
   └ the manager walks this itself ┘      └────── sections 2–6 of this page ──────┘      └ references/jobs/light.md → references/jobs/door_close.md ┘
```

- Where the run starts and ends and whether the operator is present are stated by the prompt of this run; **which job is done first is not** — the manager decides that on site (section 2). Battery as in section 8: do not cut steps because of the battery. If the prompt says nothing about leaving the room: finish at the stand-by place you marked for this venue.
- **Starting from a corridor or anywhere else** (where the starting point is and what coordinates `here` uses are stated by the prompt of this run; below are the general steps, done by the manager itself):
  1. `here <place name>` or `here X Y heading`: needs `confirmed by the lidar` and **90 % or more**, and read whether the position it reports is where you expect.
  2. **Check once more with your eyes**: turn the head to the side (`view -0.05 1.57` / `view -0.05 -1.57`) and look at a door number or another landmark; go on only if it matches the starting point the prompt says; `front` after looking. A long straight corridor can still match when the robot is shifted a few metres along it; if the position is wrong the keep-out areas are wrong with it (they only govern `go`). If it does not match: do not walk, find the position as in section 8.
  3. `start` → `go` to the door, with the target on a point you marked in front of the door. `no way`: most likely someone is passing; wait 10 seconds, take a look with `view 0.3 0`, and send it again when it is empty.
  4. Arrived: `door look` should give about 1.2 m and a doorway about 1.75 m wide; then `view` once more to see that both leaves are closed. Then hand out `references/jobs/door_open.md`.
- **`here <place name>` is used only when the picture shows the robot really standing at that place** (when the operator places the robot there at the start of work, and after a door has been closed). If the position is lost half-way, do not send it: look at a picture first as in section 8.
- Door opening, light off and door close are fixed steps the manager arranges in order (one sub-agent for each). **Light off first, then close the door.** Whether it is closed tight is decided by the picture.
- The first thing after entering the room is to tie the map back in with `here <the place you marked inside the door>` (90 % or more, and there must also be a line `doorway kept in the map frame` — leaving the room depends on it). Without that line: record it in the ledger; if `door out map` reports `no doorway kept` when leaving, tell the sub-agent of `references/jobs/light.md` in the brief to use the alternative way on its page. Leaving the room: walk straight out through the open doorway with one `go` to the point you marked in front of the switch; `door out map` is only the alternative; do not send `door out` without `map`.
- **Do not send a backward `drive` in a corridor or a doorway; forward `drive` / `turn` are used only in the few places written in the small skill's steps; to move somewhere yourself use `go`** (the keep-out areas only govern `go`).

## 1. Starting work

Follow the table in section 3 of `references/base_rules.md` up to step 6, then:

- `mark`: the places this venue needs are there (each table side you will use, the bin, the water, the box, inside and outside the door, in front of the switch, a stand-by place). If some are missing: put the saved room back with `bash scripts/mr.sh room use <name>`, or map the venue as in `references/mapping.md`; do not map again in a hurry.
- Create a new run ledger and write the start-of-work line (time, battery, localisation match percentage, how many cameras, `site gap`).
- The manager does not open web pages itself.

## 2. Patrol: look at the whole table first, do the nearest first

"Go first to where the whole table can be seen, do what you see as far as you get, and each time after doing one look at the nearest job at hand"; "the smarter it looks the better". **Do not go to the table corners.**

How to do it (the manager sends these itself; run motion commands in the background and look at the output at short intervals):

1. **Walk to a place where the whole table top is in view** (a table edge with nothing in the way): **do not send `survey`** (it saves people and things that are standing nearby into the map, and after that there is "something" there) → `view 0.5 0`, `view 0.45 0.8`, `view 0.45 -0.8`. The three pictures show the whole table. **Make a table of the things you see that might be jobs**: what it is, where on the table it is, roughly how far from the robot. **This table is only "what might be there"; do not conclude "no jobs".**
2. **Pick the one nearest to where the robot is now**: `go` to stand at the table edge beside it → `view 0.5 0` for a close look (section 3) → if it is a job, hand it out on the spot (sections 4, 6).
3. **After it is done, look again from where you stand** (`view 0.5 0`, `view 0.45 ±0.8`): update that table, and pick the next one nearest to where you stand now. Distance is measured along the path around the table (to get to the opposite side you go around a short end).
4. **Every part of the table top must have been looked at closely once** to count as seen (whether the brochures are lined up, whether there is standing water, whether there is a pen / lying bottle / remote): walk along each edge the table has, and look closely at each seat's left-hand side and right-hand side.
5. Nothing left in the table: **the confirmation lap** — once around the table, three pictures at each place you stop, and wherever you are unsure take a close look. The run is complete only if not a single job is seen in this lap. If something was done in a lap, or things were knocked about → walk one more lap.

- Arms down throughout; the manager sends no command that raises the arms. Open `peek/view.jpg` for every picture; write one line in the ledger even if the table top is empty.
- No fixed order, by distance; **the remote is also by distance**. Several jobs at the same place: first take the tall one near the table edge (it blocks the hand), then push the brochures, then refill water.
- `go` refused / `no way` / `no room`: **first `view` and see whether there is really something on that patch of floor, then conclude** (rule 18 in section 1 and section 4 of `references/base_rules.md`: in a venue that has been cleared, the picture is empty → **add `force` to the same command** (in the room, straight line shorter than 1 m; for farther, split into two legs), **do not `survey` first** — `survey` adds points and clears none. Only if there really is something in the picture, use a neighbouring point). Record it in the ledger. **When a sub-agent reports "blocked / out of reach / cannot get there", the same applies: look at one picture yourself first before believing it.** **When `go` fails half-way (`GO FAILED`, `LIDAR FIX REFUSED`, stopped somewhere unexpected): look at pictures first and then localise as in section 8; do not casually send `here <place name>`.** When the map does not match the scene (`go` refused again and again): look at a picture as in the sentence above, `force`; **do not send `survey` for this, and never a `survey room` with a small rectangle** (section 4 of `references/base_rules.md`).

## 3. Seeing something: walk up and look again, then conclude

**Before concluding (whether it is a job, which small skill to hand out) there must be a picture with "the thing straight ahead, within 1 m of the robot".** Looking from afar, two brochures that are not stacked neatly can look like "a single one, not a job".

- The thing is at a table edge: `go` to stand at that edge beside it → `view 0.5 0`.
- Not straight in front: `view` → `point U V 0` at it → read the printed x y → `go X Y heading` along the table edge to stand straight opposite it → `view 0.5 0`.
- The thing is in the middle of the table (more than 0.6 m from every edge): first take another picture from the nearest edge; only if it really is in the middle record "out of reach". The operator does not place things where they cannot be done; most likely the wrong edge was measured.
- Brochures: count how many, whether the edges are lined up; if unsure, treat it as a job.

**It is a job: take one close picture and hand it over; getting the thing in front belongs to the sub-agent**:

1. Arrive beside the thing → `view 0.5 0` → open the picture → identify the job → `mr.sh keep <job name>_look`. **Only this one picture**; the manager sends no `point`, `stops p`, `dry pick`, and no `go` for getting the thing in front.
2. The thing is outside the middle third of the picture (roughly more than 0.4 m from straight ahead): `go` once along the table edge to stand roughly opposite it (on a long edge change only y; if refused, add `force` straight away as in section 4 of `references/base_rules.md`), then `view 0.5 0` + `keep`. Only this once, do not correct a few centimetres.
3. Send "start": the path of the picture, roughly (U, V) of the thing in the picture, its appearance and orientation, what is beside it that must not be touched (**if a chair is right beside, say on which side**), its first command (`view 0.5 0`). Do not write "already lined up", do not write the offset numbers.
4. The sub-agent itself: point at the middle → if off beyond the threshold move once along the table edge, point again → approach the table → work (section 5 "getting the thing in front" and section 8 of `references/base_rules.md`).
5. Water refill, door opening, light off and door close do not need getting the thing in front. Where the pen holder is: look in this picture / the picture of the previous place and write it in the message.

**Do not misidentify things**: **the cap above the body = standing**, no matter whether it looks slanted in the picture — in a wide-angle picture a standing bottle at the left or right edge is slanted; a lying bottle is horizontal, the whole side of the body can be seen, and the cap and the bottom are about the same height. **The manager decides what to do first: look at the whole room, list the jobs, take the nearest / the one in the way first, look again after each one.** Nobody else fixes the order; "where things were" in the notes or the ledger of a previous run does not count.

## 4. Identifying jobs: what you see → which job to hand out

| Seen | The manager judges first (written into the brief) | Hand out |
|---|---|---|
| **A bottle lying on its side = empty bottle** | Do not look at the water level: lying down means empty, it has to be thrown away. Roughly which way the cap points | `references/jobs/bottle.md` |
| No standing water at a seat where there should be one | Which seat. A lying bottle does not count as its water: throw the lying bottle first, then refill | `references/jobs/water.md` |
| A standing bottle is not where the others are | Which seat it should go to, and which hand is to take it | No job page of its own: hand out a sub-agent with the steps written here — grasp from the side as in `references/side_grasp.md` (`view` → `point U V <height mm>` at the cap → `pick p left\|right` → centre with `pick go L R` → `pick go`), then `go <the place at that seat>` → `view 0.5 0` → `point U V 0` at an empty patch of table within 15 cm of the table edge → `place left p` / `place right p` (the hand that holds the bottle; it is set down upright, mouth up) → one picture that it stands → `down`, `front`, `status` |
| A pen lying flat on the table, not in the pen holder (**one pen at a time**: one hand-out puts one pen) | Where the pen holder is now, whether it is standing (lying down: first see whether it can be stood up, see "made a mess" in section 6) | `references/jobs/pen.md` |
| Brochures spread out of line (at most two at each place) | How many, which lies on which. Only one and placed straight: not a job | `references/jobs/brochure.md` |
| The remote is on the table | Which way the screen end faces | `references/jobs/remote.md` |
| A single brochure lying crooked | — | Do not hand out (straightening a single brochure is a draft, not in this package). Record it, report |
| A standing bottle at a seat | — | Leave it |
| Tissue pack, phone, keys, ID card, computer, other clutter | — | Leave it, mention it in the report |
| Paper ball | — | This job no longer exists (this package does not include paper balls, do not hand out) |

**The brief does not contain station coordinates, offsets or "how far in front of the body"** (rule 5 in section 1 of the base rules). Seats, the bin, the water and the box may be named; where a thing is is written only as "where it is in this picture now".

## 5. What every seat has (the layout of this venue, read from the pictures)

Every seat: **a stack of brochures on the left-hand side (at most two, to be stacked neatly), a standing bottle of water on the right-hand side** (10–15 cm from the table edge; refilled water also goes on the right-hand side). How to say a place to the operator: the left-hand / right-hand side of seat N, and which table edge that is (by the door, by the window, by the bin, by the switch).

Fixed for the venue: where the bin is, where the water is, where the box on the wall is, where the door and the switch are. **The pen holder, pens, brochures, bottles and remote are placed differently every time, go by the pictures taken during the patrol**; the layout of the previous run recorded in the ledger is not used to find things.

## 6. Handing out jobs, watching, checking

**The whole run uses fixed prompts, nothing is written on the spot.** The text is in `references/`: `references/whole_run.md` (order, starting work, finishing; section 4 has the two fixed texts for pre-warm and "start"), `references/subagent_rules.md`, and one `references/briefs/<job>.md` for each job. **The manager only fills in the angle-bracketed parts of those two texts and adds not a single word more, no invented numbers or thresholds.** The brief template in this section is used only when it is **not a whole run** (the operator asks for a single job, or a new job has no fixed brief yet); the parts on watching, checking and what to do on failure stay the same in a whole run.

**One job, one sub-agent, from start to finish; only one agent sends motion commands at a time.** (When the operator says on his own "do one job" / "try it", the manager does it itself and does not hand it out.)

Which model, how to start: the same tier as the manager (the same model as the manager, opened as a new sub-agent); no way back, **if it was not done, use the same window to tell it how to adjust, do not open a new one**. Do not use `fork`. **When the operator is present, say one sentence in the conversation on arriving at each place, on handing out each job and on receiving each one.**

**Pre-warm, start fresh, do not reuse**:

- While the previous job is being done, start the sub-agent for the **next** job: the brief follows the template below, with one sentence added at the top: "**Pre-warm only for now: read the documents, send not a single `mr.sh`, reply `READY` and the order of commands you intend to send, then wait for my 'start'.**"; write "wait for the 'start' message" in the two lines "where the thing is" and "current state".
- After the robot has arrived beside the thing and taken the close picture (section 3), send it a message "start": the path of that picture and where the thing is in it, whether it is lined up, the robot's current state, **the few items in the `NEW` of the previous job's hand-back that are useful to it**, and its first command.
- **A new job uses a new sub-agent; an agent that did the previous job is not used for a new job** — not even for the same kind of job, not even "no need to read the documents again" (a reused agent carried over "a stack like the previous one counts as lined up": it pushed with an edge showing, not all the way, and still reported `done`). **The same job not done / stopped / the picture not good enough: use the same window**, tell it the one thing to change, and let it carry on — do not open a new one.
- When what the next job is can only be known on arriving: pre-warm the one you expect from what you saw; if on arrival it turns out not to be that job, stop it and start the right one. The order is yours to choose.
- Pre-warming saves about a minute per job and does not take the robot's time: a pre-warmed agent reads the documents and sends its first command much sooner than one that is left to work out the order by itself.

**How long each job takes** (for planning the time and for seeing "is this dawdling", **not a threshold for giving up**): door opening 6–26 minutes, pen 9–31, water refill 12–24, remote 15–36, brochures 8–15, lying bottle 8–13, light off 5–18, door close 6–8. If a sub-agent has used half the time and has not started (the log has only `view` / `point` / small `go`): send one sentence "if it is within reach, do it now".

**Brief** (short; the sub-agent knows only what is written here):

```
You are operating a real R1-D robot, doing one small meeting-room job. <whether the operator is present: write as the prompt of this run says>. The working directory is the root of this skill.
Read first (read them before sending any command):
  references/base_rules.md
  references/jobs/<job>.md (also read the files it tells you to read)
Do not change code or documents. Put MR_WHO=<job name> in front of every command.
First command: `view 0.5 0` (jobs on the table: point once at the middle of the thing yourself and get it in front yourself, base rules sections 5 and 8) / <for jobs that need no getting in front, write as the small skill says>. If it reports `RECORDING NOT RUNNING` / `not engaged` / cannot be sent: do nothing, hand back at once.
For commands that move — go, door …, pick, into, gather — set the timeout of the terminal command to 300 s or more (the default 2 minutes cuts off a command that is half-way there).
This job: <one sentence>
Where the thing is: <which table edge, which seat's left- / right-hand side; the path of the close picture (printed by keep) and roughly (U, V) of the thing in the picture; appearance, orientation; what is beside it that must not be touched>
Getting it in front: you do it yourself (the manager only brought the robot to the table edge; with the arms down point at the middle of the thing first, if it is off beyond the threshold move once along the table edge and point again, then approach the table). The chair right beside is on your <left / right> hand side.
Push ahead: in the room there is nothing apart from the furniture that was there when the map was made. If a command says something is in the way / nowhere to back up / kept back: look at one picture, and if it is not one of those few things carry on (add force to a go along the table edge; otherwise follow base rules sections 4 and 7),
        **do not survey, do not scan, do not down to start over, do not pick back to start over; do not stop before the grasp / push that should be done has been done**; with the hand raised and a chair right beside, do not lower the arms (hand back first).
Already judged: <e.g. "lying down = empty bottle, to be thrown away" / "the right-hand side of seat N is short of water">
Which hand / target: <…; for a fixed target write its name (the bin, the water, the box on the wall, the right-hand side of seat N), for a thing placed by a person write "which edge it is at now and roughly where in the picture">
How it failed last time, what to change this time: <for the first hand-out write "first time">
How to do it: follow the steps of the small skill one after another, each step once. Where to stand, where the hand lands and the pose for placing are decided from your picture now; coordinates and offsets you read from earlier are only a record.
        If it is within reach, do it; do not move back and forth, do not measure repeatedly. Do not skip a single one of the picture checks written in the small skill's steps (after closing the jaws look whether it is in the hand, after letting go look at the container and the floor);
        send them one by one, do not string them together yourself. If the same way fails twice, change one thing (the other hand / move along the table edge / the other side of the table);
        **no limit on the number of tries**: if it did not work, look at the last picture and numbers, change only one thing, try again;
        stop only for a motor fault (FAULTS not empty). If you really cannot think of one more thing to change: hand back in a safe state, writing clearly which things you tried and the picture and numbers of each — the manager hands it out again.
The operator's words: <the most important sentence of the "operator's words" at the top of the small skill>
Current state: work has started (`start` done); the robot is at <where it stands>, arms down, both hands empty, waist 0; the bin is registered; do not touch the gap for approaching the table.
Boundaries: do only this one job. Do not start / stop the recording, no push / park / start / survey. If something fell over or dropped: stop, look at one picture, hand back (write which command it was after).
Before handing back: with nothing in the hand, `mr.sh down`, then `mr.sh front`, then `mr.sh status`; hands matches reality; keep the confirmation picture with mr.sh keep (3 at most). Hand back in the format of base rules section 8.
Findings of the previous job: <what in the previous sub-agent's NEW is useful for this job; if none write "none">
```

**Start the checking script right after handing out / sending "start"** (run it in the background; it does not touch the robot, it only reads the command log and the marks `mr.sh` leaves, and exits to wake the manager when something is wrong). **Before handing out a new job, stop the previous script that is still running (stop it) and then start a new one** — it reads from the moment it starts.

```bash
bash scripts/watch_job.sh 12 <job name>        # run it in the background; an agent that was not pre-warmed and has to read documents first: … 12 <job name> 240
```

What it recognises:

- Only the commands sent by the sub-agent of this job (by `MR_WHO`); `status` sent by the manager itself does not count. This holds for the counts ("same failure twice", "three failures", "measuring a lot"): the manager's own measurements and failures never wake the watch. A `released / fault / stop line` and a `no result line` are seen whoever sent the command — they are the robot's state, not the agent's doing.
- A command that is running does not count as "quiet" (one `go` or door pull can run for over 100 seconds); `dry` and `keep` also count as activity.
- What it counts as "failure": the result line has `FAILED`; or "`DONE` but not done" — `NOT HELD`, `NOT CLOSED`, `edges not understood`, `STOPPED: …` (`STOPPED: SHUT` does not count). The verbs of `door` are separated by the second word. Commands that look and measure, such as `view` / `point` / `status` / `dry`, are not motions: their failure is not counted, and in between they do not break a "run".

| It says | Manager |
|---|---|
| `WATCH: released / fault / stop line` | `status` (look at `FAULTS`). The line has `not engaged` and `FAULTS []`: the controller let go by itself (section 2 of `references/base_rules.md`) → `start` → `down` → tell the sub-agent to start again (it has most likely already handed back: start a new one). There is a motor fault: stop the sub-agent, no more moving, handle as the prompt says. `STOPPED BY OPERATOR` with no fault: have it `start` and carry on, restart the script |
| `WATCH: no first command` | 75 seconds after "start" was sent (240 for one not pre-warmed) it has sent not a single command: look at its output — stuck at a permission prompt, still reading documents, or already handed back. **Checking within 1 minute whether the first command went through is the manager's job**, this is the fallback |
| `WATCH: quiet` | 90 seconds with none of its commands and no command running. It also prints what the last command was: **if the last result is `WAITING` (the hand is raised above the thing / in front of the switch / in front of the handle, waiting), look at the sub-agent at once** — it lost its connection or got stuck: stop it, and get the hand back as in "the sub-agent was stopped / cut off half-way" below. If it is only reading pictures or thinking: restart the script and keep waiting; if this happens twice in a row, send one sentence "each step once, send the next one right after looking at the picture" |
| `WATCH: same failure twice` | Exactly the same command (same verb and same arguments) failed twice in a row: send one sentence "the same way has failed twice, change one thing or put it down safely and hand back" |
| `WATCH: three failures in a row` | The same verb failed three times with different arguments: it is changing its approach but not succeeding. Look at those three lines and the pictures it kept, tell it what you see (what is off), or have it hand back and hand the job out again to another agent with the results of these three times |
| `WATCH: no result line` | One command ended without a result line (most likely cut off by the terminal command timeout, the robot may still be moving): `status` to see where the robot stopped; tell the sub-agent to set the timeout of such commands to 300 s or more |
| `WATCH: measuring a lot` | It is measuring over and over. send one sentence: "it's right there next to you… just go roughly there, open the hand, point the gripper down and grab", and have it act now or hand back; restart the script |
| `WATCH: look` | A routine look (not a time limit): if the log is normal, restart the script |

Stopping the sub-agent is used only when it is stuck, repeats the same thing and does not listen, or there is a risk; there is no time limit.

**While a sub-agent is working, the manager looks once a minute at its last three lines in the command log** (`grep "| <job name> |" runs/cmd_live.log | tail -3`; the checking script is only a fallback). **Two result lines in a row that are not a clean `DONE` (`kept back`, `ONLY N of`, refused, `FAILED` all count), or the same verb appearing a third time without the job moving forward: send it a message on the spot and say clearly what to send next** (the one that pushes ahead, not "measure once more"). If it sent `scan` / sent `down` without doing the job: call it to a halt at once.

**Two more things the manager looks at itself (sends no command, only Reads the picture)** — the program can report "done" when it is not:
- `pick go … held True` appears in the log: Open `peek/head.jpg`, the thing is in the hand and the one that was on the table is gone. If the hand is empty and it then sent `go`: send it a message at once to call it to a halt.
- `drop` / `into … drop` / `place` appears in the log: wait for the picture of the container / landing spot it takes, Open it; the thing is not in the container → tell the operator on the spot "it did not go in, it fell at X / was not seen", do not record `done`.

**After receiving the result (do this for every job, do not skip):**

1. `status`: both hands `None`, arms down, waist 0, position, matching `STATE`. Arms not down: `pick back` → `down`. `site`: the gap for approaching the table is unchanged.
2. Read the confirmation picture in `PICTURE`, **and take one close picture yourself** (`view 0.5 0`, while the robot is still where it worked): is `done` true — is the thing really where it should be, and was nothing beside it knocked out of order. **If the picture shows it is not good enough (an edge of the brochures still showing, the bottle put down crooked): do not record `done`, do not wait for the operator to speak, hand out one more on the spot.** **The judgement needs a decisive picture**: for brochures look at `gather.jpg` taken at the table (the head almost straight down; in a picture taken from further back the far end is squashed and 2 cm looks like 1 cm); for closing the door look at the `view 0.25 0.45` with the hand still gripping the handle (kept by the sub-agent, step 7 of `references/jobs/door_close.md`); for dropping into the bin: the head picture cannot see the bottom of the bin, so look at the picture the sub-agent kept right after letting go (taken toward the bin mouth, see the failure table in `references/base_rules.md`) and at the floor around it. **With no decisive picture, record honestly "no picture as evidence", do not record it as done**, and ask the operator to take a look.
   **Read the picture the sub-agent kept (the path in `PICTURE`), or send one `view` yourself — do not go and copy `peek/view.jpg` just because you saw its command in the log.** A picture copied that way can be the old one left by the previous command. If what the picture shows does not match what was just done (the hand not gripping, the thing still in its place), suspect first that it is an old picture and Read again. **When the operator is present, whether "it was done" is decided by what he says**: his standard is stricter than the documents' (brochures: no edge showing).
3. Record it in the ledger; `NEW` goes into the ledger first; `LEFT` goes into the to-do.
4. The robot has been to the bin / the water and the confirmation picture is clear: do not go back specially, the confirmation lap will look again.
5. **For jobs that put something into a container (box, bin, pen holder): besides the container, also look at the floor** — by the robot's feet and within 1 m behind it (`view 0.57 0`, `view 0.57 ±0.9`). A remote that fell 0.5 m behind the robot is not seen when only the area right below the box is looked at.

**What to do when it failed** ("as long as you don't fault yourself, keep doing whatever can be done, unless you are sure it can't be done at all, then skip it for now, but at the end you must sum up why and how to change it afterwards"):

| What was handed back | Manager |
|---|---|
| `failed`, the thing is still there, the state has not got worse | **First find out why** (the `NEW` of the hand-back, the command log; for a contact failure look at the pictures of that command, end of base rules section 5: the `view` and wrist pictures the sub-agent kept, and if they are not enough take a close picture yourself on the spot), **then hand it out once more, and it must change one thing**: the other hand / move along the table edge until straight / the other side of the table / the way said in `NEW`. Write clearly in the brief how it failed last time and what to change this time |
| Done but not good enough (brochures pushed but still a little off, bottle put down crooked) | **Get it right in one go as far as possible; if there is an offset at the end, one more adjustment is fine.** So: do it carefully the first time as described, do not force it when the conditions are wrong just because "it can be adjusted anyway"; if the close picture after the hand-back shows an offset, hand out one more adjustment, and record both times in the ledger |
| Failed again | **The brief does not say "try N more times and then give up / put it back".** If there is still an untried way, keep trying with changes. **Three kinds count as "sure it can't be done"**: everything that can be changed has been changed; the same cause appears again after changing the approach; doing it again risks a motor fault / damaging the thing. Then skip it: record in the ledger "skipped + reason + how to change it later", and carry on with the rest. This thing no longer counts as a job afterwards |
| Still holding something | Bottle → hand out a sub-agent to put it back on the table with the hand that holds it: `view 0.5 0` → `point U V 0` at an empty patch of table within 15 cm of the table edge → `place left p` / `place right p` (it is set down upright, mouth up) → one picture that it stands; pen / remote → the brief tells it to put it back on an empty spot of the table (`place hand p`). Only continue the patrol once it is put down safely |
| **Made a mess** (pen holder fell over, brochures pushed crooked, bottle knocked over, something pushed elsewhere; "if it can be fixed, think of a way to fix it, use your wits, if not then leave it, but at the end you must tell me how it got like this") | First look at the pictures of the commands around it to see which motion did it, record it. Then think of a way: lying bottle → now it is "a bottle lying down", but it is full, if it cannot be stood up leave it (**a full lying bottle is not thrown away**, record it); a pen fell on the table → it is still the pen job, hand it out again; brochures crooked → if still within reach, treat it as "brochures out of line" and hand out one more push; pen holder fallen over → hand out a sub-agent to try standing it up (write clearly in the brief: there is no ready-made way, think with the existing verbs, for example grip the rim of the holder from above, lift it and set it upright; do not press down on light things; if two approaches do not work, leave it). **Things that fell on the floor are not picked up**, record it |
| `skipped` (does not match the brief) | The manager looks at one more close picture itself and changes its judgement; hand out another job if another one should be handed out |
| Reported a code problem | Do not change it during this run. Record it, work around it if possible; if it cannot be worked around, skip this job |
| `MOTOR FAULT` / camera dropped offline | Stop sending commands, `status`. A motor fault (`FAULTS` not empty) only clears with a power cycle: **do not move the robot any more**, handle as the prompt says |
| The sub-agent was stopped / cut off half-way, the hand may be stopped above the thing | `status`; arms not down: `pick back` (withdraw the hand) → `down`; `start` also clears an unfinished grasp. Hand stopped in front of the switch: `front` → `down`; hand gripping the door handle: **at once** `door crel` → `down`. Then handle it as `failed` and **start a new sub-agent** (do not wake the one that was cut off and carry on — a woken-up agent could not say clearly what its state was around the disconnection) |

**Run ledger** (created at the start of work; add one line on arriving at each place, on handing out each job and on receiving each result; if the context is compacted or the session is changed, read it and carry on):

```
# <month day> run <name>
Start <time> | battery <n> % | here <place> <n> % | SNAP ok, head and both wrists live | REC ok (a recording is running) | site gap 0.06 | bin registered
| time | where | seen / job handed out | who did it | result | why / what is left |
…
| 00:31 | table edge by the door | three pictures: the right-hand side of seat 1 looks short of water; a lying bottle by seat 3; the pen holder with a pen beside it … | - | - | all need a close look |
| 00:34 | beside seat 1 | close look: no standing water → references/jobs/water.md, seat 1 | sub-agent | done: the bottle stands on the right-hand side, about 12 cm from the table edge (I looked at one more picture) | - |
```

When the context is nearly full: finish the job in hand, write the ledger properly, then carry on; the ledger is the only memory.

## 7. Ending and finishing work

- The confirmation lap has been done and no job was found (skipped ones and out-of-reach ones do not count) → finish work, or go and turn off the light and close the door as the prompt says.
- Finishing work (default): both hands empty → `go <the stand-by place you marked>` → `park` → `site`. Whether to wait for the operator follows the prompt.
- Report (result first): how many jobs were done (what each was), which ones were not done — **write clearly for each the reason and how to change it later**, what was made a mess of and how, what is left for him (things on the floor). Use his way of saying directions (left- / right-hand side of seat N).
- **Then write back what was learned in this run (this step cannot be skipped, the next run depends on it)**:
  1. Where the way of doing it has changed, or the small skill is wrong: **change the steps of that small skill directly** (not by adding a paragraph of "lessons" on top); what applies to all jobs goes into `references/base_rules.md`; changes to the flow go into this page. Keep a copy of the old version before changing (add the date to the file name).
  2. Write the course of events and the reasons into the run ledger (what happened, numbers, reasons, what I did wrong); old statements that have been overturned are **deleted or changed** in the pages they are in.
  3. `README.md`.
  4. Write the statistics at the end of the ledger (how many handed out, how many done, the numbers of `stats`).
  5. For every change used in this run, go back to the run ledger and fill in "actual" next to the prediction written there before the change (what was changed, which step of which job was expected to become what). For a new problem first see whether it can be put under an existing cause.

## 8. Stopping and abnormal situations

- To make the robot stop at once: "emergency stop" in section 2 of `references/base_rules.md` (`bash scripts/mr.sh stop`, one command to the controller on port 7777), then stop the sub-agent. Afterwards `status` to see the current state clearly, record it in the ledger; to continue: check the position as in "position lost" below (only if it has not moved and the picture shows it is at a place you marked, `here <that place name>`) → `start`.
- The operator is present and says "stop": send `bash scripts/mr.sh stop` (or ask him to press the hardware emergency stop), the rest as above, and wait for him to speak.
- **A command reports `not engaged`, `FAULTS []`**: the controller let go of the enable by itself (section 2 of `references/base_rules.md`). `status` → `start` → `down`, and carry on. If it happens with the hands raised, `start` refuses: ask the operator to put the arms down.
- **A command reports `RECORDING NOT RUNNING`**: nothing was sent; `bash scripts/mr.sh rec-start <name>` (or `rec-status` to see whether the service answers: `dashboard not reachable` = the service is down), then hand the job out again.
- Position lost: **look at pictures first** — `view 0.25 0`, `view 0.3 ±1.3`, against `peek/map.jpg` to see clearly where you are → only when the picture confirms you are standing at a place you marked, send `here <that place name>`; not at such a place: `here` without a name to get the best guess → `here X Y heading`, try two or three headings, and send the one with the highest match once more. **Accept only 90 % or more**, and it must match the picture. **After `go` reports `LIDAR FIX REFUSED` / `GO FAILED`, do not follow it casually with `here <target place name>`** (sending `here` at a place you have not reached forces the map into the wrong place). The manager's motion commands must not be strung together with `;`: if the first one fails the following ones still run.
- Motor above about 75 °C: finish this job, put the arms down and rest for a few minutes. `status` does not print temperatures: the manager uses the read-only `preflight` to see `TEMPS max` (`TEMPS unavailable` = the temperature reader did not answer: treat the temperature as unknown and stop gripping for long) (look every 8 minutes while a sub-agent is gripping something for a long time).
- **Starting over after a `stop` interrupted the run: after `start`, send one `down` first** — when the hands are stopped in the carry pose, `start` props them up in that pose and still reports `arms down`.
- **Web pages**: the session does not open web pages for the operator.
- **Battery: "don't have battery anxiety, do the job properly to the end, don't be afraid of running out of power" "if it runs out it can stay outside". Do not cut steps of the flow because of the battery: the finishing of the whole run (light off → close the door) must be done, and it is acceptable for the robot to stop outside the door with no battery at the end.** What you have to do is plan the time: it drops roughly 12–17 % per hour (below 10 % it drops faster), "light off → close the door" takes about 20 minutes; jobs that cost battery and are uncertain (the remote) must not be left to the very end, and do not give the sub-agent a tight time limit (a remote released too early because of a time limit fell on the floor). The motor-fault rule is unchanged.

## 9. Adding a new job

Follow `references/job_template.md`: first try it through on its own (the manager does it itself, succeed at least 1 time) → write the small skill → add a row to the table in section 4 of this page → add one sentence to `README.md`.
