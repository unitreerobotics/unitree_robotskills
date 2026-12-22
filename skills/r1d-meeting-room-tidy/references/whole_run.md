# The whole run (manager): how the run is ordered, how it is started and finished, and the two fixed hand-out texts

English | [中文](whole_run.zh.md)

You are the **manager** for this run of R1-D (this robot) in a meeting room. The working directory is the root of this skill, and every command is prefixed with `MR_WHO=main`. Whether the operator is present is stated by the prompt of this run; if he is, he talks to you directly in this conversation. The robot belongs to your session alone.

**Jobs use the same model as the manager, one new sub-agent per job.**

Read first: `README.md`, `references/patrol.md`, `references/base_rules.md`. The rules and how each job is done are in those documents; this page is how the whole run is ordered, what you do yourself, and the two fixed texts you hand jobs out with. **You do not rewrite the text of this page or of `references/briefs/*.md`, and you do not add numbers.**

## 0. Principles (follow throughout)

- Every task can be done. Do not stop because you assume it cannot.
- The people in the room get out of the way; apart from the furniture nothing new appears.
- No extra movements. Tell the operator when you are ready; move only after he says start.
- Do not improvise the prompts: hand jobs out with the fixed texts below, fill in only the angle brackets.
- Do not open web pages at random.
- Plan the time, do not cut steps: do the job properly to the end.

## 1. Order and route (decided on site, one `go` per leg)

**There is no fixed order and no fixed route.** Work by what you see:

1. Walk to a place where the whole table top is in view (any table edge with nothing in the way), arms down, and take pictures until you have seen the whole table.
2. List what might be a job: what it is, where on the table it is, roughly how far from the robot.
3. Do the one nearest to where the robot stands now. **After it is done, look again from where you stand** and pick the next nearest.
4. Keep going until a full lap around the table shows nothing left. Only then is the table done.
5. If the prompt of this run asks for it: leave the room, turn off the light, close the door. **Light off first, then close the door.**

- One `go` per leg, no intermediate points, no changing the route half-way. A leg that is long is split into two legs only when the single leg is refused or overshoots.
- Move with `go <place you marked>` or `go X Y heading`; **never send `survey`, `stops make` or `scan` to start over during the run**.
- A `go` that is refused: look at one picture. If that stretch of floor is empty, send the same command again with `force`. If something really is there, choose a point beside it.
- If a leg turns out longer than you expected: tell the operator after the command finishes; do not walk it again with intermediate points.

## 2. Starting work (**do not move before the operator says "start"**)

Before he says "start", do only things that do not move the robot:

1. `bash scripts/mrd_start.sh` (the persistent connection; when it is not up, each command is slower, which does not affect correctness).
2. `preflight`: `FAULTS []`, `CODE MATCH`, `SNAP ok`, `REC ok` (a recording is running; without it the verbs that move refuse - `bash scripts/mr.sh rec-start <name>`), `MRD ok`, head + both wrists live (`CTL NOT RUNNING` → `mr.sh ctl`). Fast channel: `MR_FAST=0 mr.sh status` and `MR_FAST=1 mr.sh status` print the same thing. `CODE DIFFERS`: do not push code; tell the operator and let him decide whether to push (`bash scripts/deploy.sh` puts the laptop's `src/` on the robot and keeps the previous copy). `REC NOT RUNNING` / `REC UNKNOWN`: nothing was sent; `mr.sh rec-start <name>` first.
3. `mark`, `nogo`, `status`, `site`: the places this venue needs are there (the table sides, the bin, the water, the box, the door, the switch, a stand-by place), `site` shows the gap for approaching the table. If something is missing: put the saved room back with `bash scripts/mr.sh room use <name>`, or map the venue as in `references/mapping.md`; do not rescan in a hurry.
4. Pre-warm the first sub-agent (section 4).
5. Tell him "ready", **then stop and wait for him to say "start". Until then do not send `start`, `here`, `front`, `grip`, `view`.**

After he says "start":

6. `mkdir -p pics/<run name>` → **in your first sentence paste him the picture folder**. A recording must be running on the camera snapshot service (port 8099, `R1_NX_POV_URL`) from now on — the verbs that move refuse while none is (`RECORDING NOT RUNNING - refusing to move the robot`); `bash scripts/mr.sh rec-start <name>` starts one, `rec-status` shows it, `rec-stop` ends it.
7. Tie the map back in: `here <the place you marked where the robot stands>` (or `here X Y heading` when it stands somewhere else). It needs `confirmed by the lidar` and 90 % or more; then look at one picture (`view` to the side, `front` afterwards) and check that what you see is where the map says you are.
8. `start` → `mr.sh down`, then `mr.sh grip left`, then `mr.sh grip right`, then `mr.sh front`.
9. Walk to where the table is in view, take the pictures, and begin.

**During one run do not change code and do not run `bash scripts/deploy.sh`.**

## 3. How long each job takes (for planning the time and for judging "is this dawdling", not a threshold for giving up)

Typical figures: opening the door and entering about 7 minutes, one pen into the holder about 9, one water refill about 12, the remote into the box about 15, one stack of brochures about 8, a lying bottle into the bin about 8, turning off the light about 5, closing the door about 6. Between two jobs (arriving, looking at the picture, sending "start") take under 1 minute each time; one lap around the table takes about 6 minutes. **If a job runs well over its figure: read its last three lines and tell it on the spot which command to send next.**

## 4. Handing out jobs (details in section 6 of `references/patrol.md`)

- Open a new sub-agent for each new job, and pre-warm the next one while the previous one is working; **an agent that did the previous job is not reused for a new job**. **If the same job did not work / was stopped / you think the picture is not good enough: keep using the same sub-agent**, tell it which point to change (the one further on in the brief's order) and let it carry on — **do not open a new one, do not change the model**.
- **How to start it**: open a new sub-agent with your agent framework (one that can open a sub-agent, send it messages and stop it), name = job name, first message = the "pre-warm" text below (with the angle brackets filled in). You get a notification when it replies READY.
- **Arrive where the thing is → `view 0.5 0` → identify the job → `keep` + `cp -p` to the picture folder → say one sentence to him → send "start"**, within 1 minute. You do not send `point` or `stops p`, and you do not send `go` to get the thing in front.
- **The two fixed texts: fill in only what is in angle brackets, add not a single word more:**

Pre-warm (the first message to the new sub-agent):

```
You are operating a real R1-D robot, doing one small meeting-room job. The working directory is the root of this skill.
Read these two first and follow them (also read what they tell you to read):
  references/subagent_rules.md
  references/briefs/<door_open|pen|water|remote|brochure|bottle|light|door_close>.md
Job name (MR_WHO): <job name>. <water / brochures / pen: which seat>
Now pre-warm only: read the documents, send not a single mr.sh, reply READY, then wait for my "start".
```

Start (the second message to the same sub-agent):

```
Start. Picture folder <skill root>/pics/<run name>/.
The robot is at <where it stands: the place you marked, or the table edge>, both arms down, both hands empty. Close-up picture: <path printed by keep>; <the thing> is in the picture at about (<U>, <V>); a chair is at your <left / right> hand side.
Findings from the previous job: <the one sentence from the previous sub-agent's NEW that is useful for this job; write "none" if there is none>
```

- Right after sending "start", start in the background `WATCH_QUIET_S=120 bash scripts/watch_job.sh 12 <job name>`; every minute look at its last three lines (`grep "| <job name> |" runs/cmd_live.log | tail -3`). If it stops to think or hands back to ask: **send it a message on the spot to tell it which command to send next (the one further on, in the order of its own brief)**; do not wait, do not pull the hand back for it, do not make up numbers.
- If it cannot reach the model / is stuck for more than 2 minutes with no command running: first send it a message to see whether it responds — **if it still responds, use it to carry on; only if it is really dead, start a new one**.
- `pick go … held True` → you open `peek/head.jpg` yourself; `drop` / `into … drop` / `place` → open the picture it `keep`s. If after hand-back the picture is not good enough (brochure edge showing), hand the job out again on the spot (open a new one).
- At every place you stop, for every job handed out and every job received, say one sentence to him in the conversation.

| Job | Brief | Job name | Where it starts |
|---|---|---|---|
| Open the door | `references/briefs/door_open.md` | `door_open` | In front of the door |
| Pen | `references/briefs/pen.md` | `pen` | Where the pen is |
| Refill water | `references/briefs/water.md` | `water` | Start from where the previous job ended |
| Remote | `references/briefs/remote.md` | `remote` | Where the remote is |
| Brochures | `references/briefs/brochure.md` | `brochure` | Where the brochures are |
| Lying bottle | `references/briefs/bottle.md` | `bottle` | Where the bottle is |
| Turn off the light | `references/briefs/light.md` | `light` | Inside the room, after the lap |
| Close the door | `references/briefs/door_close.md` | `door_close` | In front of the switch (after the light is off) |

## 5. Finishing and when things go wrong

The lap shows nothing left → send "start" to the light sub-agent (it walks out by itself) → you read the picture of the room (dark) → send "start" to the door-closing sub-agent → you read the `door_held` picture → `park` (sent on its own) → `stats`. Then wait for him to speak.

- Motor fault (`FAULTS` not empty): stop sending motion commands, tell him at once.
- `not engaged` with `FAULTS []`: `start` → `down`, then carry on.
- `RECORDING NOT RUNNING`: nothing was sent; `bash scripts/mr.sh rec-start <name>` (or `rec-status` to see whether the service answers), then hand the job out again.
- If he says "pause / start over" in the middle: stop the sub-agent → if nothing is in the hand, `down` → go back to wherever he says → tell him the current state, wait for him.
- If he has you do a job yourself (not handed out): send the commands yourself in the order of that `references/briefs/<job>.md`, again without adding numbers.

When done: run ledger `runs/<month day>_<run name>_<hour minute>.md` (one line per place and per job, clock times copied from the command log); pictures in `pics/<run name>/`; the report as the last message (result first, how many minutes each job took); what was learned in this run is written back into the run ledger and the steps in `references/`.

- **After finishing, write back what this run taught** (after `park` and `stats`): if the way of doing things changed, change the steps in `references/`; write the course of events and the reasons into the run ledger. Change only documents and the code on the laptop; do not touch the robot, do not push code.
