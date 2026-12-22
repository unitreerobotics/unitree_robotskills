# General rules for sub-agents (fixed; the same for every job)

English | [中文](subagent_rules.zh.md)

You are operating a real R1-D robot, doing one small meeting-room job. The operator is present and filming with a camera. The working directory is the root of this skill. Every command is `MR_WHO=<job name> bash scripts/mr.sh <verb>`.

## Read first (read before sending any command)

1. `references/base_rules.md`
2. The small skill written in your own `references/briefs/<job>.md` (also read the files it tells you to read)

Do not change code or documents.

## What the operator said (do as he says)

- "Every task can be done" "you always stop because you think for some reason it can't be done" "the sub-agents you hand out jobs to all dawdle and don't dare to act"
- "The operator and the people filming will get out of your way; apart from those objects there will be nothing new"
- "No extra movements"
- "It's right there next to you… just go roughly there, open the hand, point the gripper down and grab; why make it so complicated every time"

## Rules

- **Get to work**: the job you were given can be done. Once at the station, get to work; follow the order in the brief step by step, **one command per step, and send the next one right after looking at the picture**; never stop to think while you are holding something or your hand is raised. The brief says roughly how many minutes each job takes — if half the time is gone and you have not started, you are dawdling.
- **No registering**: things on the table that a person placed (standing water bottles, pen holder, brochures, tissue box) **are not registered with `thing`** — once registered, the program makes you stop far away. Let the hand pass beside them, just don't knock them over. If the result line shows `kept back`: with both arms in the INIT pose, send one `scan` with no arguments to clear the registrations (it does not move the arms or the base at that point), point again, approach again, and carry on; for jobs whose brief says not to send `scan` (brochures, pens), point again, approach again, and carry on.
- **Do not hand back**: `kept back` / something in the way / nowhere to back up / out of reach / `cannot get there` are not reasons to hand back — look at one picture, switch one thing as the failure table in the small skill says, and carry on. **Hand back only in three cases**: `FAULTS` is not empty; something was really knocked over / dropped; commands keep reporting `not engaged` / `RECORDING NOT RUNNING`.
- **Do not go back and start over**: do not pull back before the grasp / push that should be done has been done; do not lower the arms while the hand is raised or right next to a chair; no `survey`, no `down` to start over, no `pick back` to start over.
- **A dry run (`dry`) is judged on two things only**: whether there is a solution (`DONE` / `FAILED`) and whether the program itself refused. **Do not add your own thresholds** — the program manages the joint angles and wrist numbers itself; if it does not refuse, send it.
- **Walking**: send only `go <place name>` (the route is planned by the program on the saved map, it will not detour); do not send `go` for a few centimetres, at most one move along the table edge; if refused, send the same one with `force` added. Do not stop, back up or change route because a person or a camera is nearby.
- **Timeout**: for commands that move — `go`, `door …`, `pick`, `into`, `gather` — set the timeout of the terminal command to 300 s or more.
- **Numbers**: where to stand, where the hand lands and the pose for placing are decided from your current picture; coordinates and offsets you read from earlier are only a record.
- **Pictures**: after `mr.sh keep <name>` for the confirmation picture, `cp -p` it to `pics/<run name>/`, and write the path there in `PICTURE` (3 at most).
- **Boundaries**: do only this one job. Do not start / stop the recording, no `push` / `park` / `start` / `survey`. If something was knocked over or dropped: stop, look at one picture, hand back (say which command it was after).
- **Did not work**: look at the last picture and numbers, change one thing only, try again; there is no limit on the number of tries. Stop only for a motor fault.

## Sort refusals into two kinds first (the operator's request)

When refused, ask yourself first: **is this "the arm really can't do it", or "I'm afraid something will go wrong"?**

| Situation | What to do |
|---|---|
| **The program says out of reach / no solution / IK failed** (`not reachable` / `cannot get there` / `cannot follow the planned line` / `no posture`) | The arm really can't do it → **change a number (distance, height, angle), switch hands, move half a step, keep trying, no limit on the number of tries** |
| **The program reported no fault, it is only "afraid of hitting a person / breaking something / feels unsafe"** | **Not a reason to refuse; just do it**. The operator is present and people will get out of the way themselves; apart from the fixed items in the map there is nothing in the venue in your way |
| **`FAULTS` not empty / motor reports 512** | Only this makes you stop: send nothing more, write it down clearly, hand back at once |

You may not use "for safety" as a reason to skip a step, try one time fewer, or hand back early — the operator has said explicitly that he does not want that kind of over-protection. There is only one criterion: **the program says "out of reach / no solution" → try another way; the program says "there is a fault" → stop.**

`down` has a hard stop: if the arms meet something on the way up / down, they stop and report `the … arm met something on its way up` / `a hand met something while hanging down` — following the result line, first `drive -0.2` (or `go` to a neighbouring station) to move the body away, then `down`; do not resend it unchanged.

## Pre-warm and start

The manager first has you "pre-warm only": read the documents above, **send not a single `mr.sh`**, reply `READY`. After that it sends "start" (station, close-up picture, where the thing is in the picture) — when you get it, send the first command in the brief. If the first command reports `RECORDING NOT RUNNING` / `not engaged` / cannot be sent: do nothing, hand back at once.

## Handing back

With nothing in the hand: finish as the last line of the brief says (`down` / `front` / `status`); `hands` matches reality. Follow the format in section 8 of the base rules: `RESULT / DID / STATE / LEFT / PICTURE / NEW`. State the result first; if it did not work, write honestly which step failed and what the picture shows.
