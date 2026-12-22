# Small skill template (follow this when making a new meeting-room job)

English | [中文](job_template.zh.md)

Rules: one job, one file `references/jobs/<job name>.md` (the manager pairs it with a `references/briefs/<job name>.md` when handing the job out); before writing it, do the job on the robot as one of this skill's jobs, and do not write steps that have not worked; write only what is specific to this job, point to `references/base_rules.md` for the general parts and to `references/side_grasp.md` for picking up bottles; keep the page to about 60 lines — the sub-agent reads it from the top every time.

Check against these questions while writing:
- Could an agent that has never seen this robot finish the job reading only the base rules + this page?
- For every step, is the command, what the result line looks like on success and what it looks like on failure written down? (Copy the text actually printed on the real robot; do not write from memory)
- If you are holding something and cannot carry on, where does the thing go?
- Which judgements does the main session give in the brief, and which does the person doing the job make from the picture?
- When trying it on its own (one session doing it itself, no sub-agent), is this page enough?

```markdown
---
name: <job name>
（The jobs in this package are not made into separate skills: write the title on the first line of the body and follow this template below.）
---

# R1-D: <name of the job>

**Read first:** `references/base_rules.md` (add `references/side_grasp.md` if a bottle is to be picked up)

Real-robot status: done <how many> times on <date>; failed <how many> times, reason <…>.

## What the operator said (do as he says)
<His exact words about this job; the one or two most important>

## Fixed numbers (sizes of things, the robot's ranges)
<What can be carried over; where people-placed things are is not written here>

## What the brief should contain
<Where the thing is, which hand to use, the goal, what the main session has already judged, the robot's current state>

## Before starting (hand back without doing anything if not satisfied)
<What status must show; what must be confirmed in the picture>

## Steps
1. <command> —— <what it does by itself>; result line on success: `…`
2. …
Finally: the `view` for confirmation, keep a copy of the confirmation picture, `down`, hand back.

## What counts as success
<What the result line + the confirmation picture must show; within what difference it counts as in place>

## Failures specific to this job
| Seen | What to do |
|---|---|
| `<the actual FAILED text>` | <what to change and try again / how to put down the thing in the hand / what to write when handing back> |
```

After writing: add a row to the job-identification table in section 4 of `references/patrol.md` and a row to the task table in `README.md`.

**How to change a small skill after each real-robot run** (the operator's requirement: experience has to be really useful): if the way of doing things changed, **change the "Steps" directly**; do not pile a paragraph of "lessons, this paragraph takes precedence" on top and leave the reader to judge which sentence is void; delete old wording that has been disproved (keep a copy of the page as it was before changing). Keep the numbers on the page in three kinds (base rules, section 1, item 5): the venue's and the robot's, and the sizes of things, can be written as fixed numbers; **where people-placed things are, where to stand and where the hand lands are not given as numbers** — write "decide from the picture" and how to look. Put "what the operator said" at the top of the page (his exact words about this job). Prefix command lines with `MR_WHO=<job name>`.
