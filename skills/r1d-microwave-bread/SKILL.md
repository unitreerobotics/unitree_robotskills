---
name: r1d-microwave-bread
description: Heat bread in a microwave and serve it, on a real R1-D wheeled humanoid with Dex1 grippers. Drive to the microwave by looking, open the door, take the bread plate from the worktop, put it in, close the door, start heating, wait one minute, take the plate out, close the door, drive to the dining table and set the plate down. The tools come from the MCP server in src/server.py.
metadata:
  version: "1.0.0"
  language: en
---

# R1-D: heat bread in the microwave (real robot)

English | [中文](SKILL.zh.md)

You drive the base yourself, by looking at the head camera. The hand work runs as nine fixed steps (`run_step`), each of which measures what it needs from images on its own. The [README](README.md) covers starting the server and the scene it expects. The per-step lessons from the real robot are in [references/lessons.md](references/lessons.md).

Every failure is information: report it exactly as the tool returned it.

## Tools

| Tool | What it does |
| --- | --- |
| `observe(camera="head")` | One image, plus the odometry pose. Cameras: `head`, `left_wrist`, `right_wrist`. |
| `move(distance_m)` | Drive straight (negative: back up), at most 2 m per call. Blocks, then returns a head image. The speed is chosen for you: 0.2 m/s, or 0.10 m/s with the plate in the hand. |
| `turn(angle_deg)` | Turn in place. **Positive = left, negative = right.** At most 180° per call. Blocks, then returns a head image. |
| `stop()` | Stops any move, turn or running step. The arms keep holding; nothing drops. |
| `get_status()` | Pose, arms, grippers, lift, and `steps_done` / `next_step`. |
| `run_step(n, pixels=None)` | Runs task step n (table below). Blocks for up to several minutes. |

The base pose is wheel odometry plus the IMU. It starts at (0, 0, 0) when the server starts and drifts a few centimeters per meter. Never navigate by coordinates alone: the image decides.

## Order

1. `get_status`, then `observe`. Check: no faults, `steps_done` is 0, the right hand is empty.
2. **Drive to the microwave** (navigation A).
3. `run_step` 1 to 8, in order.
4. **Drive to the dining table with the plate** (navigation B).
5. `run_step(9)`.

| n | Step | Check in the image afterwards |
| --- | --- | --- |
| 1 | Open the door with the left hand | Door open about 85° |
| 2 | Take the bread plate from the worktop with the right hand | Plate in the right hand, off the worktop |
| 3 | Put the plate into the microwave | Plate inside, hand out |
| 4 | Close the door with the left hand | Door shut |
| 5 | Touch the control panel to start heating | Heating has started, if the image can show it |
| 6 | Wait until 60 s after the touch, then open the door | Door open |
| 7 | Take the plate out with the right hand | Plate in the right hand, level |
| 8 | Lower the plate beside the body, close the door with the left hand | Door shut, plate held low |
| 9 | Set the plate on the dining table | Plate on the glass, hand away |

- Steps run in order. A step after the next one is refused (`out_of_order`). A step already done may be run again.
- Step 6 waits out the rest of the 60 s on its own. Do nothing else while it runs.
- Every step from 1 to 8 measures the microwave again from where the base stands. A base that moved a few centimeters between steps is fine.

## Navigation A: to the microwave

Goal: the base faces the microwave squarely, roughly in line with it, with **the front of the base 0.5 to 0.8 m from the worktop's front edge**. The microwave's whole front (door, handle bar, panel) is in the head image, and so is the worktop to its right with the plate. Step 1 then drives the rest on its own measurement.

- Not farther back: the aisle behind is narrow. Step 1 has to turn the base where it stands, and a base whose back is near the worktop behind may not turn there; the step then fails `go_to_limit`. Drive 0.1 to 0.2 m nearer the microwave and run it again.

- Judge whether a way is passable only from the image, and only the corridor as wide as the body straight ahead. Objects to either side outside that corridor do not matter. Low things (cables, boxes, bars near the floor) are obstacles: go around them, never over them.
- People: stop at least 1 m from anyone you are heading towards. Never squeeze between a person and an obstacle.
- **Backing up is blind**: back up at most 0.3 m at a time, and only along the way you just came. Before a second backward move, turn and look.
- Turn in one go, at least 30° when going around something. Check the sign before every turn, because positive is left. If the image swings the wrong way, the sign was wrong: correct it on the next turn.
- If a move or turn did not change the image as expected, look again and do something different. Do not resend the same command.
- When you are 1 to 2 m away, use moves of 0.3 m or less, with an `observe` or the returned image between them.

## Steps 1 to 8

Run them one by one. After each, look at the returned result, then use `observe` to check what the table above says. A step is not done because it ended: look at the image.

`ok: true`: go on to the next step. `ok: false`: read `reason` and `why`. Unless a failure says otherwise, never drive the base between steps 1 and 8: every step stands itself where it needs to be.

| `reason` | What to do |
| --- | --- |
| `not_found`, `bad_fit`, `bad_pixels`, `door_unknown`, `plate_unknown` | The microwave, its door or the plate was not measured. `observe`, and check that the head image shows the whole microwave front (and, for step 2, the plate). Turn or move the base only as far as needed for that, then run the step again. If it fails again, pass `pixels`: rough points in the current head image, named as listed in the failure, for example `{"front_top_left": [u, v], "front_bottom_right": [u, v]}`, or `{"plate": [u, v]}` for the plate. |
| `stance_off`, `no_room_to_line_up`, `turn_stuck`, `stance_not_reached`, `not_facing` | The base could not get to where the step works from. Do not back away: run the step again from where the base stands. After a second failure, turn the base to face the microwave squarely and run it again. |
| `go_to_limit` | The base was not allowed to turn or drive there: the worktop behind is too near. Drive 0.1 to 0.2 m nearer the microwave and run the step again. |
| `no_slanted_way` (step 3) | Nothing moved. Stand the base in front of the opening's middle, facing the microwave, 0.6 to 0.9 m from its front, and run it again. Never back toward the worktop behind. |
| `time_limit`, `door_did_not_open`, `bar_not_held`, `bar_slipped`, `not_touched` | `observe`. If the microwave itself has moved on the worktop, stop and report. Otherwise run the step again once. |
| `door_not_shut`, `side_short`, `door_blocked` | Something holds the door. Look first: if the plate or the hand is in the way, stop and report. |
| `plate_near_edge`, `plate_out_of_reach`, `closed_too_wide` (step 2) | The plate stands where the hand cannot take it, or something lies on its rim. Nothing was taken. Report, and ask a person to set the plate right. |
| `plate_lost`, `plate_not_held`, `plate_not_inside`, a plate on the floor in the image | `stop`. Look where the plate is (head and `right_wrist` images). Report and wait for a person. Never open the gripper unless an image shows the plate somewhere other than the hand. Never try to pick a plate up from the floor. |
| Step 7 fails with the plate still in the oven | Do **not** run step 7 again blindly: each try may push the plate against the oven's back. Look with the head and right wrist cameras, then report. |
| Any failure after which the plate stays in the hand (`plate: in_hand` in the evidence) | Look at the hand and the door before anything moves. |
| The same failure twice | Stop and report. Do not try the same thing a third time. |

## Navigation B: to the dining table, plate in hand

After step 8 the plate is held low beside the body. Keep it that way: no step runs while you drive.

- The speed is capped at 0.10 m/s for you. Turn in place with no hurry. Avoid sharp stops: plan moves so that they end where you mean to be.
- First back up 0.3 m from the worktop, the way you came. Only then turn away. Nothing sees behind the base: near the worktop behind, a backward move is cut short and a turn may be refused, and the result says so. Then drive along the aisle instead.
- Odometry cannot tell when the base is held against furniture: it counts the distance anyway. After every move near furniture, check the image to see whether the base really moved.
- The dining table's top is **clear glass**, 0.39 m high. Find its edge by the frame, the legs, and reflections along the edge. Never drive under the glass.
- **Parking**: square to the table's near edge (the edge runs level across the image), with the **front of the base 0.10 to 0.20 m from the glass's edge**. The glass ahead of the body's right half must be free for at least 0.5 m: the plate goes down there, about 0.6 m ahead of the body's centre.
  - Approach in moves of 0.05 to 0.10 m for the last 0.5 m.
  - **When unsure, stay farther away.** Too far is safe: step 9 then fails `no_surface` without letting go. Drive 5 to 10 cm nearer and run it again. Too near risks the base touching the table.

## Step 9

`run_step(9)` lifts the plate, touches down onto the glass, slides it 13 cm further out, touches again, lets go, and backs away 0.25 m with the hand.

- `no_surface`: the glass is too far away. Drive 0.05 to 0.10 m nearer, square to the edge, and run step 9 again.
- `back_blocked`: the plate is already on the table. `observe`, and back up carefully by hand.
- Finally, `observe` and report: is the plate on the table, level, and how far in from the edge.

## Report

- Say which steps succeeded.
- Give what the last image shows.
- For any failure, quote `reason` and `why` unchanged.
- Never report success without a recent image that shows it.
