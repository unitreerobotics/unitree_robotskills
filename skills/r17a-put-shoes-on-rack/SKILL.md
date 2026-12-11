---
name: r17a-put-shoes-on-rack
description: "Pick up two shoes from the floor and place them on a rack. Use for put shoes on the rack or 鞋子上架 on Unitree R17A."
compatibility: Python 3.10+ on Linux. Physical operation requires a configured R17A controller and calibrated camera and motion interfaces.
---

# Put shoes on the rack

English | [中文](SKILL.zh.md)

Pick up two shoes from the floor and place them on a rack. The agent uses the current camera images to select targets, movements, and when to stop. The controller checks and executes each requested movement.

## Before motion

Confirm authorization for the task, clear the work area, and confirm the operator can stop the robot. Run `./r17a check` from the skill directory and require `robot_ready: true`. [Safety](safety.md)

## Operation

1. Run `./r17a observe` and inspect the relevant views. Identify the target and clearance for the next movement. Use `project` if a calibrated point is needed.
2. Choose one action and its arguments from the current evidence. Preview it using the current observation ID, then execute the accepted movement with the same arguments and its preview ID. [Task guide](references/task.md) · [Tool reference](references/tools.md)
3. Inspect a fresh observation after each movement or refusal. Adjust, continue, or stop based on the new evidence. Follow the stop procedure if motion or contact is unexpected.
4. Verify the outcome from the final observation. Both shoes rest fully on the chosen rack shelf and both grippers are empty and clear. Report unverified outcomes when the evidence is insufficient.
