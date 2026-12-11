---
name: r17a-put-empty-bottle-in-bin
description: "Pick up an empty bottle and place it inside an open bin. Use for put an empty bottle in the bin or 空瓶入桶 on Unitree R17A."
compatibility: Python 3.10+ on Linux. Physical operation requires a configured R17A controller and calibrated camera and motion interfaces.
---

# Put an empty bottle in the bin

English | [中文](SKILL.zh.md)

Pick up an empty bottle and place it inside an open bin. The agent uses the current camera images to select targets, movements, and when to stop. The controller checks and executes each requested movement.

## Before motion

Confirm authorization for the task, clear the work area, and confirm the operator can stop the robot. Run `./r17a check` from the skill directory and require `robot_ready: true`. [Safety](safety.md)

## Operation

1. Run `./r17a observe` and inspect the relevant views. Identify the target and clearance for the next movement. Use `project` if a calibrated point is needed.
2. Choose one action and its arguments from the current evidence. Preview it using the current observation ID, then execute the accepted movement with the same arguments and its preview ID. [Task guide](references/task.md) · [Tool reference](references/tools.md)
3. Inspect a fresh observation after each movement or refusal. Adjust, continue, or stop based on the new evidence. Follow the stop procedure if motion or contact is unexpected.
4. Verify the outcome from the final observation. The target bottle is visible inside the bin or its entry was directly observed, and the right gripper is empty. Report unverified outcomes when the evidence is insufficient.
