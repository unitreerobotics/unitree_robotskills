# R1-7a three-cup shell game

[中文](README.zh.md) · [Skill](SKILL.md) · [Safety](safety.md)

![Three-cup shell game demo](../../assets/preview_three_cups_r17a.webp)

Hide the ball, shuffle the cups and ask the arm to point. You can correct a guess and keep playing in the same round.

In the updated game, RUA gives GPT-6.1 Terra the player's words, camera images and cup trajectories. Terra decides which cup hides the ball, what stage the game has reached and when to respond or point. Local tracking keeps each cup in view between model updates. The sidebar was edited from the recorded session log.

Other agents can [call this skill directly](SKILL.md) using their own model and arm controller.
