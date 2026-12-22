---
name: r17a-three-cups
description: Play the three-cup shell game with an R1-7a, using images, cup trajectories and conversation to judge the game phase, choose a cup, point on request and handle corrections.
---

# Three-cup shell game

[中文](SKILL.zh.md) · [Safety](safety.md)

Decide which cup hides the ball, what stage the game has reached and when to respond. Accept natural phrasing. If the player is already hiding the ball, start watching.

- Watch the cover. A hand can hide the ball before a cup does. Distinguish a hint from the player from what you saw.
- Follow the same ID through the shuffle, even when the cup changes sides. If identity breaks, observe again or ask the player.
- When asked for the answer, wait for still cups and clear hands. Check the path before calling the external arm tool to point. Wait for feedback, accept corrections and retry in the same round. Start a new round only on request.

## Calling the skill

Install the dependencies in `requirements.txt` and use `from three_cups import Camera, Game`. Create one `g = Game()` per round. Keep feeding observations during inference.

1. Stream `g.observe(t, cups, ball)` using monotonic seconds and tabletop XY in metres. Pass `None` for an unseen ball. For calibrated images use `Game(Camera(K, dist))` and `g.frame(t, bgr, table_from_camera)` with 1280×720 frames and a 4×4 camera-to-table transform, Z up.
2. Use `e = g.evidence()` to review recent trajectories and keyframes around ball disappearance. Image input includes JPEGs and original-frame `pixels`. Choose with `s = g.select(cup_id, e["epoch"])` or pass `None` to release. Discard replies superseded by new instructions.
3. For a reveal, use fresh evidence and call `g.reveal(now, s["epoch"], e["t"])` for the cup ID and current XY. Hold and recheck on rejection. Call `g.answered(s["epoch"])` after pointing. For corrections, select again from fresh observations.
