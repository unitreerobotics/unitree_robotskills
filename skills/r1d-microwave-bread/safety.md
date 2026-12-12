# r1d-microwave-bread safety

English | [中文](safety.zh.md)

This is the safety boundary specific to this skill. The requirements shared by every skill are in the [Safety](../../README.md#safety) section of the repository README.

- `stop()` stops any move, turn or step; the arms keep holding. The robot's own emergency stop is the real safety.
- **Do not kill the server while a hand is out or holding the plate.** The arms are held by this process's command stream. What they do without it depends on the robot's firmware, so assume they drop.
- The base refuses to drive while a hand is out, and drives at 0.10 m/s with the plate in the hand. Nothing but the agent's eyes sees obstacles: there is no lidar.
- Backing up is blind: there is no camera behind.
