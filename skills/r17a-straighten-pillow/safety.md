# Safety

English | [中文](safety.zh.md)

Use a clear workspace with an operator able to reach the hardware stop. Confirm that the controller has valid calibration and enforces motion limits.

Keep both arm paths and the bed edge clear. Use the current bed and pillow geometry to plan paired motions and confirm mattress support before release.

For unexpected motion or contact, use the hardware stop. Use `./r17a stop` to request a controller stop. After an interruption, inspect the current pose and any object held before recovery.
