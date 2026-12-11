# Robot tools

Run commands from the skill directory. Before requesting motion, require `robot_ready: true` from `check`. Run `observe` to obtain an observation ID and camera file paths. Inspect the relevant images before choosing an action and its arguments.

```sh
./r17a check
./r17a observe
./r17a project --observation "$observation_id" --camera "$camera" --pixel "$u" "$v"
./r17a preview "$action" --observation "$observation_id" --args "$args_json"
./r17a execute "$action" --observation "$observation_id" --preview "$preview_id" --args "$args_json"
./r17a observe
```

Use `project` when a calibrated 3D point is needed. It returns a point in `base_link` if depth is available for the specified observation, camera and pixel. Choose the tool centre point, orientation and clearance from the current scene. Pose coordinates use `base_link` (x forward, y left, z up), metres for position and radians for roll, pitch and yaw.

| Action | Arguments |
| --- | --- |
| `approach`, `position`, `withdraw` | `{"targets":{"left":{"xyz_m":[x,y,z],"rpy_rad":[roll,pitch,yaw]},"right":{"xyz_m":[x,y,z],"rpy_rad":[roll,pitch,yaw]}}}`. Replace each placeholder with a number from the motion target. |
| `grasp`, `open-gripper` | `{}` applies to both grippers. Pass `{"hand":"left"}` or `{"hand":"right"}` to select one. |
| `release` | `{}` opens both grippers together. |
| `lift`, `set-lift` | `{"height_m": HEIGHT}`. Supply a numeric height in metres. |
| `base-adjust` | `{"forward_m": DX, "left_m": DY}`. Supply numeric displacements in metres. |
| `carry` | `{}`. Move to the configured destination station. |

Execute only an accepted preview, with the same observation, action and arguments. The preview ID is single-use. A fresh observation invalidates an earlier preview. If a command returns an unknown outcome, observe the robot before choosing another action. `./r17a stop` requests a latched stop. Keep the physical stop available.

For offline use, pass `--fixture /absolute/path` before the command. The fixture provides recorded images and simulated receipts. Use it to check command handling. It does not provide calibrated depth or verify physical outcomes.
