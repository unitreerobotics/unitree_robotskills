# Connect the robot

The skills use one local Unix socket for the site's R17A controller. Start the service from any one skill directory. It can serve all the skills. Only the operator should configure and start the site driver.

```sh
mkdir -m 700 ./robot-run
export R17A_CONTROLLER_SOCKET="$PWD/robot-run/r17a.sock"
python3 -m src.server --socket "$R17A_CONTROLLER_SOCKET" --driver site_r17a:create_driver
```

Replace `site_r17a:create_driver` with the import path of the site driver factory. The driver provides the calibrated robot interfaces below.

| Driver method | Contract |
| --- | --- |
| `ready() -> bool` | Return `True` only with valid calibration, control ownership, healthy feedback and an enabled hardware stop. |
| `observe() -> (snapshot, evidence)` | Return a coherent, current snapshot of joint, base and camera state and a dictionary with readable absolute `images` paths. Include the relevant gripper openings and fault state. |
| `project(snapshot, camera, pixel)` | Return `[x,y,z]` in metres in `base_link` for the specified frame and pixel, or `None` for unavailable depth. |
| `preview(snapshot, motion) -> (plan, details)` | Validate requested primitives against installed capabilities, reference frames, limits, scene clearance, IK and collision checking. Return an opaque plan and useful details for the agent, or `(None, details)` on refusal. Preview is read-only. |
| `execute(snapshot, plan) -> dict` | Atomically verify the current state still matches the plan's preconditions, then execute one primitive. Return `executed`, `blocked`, `stopped`, or `unknown` and any measured outcome. Enforce limits and a hardware watchdog. |
| `stop()` | Use a thread-safe, latched cancellation independent of the motion call. The latch must also prevent a concurrent or late start. |

The camera keys are `head`, `left_wrist` and `right_wrist`. Primitive names are `eef`, `gripper`, `lift`, `base_delta` and `navigate`. Gripper targets are per jaw in metres. A curtain pull sets `hold_gripper` on the base displacement request. The controller must refuse if it cannot safely monitor or maintain that grasp while moving. For navigation, supply a calibrated station pose for each named station used by the selected task.

The transport uses UTF-8 newline-delimited JSON with `protocol: "r17a-motion-v1"`. Requests carry `skill` and `operation`. Motion requests also carry `tool`, `observation_id`, and `motion`, with `preview_id` required on execution. Observation and preview IDs expire and are consumed by execution. A disconnected client must not affect the watchdog or cause automatic retries.

Physical execution requires a commissioned site driver.
