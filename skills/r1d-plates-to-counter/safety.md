# r1d-plates-to-counter safety

English | [中文](safety.zh.md)

Read the repository-level [Safety](../../README.md#safety) section of the repository README first. This document lists only what is specific to this skill. All numbers come from measurements on one R1-D in November 2026 or from values given by the operator.

## 1. Before powering up

- **A person on site with the hardware emergency stop at hand.** The dashboard stop button is a software stop and does not replace the hardware e-stop. This skill assumes an operator watching the whole time; several safeguards (for example the rear-space check when backing off) were removed on that basis. Do not run it unattended.
- **Unplug the charging cable.** On 2026-11-12 the motors lost torque once while charging (cause not proven). If the motors suddenly have no torque during a run, check the cable first and stop sending motion.
- **Clear aisle**: the robot backs off about 0.40 m into the aisle between the pick table and the counter and turns 180° in place; `side` and sidesteps also drive along the aisle. The rear is not checked; a person watches it.
- **Clear space above the counter**: when the waist turns at the counter the plate sweeps along an arc; nothing tall (water purifier, toaster, dish rack, wall) may be on it.
- Do not raise the arms from the hanging pose with the base front less than 30 cm from the table edge (at 23 cm the hands would come up under the table top; the guard refused). `start` backs off first.

## 2. During a run

- **No motion without a recording.** Every moving verb checks the recording state first and refuses otherwise. The recording is also the basis for reviewing what happened.
- **Exactly one controller.** Two controllers writing `rt/lowcmd` fight each other. `ctl` and `start_controller.sh` both check for a running process.
- **If the `rt/lowcmd` stream stops, raised arms fall.** Do not kill the controller, drop the network or reboot the NX with the arms raised; to stop, `park` first (arms lowered, then released).
- **What the stop button does**: both arms simply hang with motors unpowered; no retreat, no backing off, no gripper motion. **With a plate in the hands, the plate drops.** Afterwards the controller is released; restart from `start`.
- **The stop button finds scripts by process name.** The dashboard (`r1d-pov`, not part of this package) kills processes named `sidepick.py`, `run2.py`, `kitchen.py`, `d4step.py`; that is why the package runs its modules through the same-named launchers in `src/r1d_plates/bin/`. Do not switch them to `python -m …`. The recovery script the dashboard runs after a stop is still `~/r1ctl/stop_recover.py` on the robot unless `POV_STOP_RECOVER` is set on the `r1d-pov` side to the packaged `bin/stop_recover.py`. The stop button has not been tried with the packaged layout yet; test it once with empty hands before the first run.
- Run robot actions in the background and poll at short intervals so the operator's "stop" gets through immediately.
- With a plate in the hands never `park` or `release`; if stuck, put the plate back on the table or counter first, then retract.
- After a failed base-moving command do not resend it as is; run `status` to find out where the robot is and which way it faces.
- The heading reading drifts and jumps (about 0.016 rad/min at rest, a 0.87 rad jump while the arms moved): never dead-reckon the table position from heading; after turning, re-measure the counter edge with the camera and do not drive forward without it. This rule was added after a failed turn on 2026-11-14, when the program drove 43 cm toward the pick table by odometry.
- Turning in place too close to the table spins the wheels (spun at 29 cm, fine at 54 cm); back off to the middle of the aisle before turning.

## 3. Temperature and battery

- **Motor limit 80 °C** (given by the operator). `preflight` stops at a maximum temperature ≥ 75 °C.
- After 40 minutes of continuous work the right shoulder went from 58 °C to 68–70 °C, which is normal. On 2026-11-13, waiting 1 h 40 min with the empty arms raised took it to 77 °C: **if the arms are raised and you are only waiting for more than a few minutes, `park`**.
- The 64-minute 3/3 take used the battery from 34% to 14%. If there is not enough charge for three trips, charge first, then unplug and start.

## 4. Collisions and contact

- Every arm, lift and base motion goes through `guard.py`: hands and forearms along the whole path stay outside the table footprint or above the top; the base front stays at least 3 cm from the table edge (including about 1.5 cm of coasting).
- During an arm motion, a tracking error > 0.07 rad on any joint holds at once (contact stop). The controller has its own 0.35 rad tracking freeze.
- `nudge` ≤ 20 mm per call, `shift` ≤ 0.06 m per call, `leg` ≤ 0.12 m per call; keep the waist within ±0.55 rad (mechanical stops measured at +0.596 / −0.620); head pitch −0.10 … 0.578 rad.
- Backing off **does not check the rear**; it only prints `REAR NOT CHECKED`. This was the operator's decision (someone is always next to the robot); for any unattended use the rear check must be restored.
- Standing very close to the counter (about 4 cm), do not retract the arms or `abort` without backing off first: in the initial pose the right hand would reach where the appliances on the counter stand (inferred from the image, not tried).

## 5. Data and credentials

- NX address, user, password and MAC live only in `.env` (never committed). The scripts identify the robot by MAC, not by SSH host key (Unitree images share host keys).
- Recordings show the site; get permission before publishing them.
