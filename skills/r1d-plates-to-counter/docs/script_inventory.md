# Script inventory: what ran on 2026-11-14 → where it is in this package

English | [中文](script_inventory.zh.md)

Source of truth for "what ran": byte copies in the 2026-11-14 snapshot (`$R1D_ORIG_SRC`; not part of the published
package). The successful run is recording `v1_1114_1658` (2026-11-14 16:58–18:03, 64 min, blue / pink / purple 3/3).

**Validated on the robot** means: this code (the original file) ran in that recording or the same day's chain.
The package is the original code moved into one Python package with paths and site numbers pulled into `paths.py` / `config/`; offline tests show it sends the same commands as the original (see the end of this page).

## Robot side (NX): task code

| Old file (2026-11-14, `~/r1ctl/` on the NX) | New module | What it does | Original validated on robot | Notes on the move |
|---|---|---|---|---|
| `run2.py` | `src/r1d_plates/stages.py` (launcher `bin/run2.py`) | `dock` (polar dock + sidestep, loads the grasp session), `grasp` (close → lift → pull 9 cm → carry plan), `carry` (lift, back off, 90° + 90° checked turn, square up on the counter edge, first leg), `leg`, `ret`, `carry2` | yes: `dock`, `grasp`, `carry` (incl. the first `SQUARE` correction), `ret` (all three plates); `leg` belongs to that chain (use in that take not individually confirmed) | Removed (never called by r1.sh, grep-checked): `ref`, `where`, `toinsert`, `learn`, `note`, `save_square()` (no caller), `SIDE_TOL` ("unused"); `side` and `turn`, added after 11-14 and not used in `v1_1114_1658`, are removed as well. Site / robot numbers from config (same values). Child processes now `bin/sidepick.py` / `bin/kitchen.py` (same names, so the stop button still kills them). |
| `sidepick.py` | `src/r1d_plates/grasp.py` (launcher `bin/sidepick.py`) | grasp session: `look`, `go` (next checkpoint: ready / above / pre / insert / close / lift), `nudge`, `abort`, `status`; helpers `measure`, `hold_init`, `shift_q`, `snaps` used by stages / counter / startpark | yes: `look`, `go`, `nudge`, `abort` | Removed (not reached from r1.sh): `dock` (sidepick's own; the chain uses `stages dock`), `probe`, `scene`, `load`, `carry`, `approach`, `put`, `travel_h()`, `--x / --y / --tol`. Gripper readings and plate sizes from config (same values). |
| `kitchen.py` | `src/r1d_plates/counter.py` (launcher `bin/kitchen.py`) | `plan` (carry plan: sweep radius, back-off, lifts; called by `stages grasp`), `place` (descend until contact, open, hands out level, plan's retreat or fallback, back 15 cm, INIT), `shift`, `waist`, `status`; `--dry --offline` | yes: `plan`, `place` (incl. the fallback retreat), `shift`, `waist` | Removed (not reached): `survey`, `carry`, `back`, `turn180()`, `fix_heading()`, `wrap()`, `Act.turn()`, constants only they used. `plan` still computes the (unused) basket target, unchanged. |
| `guard.py` | `src/r1d_plates/guard.py` | table-collision guard + contact watchdog in front of every arm / lift / base command; `desk.json` model | yes (every motion) | `K_REAL`, `K_ODO` from `config/robot` (1.00, 1.00). Paths from `paths.py`. Logic untouched. |
| `nik.py` + hexashell `isaac/r1_grasp.py`, `isaac/r1_check.py` (FK parts) | `src/r1d_plates/kinematics.py` | URDF FK (`UrdfFK`, conservative wrist-pitch clamp), natural-posture IK (`solve`, `grasp`, `bounds`, `tcp`) | yes | Only the FK pieces nik used are copied (`UrdfFK`, `rpy_to_R`, `axis_angle`, `ARM`, `LIFT`, `PAD_X`, `arm_pose`), exposed as `kinematics.G` as before; no Isaac dependency. URDF: `$R1D_URDF` as before, else the packaged official `models/r1d.urdf` (sha256 39ad1a20…809c). `WP_LIM` (0.72) from config. |
| `r1c.py` | `src/r1d_plates/client.py` | JSON-line TCP client of the controller (`move`, `turn` with stall check, `drive`, `lift`, …) | yes | Added: port from `$R1CTL_PORT` (the controller already reads it), default 7777 as before. |
| `d4step.py` + `d4run.py` | `src/r1d_plates/startpark.py` (launcher `bin/d4step.py`) | `engage` (from the hanging pose, head test, waist 0), `back`, `init`, `park`, `state`; the operator-stop watch of d4run.py (`install_stop_watch`) | yes: `engage`, `back`, `init`, `park` (r1.sh `start` / `park`) | Removed (not reached from r1.sh): `note`, `rear`, `desk`, `wide`, `turn`, `edge`, `grip`, `shift`, `approach`, `retract`, `carry`, `fwd`, `uturn`; `head`, added after 11-14 and never run on the robot, is removed as well. `bin/d4step.py` = `python d4run.py d4step.py …` (stop watch from process start). |
| `edge_cam.py` (`~/r1_survey/`) | `src/r1d_plates/edge_cam.py` | counter edge + slope from the head image (used by `carry` square-up) | yes | Imports the packaged `perception/see.py` instead of `~/r1see/see.py` (same file). Unused line kept, marked. |
| `ev.py` (`~/r1d_pov/`, the dashboard's copy) | `src/r1d_plates/events.py` | posts timeline events / subtitles to the dashboard | yes | Same code; docstring / self-test text only. |
| `stop_recover.py` | `src/r1d_plates/recover.py` (launcher `bin/stop_recover.py`) | what the dashboard stop button runs after a stop: release (arms hang, torque off) | yes (stop button, 11-14) | The dashboard starts `$POV_STOP_RECOVER` (default `~/r1ctl/stop_recover.py`); point it at `bin/stop_recover.py` to use the packaged copy. |
| `restore.py` | — (not shipped) | put the robot back into a saved pose before a demo take | not part of the chain | Not called by r1.sh or the dashboard. |
| `poses.json` | `config/poses.json` | taught INIT arm posture (operator, 2026-11-11) | yes | Byte-identical. Read from config instead of `~/r1ctl`. |
| `side_blue.json` | `config/plans/side_blue.json` | the one grasp plan used for every plate | yes | Byte-identical. |
| `handcal.json`, `skill.json`, `run2_ref.json`, `desk.json`, `*_state.json`, `runlog.jsonl` | — (runtime files in `$R1CTL_HOME`, default `~/r1ctl`) | per-hand calibration (only the removed `sidepick load` read it), learned nudges, dog-leg reference, table model, session state, stage log | — | `r1.sh start` resets / sets aside the state files exactly as before. |

## Robot side: controller and perception

| Old file | New module | What it does | Original validated on robot | Notes |
|---|---|---|---|---|
| `controller/r1ctl_ff.py` (`~/r1ctl/ff/`) | `src/r1d_plates/controller/r1ctl_ff.py` | 200 Hz daemon owning rt/lowcmd + rt/cmd_vel; TCP 127.0.0.1:7777 | yes, with default settings (no `R1CTL_*` variables) | **The copy in `_src_1114` was modified on 2026-11-20, after the success** (gripper speed cap 4.0 → 1000, meeting-room task). The package ships the 2026-11-14 value **4.0** (= the robot's backup `r1ctl_ff.py.bak_1120`, diff = that one line). Added: comments; URDF fallback to the packaged `models/r1d.urdf` only when `$R1D_URDF` is unset and `~/r1d_v1/assets/r1d.urdf` is missing. Standalone: imports only numpy + unitree_sdk2py. |
| `controller/armff.py` | `src/r1d_plates/controller/armff.py` | gravity feed-forward model, imported only with `R1CTL_FF > 0` | not used on 11-14 (`R1CTL_FF` unset) | Model path now `../models/` (same files). |
| `controller/common.py`, `kin.py` | — (not shipped) | measurement tools of the ff/ folder | — | Not imported by `r1ctl_ff.py`. |
| `controller/r1ctl_base.py`, `r1ctl_ff.diff`, `README.md` | — (not shipped) | older controller, the ff patch, measurement plan | — | Reference only. |
| `controller/models/r1d.urdf`, `r1d_calibrated.urdf` | `src/r1d_plates/models/` | official model (kinematics, controller limits) / calibrated model (armff) | yes (r1d.urdf via `$R1D_URDF`, assumed; see below) | Byte-identical. |
| `perception/see.py` (`~/r1see/`) | `src/r1d_plates/perception/see.py` | head-camera loop: plates + table edge → `latest.json` + overlay | yes (service `r1d-see`) | Paths via `paths.py` (`$R1SEE_DIR`, default `~/r1see`); event / client imports from the package. Run as `python -m r1d_plates.perception.see`. Fixed 2026-11-23: after the move, a local variable `paths` in `main()` (replay branch) shadowed the `paths` module, so `main()` raised `UnboundLocalError` before reading any argument (also for `--loop`); it is now `npz_files` (found by ruff F823; `tests/test_imports.py::test_see_main_builds_its_arguments`). Still needs the vendor camera stack (`ea`) from env.sh. |
| `perception/r1d-see.service` | `src/r1d_plates/perception/r1d-see.service` | systemd unit of the loop | yes (old path) | Template for the packaged path; installing it is optional (the running `~/r1see/see.py` is the same code). |

## Laptop side

| Old file | New file | What it does | Original validated on robot | Notes |
|---|---|---|---|---|
| `skill/scripts/r1.sh` | `scripts/r1.sh` | the single entry point, every verb with its fixed arguments | yes | Same verbs, same fixed arguments, same NX-side commands apart from paths (checked by `tests/test_r1sh_dry.py`). Login from `.env` (no password default any more). **2026-12-21:** `rec-start` is fail-closed like `deploy.sh`: the answer of `/rec/status` must be readable JSON whose `recording` is the boolean `false` - a dashboard that does not answer, an error page, a missing key or the string `"False"` refuse instead of starting a second take (measured with a stub dashboard: only `false` starts one). `tests/test_r1sh_dry.py` carries the old block and the new one as one listed rewrite. **Also 2026-12-21:** the robot-side locations of `.env` that the header writes into the NX-side script go through `r1_quote` (as in `deploy.sh`; with the default values the text is byte-identical, a hostile value is escaped instead of executed), and the level text of a note (`NOTE_L`, default `ok`) goes through base64 like `NOTE_T` / `NOTE_D` - it used to be pasted into the robot-side Python as a literal, so a quote or a newline in it broke the note. |
| `laptop/nxs.sh` | `scripts/nxs.sh` (+ `_nx_common.sh`) | run a local script on the NX (base64, unique remote file) | yes | Host / login / MAC / Python runner from `.env`. |
| `laptop/nx.py` | `scripts/nx.py` | SSH one command, MAC check, password masked | yes | MAC and interface from `.env` (were hard-coded). |
| `laptop/nx_peek.py` | `scripts/nx_peek.py` | fetch the three snapshots | yes | Destination and NX directory as arguments / `.env`. |
| `laptop/preflight.sh` | `scripts/nx_preflight.sh` | NX-side read-only checks (faults, temperatures, battery, controller, perception, recording) | yes | Paths from the package. |
| tmux line inside r1.sh `ctl` | `scripts/start_controller.sh` | start the controller once (tmux `ctl`) | yes | Same command; controller file from the package. |
| — | `scripts/deploy.sh`, `scripts/nx_put.py` | push the package to the NX, keep the old copy, print hashes | new | **2026-12-21:** the recording gate is fail-closed (valid JSON that says `"recording": false`; a dashboard that does not answer, a timeout or an error page now refuses instead of pushing), the robot-side exit code decides the outcome, and `$R1_NX_PKG` / `$R1_NX_POV_URL` / `$R1_NX_R1CTL_HOME` / `$R1_NX_PEEK_DIR` go through the new `r1_quote` in `scripts/_nx_common.sh` (a path with a blank, `;` or `$` used to be pasted raw into the NX shell). |
| — | `scripts/check_package.py` | offline self-check | new | |
| `laptop/px.sh` | — | pixi runner of the author's laptop | — | Replaced by `R1_PYRUN` / `R1_PY` in `.env`. |
| `laptop/side_pick.py`, `grasp_plan.py` (+ `tools/plan/lip_nik.py`) | `src/r1d_plates/planning/` | offline planner that produced `side_blue.json` | the plan is validated; the planner is offline | Imports made package-relative; still needs the hexashell Isaac tree (`$R1D_HEX_TREE`) and the URDF meshes. `lip_nik.py` was not in the 2026-11-14 snapshot (taken from `tools/plan/`, dated 2026-11-11). Planner output to `plans_out/`. |

## Behaviour-relevant differences (all intended to be none)

- Controller gripper speed cap: 4.0 (the 2026-11-14 value), not the 1000 of the 2026-11-20 file in the snapshot.
- Dashboard stop button: it finds motion scripts by file name (`pov.py STOP_SCRIPTS`). The package therefore runs
  `bin/sidepick.py`, `bin/run2.py`, `bin/kitchen.py`, `bin/d4step.py` (original names), also for child processes.
- `d4step.py` as launcher includes d4run.py's stop watch, with the start time taken at process start as before.
- `R1D_POV_URL` / `R1CTL_HOME` / `R1_PEEK_DIR` are exported by r1.sh with the old hard-coded values, so an `env.sh`
  that sets something else cannot change them.

## Offline evidence (no robot)

- `tests/test_chain_equivalence.py`: go ×4, nudge ×2, close + abort, go ×4, grasp, carry, leg ×2, shift, waist,
  place, ret, back, init, park against a fake controller: original and package send identical command
  sequences and produce the same carry plan.
- `tests/test_counter_dry.py`: `plan` / `place` / `shift` / `waist` / `status` offline output identical.
- `tests/test_kinematics.py`, `tests/test_guard.py`: FK / IK / collision model bit-identical on random joint vectors.
- `tests/test_r1sh_dry.py`: every r1.sh verb's NX script = original after a listed set of path rewrites, plus the
  status lines of 2026-12-22.
- `tests/test_r1sh_status.py`: r1.sh's exit status follows the status of the command on the robot (fake runner, no robot).
- `tests/test_config.py`: every value moved to config equals the original literal (read from the original source).

## What has to be on the robot

1. The robot-side files are put there with `scripts/deploy.sh` (`preflight` shows CODE MATCH).
2. `look`, `dock` and `start`'s `engage` wait for live perception and were not exercised offline.
3. `R1D_URDF` on the NX (`grep R1D_URDF ~/r1d_s5/env.sh` + sha256): nik used whatever it points to; assumed to be the
   official r1d.urdf (39ad1a20…).
4. Robot-side files the package does not contain: `~/r1d_s5/env.sh` (vendor stack), `~/r1ctl/rest_pose.json` (hanging
   pose for `release`, written by `t0_rest.py`), the dashboard `r1d-pov` and the camera services.
