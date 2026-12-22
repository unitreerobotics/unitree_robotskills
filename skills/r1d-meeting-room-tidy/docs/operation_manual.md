# Operation manual

English | [中文](operation_manual.zh.md)

## 1. Environment

| Where | What | Notes |
|---|---|---|
| Robot computer (NX, Jetson Orin NX) | Vendor environment `$R1_NX_ENV_SH` (optional; empty = the NX environment is ready as it is) | sourced before every command only when set; provides `unitree_sdk2py`, the camera stack, numpy / scipy / cv2 |
| NX | Controller `src/r1ctl_ff.py` | real-time control process, owns the motors, listens on `127.0.0.1:7777`; started with `mr.sh ctl` (tmux session `ctl`, log `$R1_NX_CTL_HOME/log/`). **There can be only one** |
| NX | Camera snapshot service (not in this package; needed for the wrist pictures and the recording state) | `$R1_NX_POV_URL` (default `http://127.0.0.1:8099`): the untouched wrist frames `/snap/wrist_left_raw.jpg` / `/snap/wrist_right_raw.jpg` every grasp picture is taken from (`pick`, `into`, `charge`), the head snapshot `/snap/head.jpg` for the pictures `way_ahead` / `way_out` / `way2_ahead` / `way2_out` / `door_down` / `door_push` / `door_pushed` / `door_swept` / `door_grip` / `door_pull` / `door_latch` / `sw_deep` / `head`, and `/rec/status`. The `view` picture and the `point` / `scan` measurements do **not** come from it: they are computed from the raw head stream (row below). What these three do ask the service for is the recording state (`/rec/status`, through `mrlib.need_rec()`): `scan` always, and `view` when it is given an angle; a plain `view` and `point` never ask. A picture that cannot be fetched is only reported (`peek failed …` / `wrist picture failed: …`), the verb goes on. The verbs that move refuse while no recording is running (`mr.sh rec-start NAME` / `rec-status` / `rec-stop` start, show and stop one) |
| NX | Head camera stream and lidar | the head stereo comes as RTP/JPEG on UDP 5004 (left) and 5005 (right): `src/cams.py` reads it with `gst-launch-1.0` (GStreamer, plugins `rtpjpegdepay`, `jpegparse`, `multifilesink`) into `/dev/shm`; the Livox Mid-360 point cloud and IMU come on UDP 56301 / 56401 (`src/livox_cap.py`). `preflight` does not check these. **Without the head stream** the verbs that must see the table or the room fail with `head left: no raw frames on UDP 5004`: `view` `point` `scan` `search` `inspect` `check` `floor` `site auto`, the `door` verbs `handle` and `sw`, and the verbs that end with a `scan` of the table - `patrol` `shift` `around` `back`. **When that look is taken:** the first `patrol` call only looks, it does not move; every later `patrol` call, and `shift` / `around` / `back`, move the base first and take the look **after** the move, as their last step. A failed look therefore does **not** mean the base did not move: the result line reads `SHIFT FAILED: …` / `AROUND FAILED: …` / `BACK FAILED: …` / `PATROL FAILED: …` and the robot already stands at the new place (read `status` and one `view`, do not resend the verb unchanged). `pick` `into` `gather` take their head picture inside a `try` and go on without it (`grasp picture failed: …` / `into picture failed: …` / `gather picture failed: …`), and so do the `door` verbs `ready` `press` `open` `swready` `swpress` `cpre` `crel` (`view failed: …`; the wrist picture `wrist_pre` is still left). **Without the lidar** `survey` `here` (both forms) `squeeze` `wall`, `into p` / `into box` (they measure the wall first) and the `door` verbs that measure - `look` `face` `ready` `press` `angle` `leaf` `here` `fix` `in` `sw` `swready` `cpre` `cpull` `crel` `latch` `close` - fail with `mrmap: only 0 lidar points in … s - is the Livox streaming?`. **`door out` and `door out map` are two different things**: `door out` drives by the doorway geometry kept in the state and the odometry alone - no map, no lidar scan, neither stream is needed (result line `by the odometry`); `door out map` needs the map **and** the lidar - a lidar fix on the map first, then, after turning toward the doorway, a lidar scan of the way out, and it refuses **before** driving when the best line leaves less than 30 mm on a side (`not driving out: the best line through the doorway leaves … mm …`) or when the lidar sees no doorway on that line; after the drive it measures the doorway again from the corridor with the lidar, and goes on when that fails (`NOT measured again from the corridor (…)`). `go` and `mark` do **not** fail: they print `lidar fix failed (…) - going on with the odometry`, `live look failed (…) - planning on the map alone` or `rear look failed (…)` and carry on with the odometry and the stored map, so the position may be wrong afterwards (`here` finds it again). `stops` / `stops make` / `nogo` / `status` read only the stored map and the state, and the `door` verbs that only move the arm or the base (`open` `swpress` `cgrip` `rest` `out`) do not fail without either stream |
| NX | Command-line tools the scripts use | `tmux` (the controller's session), `python3`, `curl`, `pgrep`, `sha256sum`, `tar` |
| NX | This package's code `$R1_NX_PKG` (default `~/r1d_tidy`) | put there by `scripts/deploy.sh` |
| NX | Runtime directory `$R1_NX_MR_HOME` (default `~/mr`) | `data/` (map, keep-out areas, posture tables), `state.json`, `peek/` (the pictures every command leaves), `log.jsonl` (one line per command) |
| NX | Controller's working directory `$R1_NX_CTL_HOME` (default `~/r1ctl`) | the controller's runtime files (`rest_pose.json`) and logs; every command is started from here |
| Laptop | `scripts/mr.sh` and its helpers | settings are read from `<skill root>/.env`; the robot is identified by the network card's MAC, not by the SSH host key |
| Laptop | Optional robot-side settings in `.env` | `R1CTL_IFACE`, `R1D_URDF`, `R1D_MODEL`, `R1D_SELF_DATA`, `R1D_FLOOR_CACHE`, `R1CTL_REST_FILE`, `R1D_POV_EVENTS`, `MR_NO_REC`: every command exports them on the NX when they are set, `mr.sh ctl` also writes them into the controller's session. **Paths:** a value that starts with `~/` is expanded to the NX login's home by the NX shell; any other path must be absolute, because the value reaches Python as written (no `$VAR`, no backticks). What happens when the file is missing: `R1D_SELF_DATA/head_cam_robot.json` missing or broken - the factory camera values are used (a broken one prints `head_cam_robot.json not used: …`); `R1D_FLOOR_CACHE` is read only when the live floor fit fails, missing - `mrmap: no floor plane in the lidar capture and no cached floor fit`, broken - that exception reaches the verb; `R1CTL_REST_FILE` missing - the built-in hanging pose is used without a word; broken or outside the limits - one `rest_file_rejected` line in the controller log and the built-in hanging pose is used |

## 2. Laptop-side commands

| Command | What it does |
|---|---|
| `bash scripts/mr.sh <VERB> [args…]` | A robot verb (see section 3). Put `MR_WHO=<name>` in front and the log records who sent it |
| `bash scripts/mr.sh dry <VERB> [args…]` | Dry run: no motion is sent, planning, reach and collision checks are real. A verb that would write a file of the site on the robot (`survey`, `here`, `stops make`, `scan`, `search`, `nogo` with arguments) refuses instead: `dry run (MR_DRY=1): <what> would write a file of the site on the robot - nothing was written`; reading stays allowed |
| `bash scripts/mr.sh keep NAME [picture name]` | Keep a copy of `peek/<picture name, default view>.jpg` as `peek/keep/<month day>_<hour minute>_<NAME>.jpg` |
| `bash scripts/mr.sh preflight` | Read-only: controller process, faults, temperature, battery, whether the camera snapshot service answers (`SNAP ok`), whether a recording is running (`REC ok`; `REC NOT RUNNING` / `REC UNKNOWN` mean the verbs that move will refuse), whether the code on the robot matches the package, whether the map is there |
| `bash scripts/mr.sh ctl` | Starts a controller process on the robot if there is none |
| `bash scripts/mr.sh rec-start NAME` / `rec-status` / `rec-stop` | Recording on the camera snapshot service (`$R1_NX_POV_URL`): `rec-start` refuses to start a second take while one is running; `rec-status` prints the recording state, name and sources; `rec-stop` ends the take. The verbs that move refuse while no recording is running |
| `bash scripts/mr.sh stop` | Emergency stop through the controller (127.0.0.1:7777 on the robot): `stop` ends the running command and zeroes base and lift, then `release` drives both arms to the hanging rest pose (no guards: no fault check, no backing off, no contact stop) and then stops streaming - nothing here checks that the motors are disabled after that or when what is in a hand drops; the line goes to `runs/cmd_live.log` like every other command (`safety.md` section 2) |
| `bash scripts/mr.sh stats` | For each class of verb in the robot log: count, failures, time taken |
| `bash scripts/mr.sh pics` | Copies the pictures in the robot's `peek/` once more |
| `bash scripts/mr.sh room` / `room use NAME` | Which site is on the robot; switches the saved site NAME in (map, saved places, keep-out areas) - all of it or none of it; a site without `nogo.json` removes the keep-out areas on the robot. **The package ships no site**: the first time, open one of your own with `room new NAME` |
| `bash scripts/mr.sh room new NAME` / `room save NAME` | `new`: start on a room that is not mapped yet (no map needed in the new directory); `save`: copy the site that is on the robot into a new directory under config/. See `references/mapping.md` |
| `bash scripts/deploy.sh` | Puts `src/` and `config/` on the robot (the old ones are kept as `.bak_<time>`); refuses while a recording is running (`RECORDING RUNS - not deploying`) |
| `bash scripts/mrd_start.sh [restart]` | Starts the persistent connection (port 8096): commands and picture copying share one ssh |
| `bash scripts/mrf_start.sh [restart]` | Starts the fast path (port 8094): with `runs/fast_on` or `MR_FAST=1` every command starts only one process |
| `bash scripts/watch_job.sh [minutes] [job name] [seconds to first command]` | Watches the sub-agent after a job has been handed out; when it exits it says why (fault, stuck, repeated failures …) |

## 3. Robot verbs

A robot verb prints a few progress lines and then **one result line, recognised by its shape**: the verb in capitals, a space, and `DONE` or `FAILED` at the start of the line (`^VERB (DONE|FAILED)`), e.g. `VERB DONE …` / `VERB FAILED: …` (`PICK DONE WAITING …` = stopped half-way, waiting for you to look at the picture). Lines starting with two spaces are the plan and the measured numbers. It is **not always the last line of the output**: the wrapper may print lines after it (after copying the pictures back: `pictures copied: N` / `pictures: …`; when they could not be fetched: `pictures NOT copied (…)`; on the fast path `scripts/mrf.py` also `MRF ERROR …`); `bash scripts/mr.sh help` has no result line at all (it only prints the verb list); and when the command fails before the verb runs — the robot cannot be reached, the package is not on the robot, the connection breaks, the timeout hits — there is no result line either, but a Python traceback or a wrapper error (`mr.sh: …`, `STOP FAILED: …`, `MRF ERROR …`). Take the last line that has the shape `VERB DONE` / `VERB FAILED` as the result line; if there is none, nothing can be concluded from the output: read `status` before sending anything else.

The block below is the robot-side program's own description (in English; `bash scripts/mr.sh help` prints the verb table, from the `status` line to the `park` line, and then its own two lines for `view` and `charge`); the arguments, ranges and effects are all in it. Its first line carries the start command of the robot-side description of 2026-12-04, with the paths of the package (`cd $R1D_CTL_HOME && python $R1D_PKG/src/d4run.py $R1D_PKG/src/mr.py VERB`); the package is started through `bash scripts/mr.sh VERB`, which runs the same command on the robot (from the controller's working directory, with a per-verb timeout):

```
mr - the verbs of the meeting-room task (robot side).   cd $R1D_CTL_HOME && python $R1D_PKG/src/d4run.py $R1D_PKG/src/mr.py VERB [args]

Every verb prints progress lines and ends with ONE result line:  "<VERB> DONE ..."  or  "<VERB> FAILED: ...".
MR_DRY=1 walks through a verb from the robot's real state without sending any motion (plans, reach and collision
tests are real).

  status                       where the robot is, what the hands hold, the last scan, the patrol and the open notes
  search                       LOOK FOR THE TABLE: the head sweeps five directions (about +-95 deg); in each one picture
                               and a stereo check for a table top up to 4.5 m away. Says where the table is (bearing,
                               distance) or that none is in the front half. Only the head moves. Picture `search`.
  approach [STOP]              after search: turn to the table and drive until its nearest point is STOP m ahead
                               (default 1.3, outside the chairs), then look again
  patrol [left|right]          THE MAIN LOOP: go to the next station round the table (first call: the place where the
                               robot stands), look at that stretch of table and say what is within reach THERE.
                               Stations follow each other along the edge; at a corner it goes round to the next side.
                               Reports when a lap is complete. Pictures on the way: way_ahead / way_out (the room).
  todo [add TEXT | done N]     notes for things seen but not doable from here (shown at every station until done)
  survey [new]                 LIDAR MAP of the room from where the robot stands: table outline, chairs, the free gaps
                               between chairs (stations S1..), things on the floor (bin, stool). Registered to the map so
                               far (odometry drift is removed); `new` starts a fresh map. Picture `map`. No motion.
  survey fresh                 THE SAME ROOM MAPPED AFRESH (2026-11-25, NOT YET RUN ON THE ROBOT): the lidar first confirms
                               where the robot is on the map so far, then the old points are thrown away and the map
                               starts again from this scan IN THE SAME FRAME - the saved places stay valid (`survey new`
                               drops them all: only for another room or a moved table). Then survey from the corners.
  stops                        THE PATROL STOPS as the map has them now: the middle of each table edge (n_mid s_mid w_mid
                               e_mid; between chairs with the point before the gap x_pre and the squeeze to drive in),
                               a look-out outside each corner (ne nw sw se), the place in front of each bin the lidar
                               sees; compared with the saved places; every saved place checked for room. Picture `stops`
                               = the map with all saved places. No motion, no recording needed.
  stops make                   work the stops out from the table of the map and SAVE them as places (after the surveys).
                               charge / water / acbox / places marked by hand are left alone; a bin place only if new.
                               A place marked by hand under the NAME of a stop (n_mid, w_pre, ne ...) is overwritten by
                               that stop; only bin_a ... bin_d are kept as they are when they exist.
  stops p [left|right]         WHERE TO STAND for the thing at the last `point`: the edge it is nearest to, the `go`
                               (and squeeze) that puts it straight ahead (left / right: in front of that shoulder)
  go X Y [DEG] [force]         drive to the point (X, Y) of the MAP, round whatever stands in the way (path planned on
                               the map; before every leg a live lidar look; after every leg a lidar fix), then face
                               heading DEG if given. Refuses a point the base cannot stand on (closer than 0.25 m to
                               something) and says why.
  go S<n> [force]              go to station n of the map: to its point outside the chairs, face the table, drive in
                               between the chairs to the looking distance. Then: scan.
                               Empty hands hang at the sides while it drives. The straight way is checked against the
                               map (force = go anyway). Ends with a lidar fix of where the robot really is.
  squeeze M [force]            STRAIGHT THROUGH A NARROW PLACE, M metres: the lidar measures the room on both sides of the
                               body now (no map, no odometry), the robot turns onto the line with the most room and
                               drives slowly, measuring again every 0.9 m. Needs 30 mm a side (force: 15). Use it where
                               `go` refuses because the gap is under 0.68 m: `go` to a point 0.8-1 m before the gap on
                               its middle line, facing it, then squeeze.
  mark [NAME]                  remember where the robot stands now as place NAME (no NAME: list the places). No motion.
  go NAME                      drive to a saved place and face the way it was saved (e.g. go charge)
  here NAME                    "the robot stands at place NAME": put yesterday's map there and confirm with the lidar.
                               First command after a power cycle / controller restart (the odometry starts anew). No motion.
  here                         LOST? find the robot again on the map with the lidar (search round where the odometry
                               thinks it is). Use it when a lidar fix was refused or a drive ended somewhere unexpected.
  here X Y DEG                 the same, told roughly where it stands
  front                        head back to straight ahead (after view / point). Every other verb does this by itself
                               when it ends, and the base never moves with the head turned.
  down                         arms down at the sides, lift to the walking height (the posture between jobs)
  start                        engage with the arms hanging, lift to the walking height (the arms come up only at the table)
  inspect                      look left / ahead / right and save the three pictures (room check; no measuring)
  scan                         look at the table. Where the lidar map knows the table: its edges come from the map, and
                               picture scan_top is the plain top view of the table plane with a metric grid (x ahead /
                               y left of the waist axis) - the agent reads the things and their coordinates off it.
  scan X Y                     the same picture zoomed on (X, Y) +-0.3 m with the same grid (picture scan_zoom)
  scan auto                    the old colour segmentation with numbered boxes (unreliable on the wood-grain table)
  thing X Y [H_MM] [LEN_MM]    tell the robot about a thing on the table (X Y = the x y a `point` printed; default 200 mm
                               tall = a bottle; LEN_MM = its longest side, e.g. a bottle lying down: thing X Y 65 180):
                               it becomes object #n of the scan (dock keeps the hands clear of it; pick n takes it)
  shift D                      move along the table edge D metres (+ = left): back, turn, drive, turn back, scan
  around left|right [A]        go round the table corner to the next side (stop A metres past the corner), scan
  floor [H]                    top-down picture of the floor around the robot at height H (default 0.30 = bin rim)
  bin X Y [H]                  tell where the waste bin stands (coordinates read off the floor picture; H = rim height)
  near [p]                     drive up to the table edge and square to it, nothing else (`near p`: so that the thing at
                               the last `point` ends 0.50 m ahead - the distance a side grasp wants). Then view + point
                               again: a point taken before the drive is 3-5 cm off.
  near p X                     the same, but stop where the thing at the last `point` is X metres ahead of the waist axis
                               (0.25-0.60; nearer or further than `site gap` would; never more than 3 cm under the edge).
                               For a pile of brochures: point its middle line, near p 0.31. `site gap` is not touched.
  grip left|right [MM] [keep]  JAW TEST at the present posture: open to MM (default 66 = fully), say what the jaws read
                               and how long it took, save the wrist picture `wrist`, close again (keep = stay open)
  pick ID [left|right] [end|soft|neck|screen|side] [LAT_MM]
                               An UPRIGHT BOTTLE (pick p with the last point on its cap, or a `thing` over 11 cm) is
                               taken BY ITS BODY FROM THE SIDE and stays mouth up: jaws fully open, fingers level, in
                               from the front. IT STOPS 11 cm SHORT (result line WAITING) with the picture wrist_pre
                               (green line = middle of the jaws, red cross = where the model expects the bottle).
  pick go L R                  ... then: L R = the columns of the bottle's left and right edge in wrist_pre, at the
                               height of the fingers. From its width (distance) and middle (sideways) the hand moves
                               to stand 11 cm in front of where the bottle really is, takes wrist_pre again, WAITS.
  pick go                      centred: go in, close, lift 5 cm, back to the carry pose with the bottle upright.
  pick back                    give the side grasp up, hands to INIT
  pick pp [left|right] lying [IN_MM]
                               A BOTTLE LYING ON THE TABLE (2026-11-26; lying = the empty one): view, point U V 27 on the
                               middle of its BOTTOM end, point U V 27 on its CAP. The hand stops 9 cm above the middle
                               of the body, jaws open across it, picture wrist_pre, WAITS. pick go U V = put the jaws
                               over that pixel (the ridge of the bottle, mid-body); pick go = straight down, close,
                               lift, turn the hand so the bottle stands mouth up in the carry pose. Then go bin_a, drop.
                               IN_MM = grasp this far from the bottom end (default the middle). Without a hand word the
                               hand with the calmer posture is taken (cap pointing away and toward the robot's middle).
  pick pp [left|right] [IN_MM] [DX_MM DY_MM]
                               A LONG FLAT THING GIVEN BY TWO POINTS (the AC remote; written 2026-11-23, NOT YET RUN):
                               view, point U V 0 on the end to hold, point U V 0 on the other end. Pinched from above
                               across its width IN_MM (default 40) in from the first end; DX DY = a hand correction in
                               mm (x ahead, y left). Pictures wrist_pre (9 cm above) / wrist_grasp. Then: into HAND p.
                               grasp object ID of the scan from above. end = near one end (pens); soft = a soft thing
                               wider than the jaws (crumpled paper): jaws fully open, pressed into it.
                               pick p = the thing at the last `point`; pick p neck = a bottle whose CAP is at the last
                               `point`, wherever it stands (a carton of new bottles: no table needed). 2026-11-24:
                               first call (robot not close yet) = arms up, drive until the cap is 0.38 m ahead, result
                               MOVED -> view, point again, call again: the hand stands 7.5 cm above the cap, picture
                               wrist_pre, result WAITING. Then pick go U V (pixel of the cap's centre in wrist_pre) or
                               pick go mm DX DY to correct, and pick go = the lift lowers the hand, jaws close, the
                               lift raises the bottle out. Then: handover
  handover [go] [low MM]       after pick p right neck: the right hand brings the hanging bottle in front of the body, the
                               open left hand comes to stand 11 cm from its body (picture wrist_pre of the LEFT wrist),
                               result WAITING; then pick go (left closes, right lets go, left to the carry pose) or
                               pick go L R first. handover go = no wait. Then: go PLACE, near, view, point U V 0, place left p
  check [left|right]           look at and weigh what the hand holds: close-up picture `check` (water level, cap) and
                               the weight from the joint torques against the empty-hand reference taken at `start`
  drop [left|right]            carry what the hand holds over the bin and let go. The bin must be registered (`bin X Y`) and
                               the robot must stand at the bin place you marked (`go <bin place name>`, e.g. bin_a made by
                               `stops make`): the package knows no bin at a fixed position.
  stand ID [X Y] [flip]        a bottle lying on its side: pinch the neck, lift (it swings upright), set it down on its
                               base at (X, Y) (default: where its neck was). flip = the neck is at the other end.
                               stand pp = the bottle given by two `point`s: first its bottom, then its cap
  place HAND X Y [DEG]         set the held thing down at (X, Y) of the scan picture, long axis at DEG to the edge
  place HAND p                 the same at the last `point` (a bottle held by its body is set down upright, mouth up)
  into HAND ID                 put the held pen upright into container ID
  stow HAND [DEPTH]            seat the AC remote in its wall pocket by contact (optional measured depth in metres).
                               Pick with 'pick ID screen' after pointing at the display end, face up. At the wall,
                               point at the middle of the front then rear inside lip from the same base position.
  wall [Y Z]                   measure only: the wall ahead by the lidar and what sticks out of it round the last point
  into HAND p [test [HANG_MM]] [gap MM] [dy MM] [dz MM] [flip]  into a box on a wall whose OPENING is at the last `point` (the remote box
                               on the wall beside the air conditioner): the held thing is turned to hang down, brought
                               over the opening, lowered and let go. The lift moves to suit the height.
  hover p | hover X Y [left|right] [UP_MM] [touch]
                               REACH TEST, nothing is grasped: dock, a closed hand goes to UP_MM (default 90) above the
                               table at the last `point` (or at X Y of the scan picture), waits, comes back to INIT.
                               Prints how far out the elbows and hands are and how high (chair backs). touch = then go
                               down slowly until the fingertip feels the table: gives the table height by the arm.
  align pp [DEG]               the same for a flat thing given by two points on its long centre line (a brochure;
                               written 2026-11-23, NOT YET RUN): two fingertips press on its middle and turn it
  align ID [DEG]               straighten object ID without lifting it: flat things are turned under two fingertips,
                               boxes are pushed at one end (DEG to the table edge; default = nearest of 0 / 90)
  gather pp | gather LEFT_Y RIGHT_Y X  [one left|right] [width MM] [out MM] [z MM] [con RAD] [tilt DEG] [test]
                               A SPREAD PILE OF BROCHURES PUSHED INTO ONE STACK (operator 2026-11-24): both jaws open,
                               fingers down, the two fingertips of each hand in a line along the pile's side edge. The
                               hands come down on the bare table `out` mm (40) outside the pile's left and right outer
                               edge (pp = the last two `point`s: one on each outer edge, at the depth where the hands
                               shall land; or LEFT_Y RIGHT_Y X in metres), feel the table, and push toward each other
                               until the fingertip centres are `width` mm apart (235 = a 210 mm brochure + 5 + the
                               fingers). one left = only the left hand pushes, the right one stands as a fence.
                               z = push height against the felt table (-4 mm); con = tracking error that stops the push
                               (0.06 rad); test = empty table: nothing stops the push, the peak error is printed.
                               Then straight up, INIT, picture `gather`.
  gather near [left|right] [in MM] [thick MM] [z MM] [con RAD] [y MM]
                               after gather: the stack's near ends pushed level, away from the robot. One open hand
                               (jaws left-right) feels the top of the stack 4 cm in from the table edge, goes back out
                               over the edge, down to table height and pushes in to `in` mm (25) past the edge.
                               The robot backs off to have the edge 0.32 m ahead first.
  point U V [H_MM]             3D position of pixel (U, V) of view.jpg (stereo). With H_MM: the spot where the line of
                               sight meets the plane H_MM above the table top (0 = lying on the table, 200 = the cap
                               of a 20 cm bottle) - use it for things on the table, the stereo depth is off there
  press [down] [X Y Z] [DX DY DZ]   press a button / switch with a closed fingertip (default: at the last `point`,
                               pushing forward; down = from above, e.g. a key of a remote lying on the table)
  goto [X Y] [STOP]            leave the table: turn to a point (default: the last `point`) and stop STOP m before it
  turn DEG / drive M           plain base moves (+ = left / forward), arms at INIT
  back                         after goto / turn / drive / door: return to the last patrol station and look again
  door look | face | handle | ready | press | open | angle | out [map] | sw | swready | swpress | in | here | fix |
       leaf | cpre | cgrip | cpull | crel | close
                               the room's double door from the corridor, the light switch beside it, closing it
                               (2026-11-25, RUN ON THE ROBOT): described at the top of mrdoor.py and in the skills
                               r1-door-open / r1-light-off / r1-door-close. USE THESE.
  door push [M]                (first version of 2026-11-19, NEVER RUN on the robot - not for this door. `door pull` while
                               a hand holds the lever after `door cgrip` would back off blindly: it is `door cpull` there.)
                               drive M metres (default 1.2) slowly with both closed hands in front: pushes a door that
                               swings away open (entering) or shut (from the side it swings toward)
  door grab [left|right]       take hold of a bar / lever handle at the last `point`
  door pull M [left|right] [W] back up M metres holding the handle; left|right = where the hinges are (the hand follows
                               the arc of a door W metres wide, default 0.75)
  door release                 let go of the handle, arm back to INIT
  nogo [NAME X0 Y0 X1 Y1 | NAME here R | NAME off]
                               keep-out rectangles of the map (the stairwell): `go` never ends in one or plans through one
                               (`force` does not apply to them)
  survey room [X0 Y0 X1 Y1]    the room was rearranged: drop the stored lidar points inside the rectangle (the room, just
                               inside its walls), keep the walls / the corridor / the frame / the places, take this scan
  site [auto | table_h M]      this room's table: measure its height by stereo, or set it (metres above the floor)
  site wall_box X Y RIM        the remote's box on the wall: where its opening is (map metres) and how high its rim is
                               above the floor (metres) - what `into HAND box` drives to
  home                         both arms back to INIT, waist straight
  park [BACK]                  back off, arms down, release
```

**The package ships no site** - no map file and no site under `config/`; what `src/mr.py` still holds itself are the names of the places its own `stops` / `stops make` create or look for (`n_mid`, `e_mid`, `w_mid`, `s_mid`, `<edge>_pre`, `ne` / `nw` / `sw` / `se`, `bin_a` … `bin_d`, and the four it only reports as missing: `charge`, `bin_a`, `water`, `acbox`), and no coordinates of any room. The first time, `bash scripts/mr.sh room new NAME` opens an empty site on the robot; then `site table_h M` with the table top's height measured with a tape (**before the first `survey`**, see `references/mapping.md`), then `survey new` and `survey` from the corners, `stops` / `stops make`, `mark` for the places the work needs, `nogo` for the keep-out areas, `bin` for the bin, and `room save NAME` to keep the result. `room use NAME` puts a saved site back.

One line of the block above is not what the code does: `stops make` **overwrites a saved place of the same name** (only a bin place is kept when it exists already; `references/mapping.md` has the rule). The line "places marked by hand are left alone" was in the robot-side description of 2026-12-04 and is kept here because this block is that description verbatim.

The door and light-switch verbs also have a copy at the top of `src/mrdoor.py` (in English):

```
mrdoor - getting through the double door of the meeting room from the corridor (2026-11-25, operator's recipe: "左手用预备姿态，
左手摁下把手直接用左手推开一点，然后松开，伸右手推，边推边底盘走").

The door swings INTO the room, hinge of the right leaf on the robot's right. Verbs (all through `mr.sh door ...`):

  door look                 measure only: lidar fit of the door plane, the two frame edges, the seam (= middle). Kept in the
                            state as "doorway" (world frame: hinge point of the right leaf, direction into the room).
  door face [D] [LANE]      arms as they are; turn - drive - turn so that the waist axis stands D m (default 1.00) in front of
                            the door plane, LANE m left of the right frame edge (default: the middle of the right leaf),
                            square to the door. Measures again and prints what is left.
  door handle U V           after `view`: pixel of the MIDDLE OF THE LEVER of the right leaf -> where the line of sight meets
                            the plane 5 cm in front of the door. Kept as "door_handle" (metres from the hinge, height).
  door ready [D]            arms to INIT, lift so that the handle is a little above the pelvis, drive in to D (default 0.52),
                            left hand to the pre-position: fingers forward, closed, 4.5 cm above the lever, fingertips 9.5 cm
                            short of the door. Pictures wrist_pre (left wrist) and view. Result line WAITING.
  door press [DY DZ] [down MM] [push MM]
                            DY DZ mm (+ left, + up): correction read off wrist_pre. Fingers go in over the lever (tips 1.5 cm
                            short of the door), press it down (default 180 mm asked in 15 mm steps - the arm is soft, less
                            does not unlatch), optionally the BASE drives push mm forward (default 0: this door springs open
                            once the lever is down), hand lifts off, back to INIT. Pictures
                            wrist_over / wrist_down / wrist_push, door_down / door_push (head). Prints the door angle after.
  door open [M] [sweep RAD] right hand forward at handle height, base drives M m (default 0.55) in 10 cm pieces at 0.05 m/s
                            pushing the leaf; then the waist turns right (default -0.50) to sweep the leaf wide, and back.
  door angle                measure only: how far the right leaf stands open (lidar, against the kept door plane).

Leaving the room and switching the light off (2026-11-25 noon). The switch is on the corridor wall right of the right frame.
Operator: the light is the LEFT plate's two rockers ("稍微张开一下夹爪一下子把两个都摁了"); their UPPER half pressed = off,
lower half = on; the plate to the right of it is something else and is not touched.

  door out [M] [LANE]       from inside the room, arms down: turn to the open right half of the doorway (crossing LANE m left
                            of the right frame edge, default 0.46), drive out until the turning centre is M m (default 1.60)
                            beyond the door plane, turn to face the door again. Uses the kept doorway (odometry): only
                            right after coming in - the odometry drifts with every metre driven.
  door out [M] [LANE] map   the same after a patrol (2026-11-25 evening, NOT RUN ON THE ROBOT): a lidar fix on the map,
                            the doorway from its MAP coordinates (kept by `here door_in` right after coming in), the turn,
                            then the lidar looks along the way out, turns onto the line with the most room and refuses
                            to drive when a side has less than 3 cm; in the corridor the doorway is measured again.
                            `door_in` is only an example name for the place you marked in the doorway yourself (with
                            `mark <name>`); the package knows no place of that name.
  door in / here / fix / leaf / cpre left / cgrip / cpull / crel / close
                            closing the door from the doorway: described further down, before `measure_open`.
  door sw U V               after `view`: pixel of the SEAM BETWEEN THE TWO ROCKERS of the left plate, in their upper half
                            -> where the line of sight meets the wall (lidar fit of the wall low down round that spot,
                            taken as plumb). Kept as "door_sw" (world point, height above the floor, wall direction).
  door swready [D] [gap MM] [pre MM] [up DEG] [left MM]
                            arms to INIT, lift so that the switch is about 10 cm above the pelvis, stand D (default 0.50)
                            from the wall with the switch 0.20 m right of the waist axis, square to the wall; right hand:
                            fingers forward and pitched up (default 25 deg), jaws level and open by gap (default 25 mm), wrist camera
                            on top, fingertips pre (default 60) mm short of the wall. Pictures wrist_pre (RIGHT wrist) and
                            view. Result line WAITING.
  door swpress [DY DZ] [deep MM] | [DY DZ] depth MM [stay]
                            DY DZ mm (+ left, + up) read off wrist_pre. Forward in 10 mm steps, the settled error printed
                            after each; from the step where the error shows the touch, deep (default 30) mm more are asked
                            (the arm is soft). Pictures wrist_deep / sw_deep at the deepest point, straight back out, INIT.
                            depth MM: exactly that far, no touch logic. stay: the hand stays there (WAITING) and the next
                            swpress goes on from that place - look, step, look.

Everything is a first version of 2026-11-25; the notes of what was tried on the robot and what happened are kept with
the run records of the site, not in this file.
```

How to use the door-closing verbs (`door in / here / fix / leaf / cpre / cgrip / cpull / crel`) is written in `references/jobs/door_close.md`; opening the door is in `references/jobs/door_open.md`, switching the light off in `references/jobs/light.md`. The first-version verbs `door push` / `grab` / `pull` / `release` (never run on the robot) and `door close` are in the table above; `door close` runs the whole closing in one command, was never run on the robot as one command, and reports `NOT CLOSED` when the door is not shut.

Two more verbs of the closing side have no line in the table above (the robot-side description of 2026-12-04 lists neither; they are described only in `src/mrdoor.py`, and `door rest` is the step `door close` uses for the idle arm):

| Verb | What it does |
|---|---|
| `door rest left\|right` | The arm that is not working goes to the hanging rest pose (result line `left arm hangs` / `right arm hangs`); refuses when that hand is at the lever, and says `left arm already hangs` when it does already. |
| `door latch [down MM] [back MM]` | With a hand on the lever: press the lever down (`down`, default 150 mm asked in 15 mm steps), back the base (`back`, default 30 mm), let the lever up again - for a leaf that stops on its latch. Refuses without a hand on the lever (`no hand holds the lever`). Result line ends `hand still on the lever: door crel`. |

Two verbs have no line in the table above (the robot-side description of 2026-12-04 has none for them):

| Verb | What it does |
|---|---|
| `view [PITCH] [YAW]` | Takes the head picture `peek/view.jpg` (pixel scales on the border; `point U V` works on it). With no argument it turns nothing and sends no motion. With PITCH / YAW (radians) it turns the head first, so it asks for a recording like every other verb that moves. The head pitch reaches from -0.09 to 0.57 only: a pitch outside that is clipped, and the result line says so (`NOTE: the head pitch goes from -0.09 to 0.57 only - asked …, this is the picture of view …`). `front` turns the head back. |
| `charge …` | The charging draft (`src/mrcharge.py`; its own description is at the top of that file): `charge over X Y H`, `nudge`, `lower`, `raise`, `jaw`, `away`, `px`, `left up\|down`, `waist`, `where`. Only `over` and `away` were ever run on the robot; nothing else was. |

## 4. Words to recognise in the result line

| Word | Meaning |
|---|---|
| `WAITING` | The robot has stopped half-way (hand above the thing, in front of the door handle) and is waiting for you to look at the picture; the next command carries on |
| `NOT HELD` / `NOT measured` / `edges not understood` | The command ran to the end, but it did not grasp / did not measure / did not understand the table edge |
| `NOT CLOSED` | `door close` (the whole closing in one command) ended without the door shut: the hand is still on / at the lever, the result line says what to send next |
| `RECORDING NOT RUNNING` | The verb that moves was refused before anything was sent: no recording is running on the camera snapshot service (or it does not answer) |
| `LOW MATCH` / `does NOT confirm` | The lidar localisation does not match 90 %, the position cannot be trusted |
| `STOPPED: SHUT` | While closing the door it was stopped by the door frame (good); any other `STOPPED: …` means it was stopped by something else |
| `kept back` | Something registered is in the way, so it stopped further from the table |
| `not engaged` | The controller has not taken the robot over, nothing moved |
| `MOTOR FAULT` / `STOPPED BY OPERATOR` | Motor fault / a stop sent to the controller (it could also be contact detection or a brief break in the low-level data) |

## 5. Coordinates and units

- Lengths are in metres and millimetres (arguments with `_MM` in the command are millimetres), angles in radians (`turn DEG` and `go … DEG` use degrees).
- Table coordinates: x = forward along the waist axis, y = to the left (negative to the right). What `point` stores are world coordinates, still valid after the robot has moved.
- Map coordinates: the frame shared by the saved places and the map in the robot's `state.json`; `go X Y [heading]` uses it.
- Head picture pixels: `peek/view.jpg` saved by `view`, with a pixel scale along its top border (columns) and its left border (rows); `point U V` uses it.
- Wrist picture pixels: `peek/wrist_pre.jpg` (1280×720); `pick go U V` uses it.
