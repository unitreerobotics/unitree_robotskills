# Map and saved places: build your own, name the places, keep a copy

English | [中文](mapping.zh.md)

This page is about the map of the room the robot works in: how to build it from scratch, how to name the places in it, and how to keep a copy on the laptop and put one back onto the robot. **The package ships no site** - no map file, no saved places, no keep-out areas, and no coordinates of any room. The first time you use it in a room you open an empty site with `room new <name>`, build the map with `survey`, name the places with `mark` and keep the result with `room save`. The names are yours to choose, except the ones the program gives by itself to the places `stops make` works out from the map (`n_mid` / `e_mid` / `w_mid` / `s_mid`, `<edge>_pre`, `ne` / `nw` / `sw` / `se`, `bin_a` … `bin_d`).

**Do not map again during a tidy run** (when people are nearby, `survey` saves the people into the map). Mapping (`survey` / `survey new` / `survey fresh` / `survey room` / `stops make`) is done before the first run in a room, or when the room has changed.

## What a site is

A site is one room: a lidar map, the places saved in it, the keep-out areas and the room's settings (table height, distance kept at the table edge). On the robot it is four files: `map.npz` / `map.json` / `nogo.json` under `$R1_NX_MR_HOME/data/`, and `state.json` (places, bin, door measurements, site settings) in `$R1_NX_MR_HOME/`. A copy kept on the laptop is a directory `config/<name>/` with the same files.

| Command | What it does |
|---|---|
| `bash scripts/mr.sh room` | lists the sites saved under `config/` and says which map is on the robot |
| `bash scripts/mr.sh room new <name>` | starts on a room that is not mapped yet: `config/<name>/` is created (it must not hold a map), and the map, the keep-out areas and the state on the robot are moved aside as `<file>.bak_<stamp>` |
| `bash scripts/mr.sh room save <name>` | copies the site that is on the robot into `config/<name>/` (reads the robot, changes nothing on it) |
| `bash scripts/mr.sh room use <name>` | puts the saved site `<name>` on the robot |

None of these moves the robot.

- `room use` first checks on the laptop that `map.npz`, `map.json` and `state.json` are all in `config/<name>/`, then copies the whole set to the robot as staged files and swaps only when every one of them is there: **either the whole site is switched, or none of it**. The files already on the robot are kept as `<file>.bak_<stamp>`.
- A site may have no `nogo.json` (no keep-out areas): the `nogo.json` on the robot is then removed (kept as `nogo.json.bak_<stamp>`) and one line says so.
- `room save` refuses when the target directory already holds a map or a `state.json`; nothing is overwritten. A robot without `nogo.json` saves no such file.
- After `room use`, and after a power cycle: `here <name of a place>` puts the robot on the map (see "Naming the places").

## Build the map of your room

**Table height.** Measure with a tape how high the table top is above the floor, in metres, and set it with `site table_h M`. The working lift follows from it; `site` prints `table_h … | work_lift … | gap …` to check. **Do it before the first `survey`** - the lidar looks for the table top only in the band `table_h − 0.09 … + 0.05`; with the wrong height the map "has no table" and `stops make` fails outright. Do not measure the height by stereo.

**Clear the room.** People leave the area the robot will scan; the chairs stand where they are during the work; things placed by hand are taken off the table or put where they stay (`survey` saves people and things into the map).

**Open a new site.** `bash scripts/mr.sh room new <name>`: the robot then has no map, no places and no keep-out areas (the old ones are kept as `.bak_<stamp>` files).

**Scan from several positions.** Stand where the whole table is in sight and send `survey new` once. Then drive outside each of the four table corners and to the middle of each long side and send `survey` there (once the first map exists `go X Y` works; when `stops` reports an edge as `INFERRED`, scan again from both ends of that edge). While mapping do not send `survey fresh` / `survey room` (those are for rescanning the same room).

**Look at what the map knows.** `stops` prints the table outline, the middle of each table edge, the point before a gap between chairs, a look-out outside each corner, a place in front of each bin the lidar sees, and every saved place with the room it has; the picture `stops` draws the map with all of them. `stops make` saves the stops worked out from the map as places, each under a name the map gives it (`n_mid` / `e_mid` / `w_mid` / `s_mid`, `<edge>_pre`, `ne` / `nw` / `sw` / `se`, `bin_a` … `bin_d`). **A saved place of the same name is overwritten** (the result line says how far the old one was), except a bin place, which is written only when there is none of that name yet; a place with a name the map does not produce is left alone. So a place you marked by hand under a name the map also uses (`n_mid`, `bin_a`, …) is replaced - check `stops` before `stops make`. `bin_a` is one of the four names `stops` asks for (`charge`, `bin_a`, `water`, `acbox`): `stops make` can create it by itself from a bin-sized thing the lidar sees, the other three it only asks for. Do not use a stop `stops` reports as `NOT PLACED`.

**The box on the wall for the remote.** When the room has one, set where it is once per site with `site wall_box X Y RIM` (map metres of the box's opening, rim height above the floor in metres; read the place off the map or `stops`). `site` then prints `wall_box map x … y …, rim … m`; `into HAND box` drives to that place, and without the setting it refuses (`no wall box stored for this site - set it with: site wall_box X Y RIM …`); `into HAND p` with the opening at the last `point` does not need it. The setting is part of the site: `room save` keeps it, `room use` brings it back.

**Keep-out areas.** `nogo <name> X0 Y0 X1 Y1` (two opposite corners, map metres) for places the robot must not drive into - a stairwell, another room, the end of the corridor. Leave them out when there are none.

**Bin.** At the bin, `floor` takes a top-down picture; `bin X Y [H]` registers it (coordinates read off the picture, H = rim height). `drop` needs it.

**Planning on the saved map alone.** Send `site map_only 1` once for the room: from then on `go` plans every leg on the saved map only and takes no live lidar look before a leg, so a person or a tripod standing in the way is neither avoided nor waited for (the skill assumes the room is clear and people get out of the way). `site` then ends its result line with `map_only ON`. `site map_only 0` brings the live lidar look back. The setting is part of the site: it is stored with `room save` and comes back with `room use`.

**Name the places the work needs.** Drive there and send `mark <name>` (next section).

**Keep the site.** `bash scripts/mr.sh room save <name>` stores the site that is on the robot as `config/<name>/` (three files when the site has no keep-out areas). `bash scripts/mr.sh room use <name>` puts a saved site back (a directory without a map is refused). `room use` reads the copy that `scripts/deploy.sh` put on the robot, so after a `room save` run `bash scripts/deploy.sh` once more; without it `room use` reports `ROOM FAILED` and exits 1.

## Naming the places

- `mark` (no arguments) lists all saved places; `mark <name>` saves where the robot is standing now as a place, with the heading it has now. `go <name>` drives there and turns to the heading saved at the time.
- **The names are yours.** Choose names that say what the place is. No page fixes an order of jobs or a route, and no page fixes a place name: where a page says "the place you marked for the bin", "the place inside the door", that name is filled in on site with the name you gave to `mark`, and the pages that use it are the job steps and the brief of a run.
- Which places are needed depends on what you make the robot do. A room that is only tidied needs a place at each side of the table where the robot stands to work; a run that starts in the corridor needs a place outside the door and one inside it; the water refill needs a place in front of the water box, the remote a place in front of the box on the wall, the bottle a place at the bin. `stops make` already gives the table edges and the bins places of its own. `stops` / `stops make` also look for four places of the room this package was built in - `charge`, `bin_a`, `water`, `acbox` - and print `NOT SAVED YET: …` for the ones that are missing. `stops make` never saves `charge`, `water` or `acbox` (they only get printed); `bin_a` is the one it can save by itself, as the place in front of the first bin-sized thing the lidar sees, and only when no `bin_a` exists yet. The names are fixed in `src/mr.py` and a room that does not use them can ignore that line.
- A place belongs to the map's frame. `survey new` starts a new frame and drops every saved place; `survey fresh` keeps the frame and the places. If the saved places differ a lot from the room (more than 10 cm) or the room has changed: map again (`survey`); do not edit the numbers in `state.json` by hand.
- `here <name>` = "the robot stands at place `<name>`": it puts the map there and lets the lidar confirm it. This is the first command after a power cycle or a controller restart, because the odometry starts anew. `here` alone searches for the robot on the map.

## Keep-out areas

`nogo` (no arguments) lists them; `nogo <name> X0 Y0 X1 Y1` adds a rectangle (map metres, two opposite corners). `go` does not walk into them or through them. Where the robot has to pass a narrow place, use `go` to a point before it and then `squeeze`, not `drive`.

## What belongs to the robot, not to the room

The items below are the numbers of the robot this package was built on. **Another R1-D has to have each of them checked against its own hardware before it is used.** The README's section on using another robot / another room says what each one is and how to change it; this page does not repeat it.

- the arm, wrist and head calibration (`src/model.json`, read by `src/r1model.py`);
- the stereo depth scale `STEREO_K` (`src/mrsee.py`);
- the pelvis height at lift 0, `PELVIS_Z0` (`src/mrlib.py`, `src/mrsee.py`);
- the gripper reading to millimetres, `GRIP_MM` (`src/mrlib.py`);
- the name of the DDS network card (`src/r1ctl_ff.py` reads `R1CTL_IFACE`; `src/sc.py` and `src/temps.py` have a fixed name);
- the head camera intrinsics (`src/cams.py`, `src/mrsee.py`; `$R1D_SELF_DATA/head_cam_robot.json` overrides them).

Some things in the code are fixed for one kind of room and are not derived from the map: the leaf width and the lever's distance from the hinge of the door (`C_LEAF` / `C_R` in `src/mrdoor.py`), and the list of places `stops` reports as not saved yet. For another room, take these values from that room. The place and rim height of the box on the wall for the remote are a site setting instead: set them once per site with `site wall_box X Y RIM` (map metres of the box opening, rim height above the floor in metres); `site` then prints `wall_box map x … y …, rim … m`, and without it `into HAND box` refuses (`no wall box stored for this site - set it with: site wall_box X Y RIM`).

The offline check `tests/run_all.py` covers the code; after a new site is built, run `stops`, `go <name>` and the reach step of each job on the robot.
