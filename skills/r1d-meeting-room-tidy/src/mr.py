"""mr - the verbs of the meeting-room task (robot side).   cd $R1D_CTL_HOME && python $R1D_PKG/src/d4run.py $R1D_PKG/src/mr.py VERB [args]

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
"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ARGV = sys.argv[1:]
sys.argv = ["mr"]
import mrlib as L  # noqa: E402
import mrarm  # noqa: E402
from mrlib import Fail  # noqa: E402

WAIST_O = 0.0592
STANDOFF = 0.36              # base front to table edge while looking (hands at INIT stay in front of the edge)
TURN_CLEAR = 0.72            # table edge ahead of the waist axis needed to turn in place with the arms at INIT
HAND_REACH = 0.47            # how far ahead of the waist axis the hands at INIT reach
PRE_UP = 0.09
REACH_IN = 0.27              # top-down reach in from the table edge (computed 2026-11-19 at lift 530, fingers leaning)
REACH_PAR = 0.15             # same for long things lying parallel to the edge (fingers cannot lean forward)
REACH_LAT = 0.50             # ... and to either side of the robot's middle
STEP = 0.75                  # distance between two stations along an edge
VERBS = ("status", "start", "inspect", "scan", "patrol", "todo", "shift", "around", "floor", "bin", "pick", "drop", "place",
         "into", "stow", "align", "view", "point", "press", "goto", "turn", "drive", "home", "park", "stand", "site", "door", "back", "check", "search", "approach",
         "survey", "go", "down", "squeeze", "mark", "here", "front", "hover", "thing", "near", "grip", "wall", "gather", "handover", "stops", "nogo", "charge")
LOOK_OUT = L.BASE_FRONT_P + STANDOFF + WAIST_O     # turning centre to the table edge at the looking distance
REACH_TXT = {"here": "WITHIN REACH HERE", "next": "later on this side", "side": "from another side", "far": "far side or middle"}
TILTS = (0.0, 0.25, 0.5, 0.75)
# a bottle held by its BODY from the side, mouth up (operator 2026-11-20): fingers about level pointing forward, the jaws
# close left-right, the fingertips end a little past the bottle's axis
SIDE_PAST = 0.025            # fingertips this far beyond the bottle's axis at the grasp
SIDE_BACK = 0.11             # the pre-grasp pose is this far back along the approach
SIDE_X = 0.535               # where the robot likes the bottle: this far ahead of the waist axis (the hands at INIT end at 0.41)
JAW_COL = {"left": -6.0, "right": 0.0}
SIDE_DIA = 0.072             # what a 55-58 mm bottle looks like across in the wrist picture at the row of the upper red cross: MEASURED 2026-11-20, about 200 columns at the right 11 cm stand-off in both grasps that held (the edges seen there are the nearer, higher wall of the bottle)
SIDE_PITCH = (0.25, 0.15, 0.35)   # fingers this much below level (rad): level fingers put the wrist too near the table top
# a bottle LYING on the table = the empty one (operator 2026-11-26): "倒着的瓶子也是抓瓶身，最后保证瓶口冲上然后丢垃圾桶"
LYING_X = 0.41               # where the robot likes the lying bottle's middle: ahead of the waist axis. Offline 2026-11-26
                             # (dev/lying_probe3.py, lying_probe5.py): postures from above exist at 0.40-0.45, 0.20-0.26 to the
                             # side, hardly any at 0.50 and beyond;
                             # the low parts of a hand at INIT (6-7 cm over the table) end at x 0.335, the bottle is 5.5 cm
LYING_Z = 0.012              # fingertips this far above the table at the grasp: below the bottle's widest line (2.7 cm)
LYING_TOP = 0.05             # the ridge of a lying bottle the wrist camera looks at, above the table
LYING_LIFTS = (74.0, 154.0, 0.0)      # body heights tried for the grasp from above, mm above the working lift (496 here: 570, 650, 496; the working lift itself serves few directions)
# a NEW bottle out of the carton (operator 2026-11-24): the right hand pinches it below the cap from above, the body lift
# does the straight down / straight up, then the left hand takes the body from the side (handover)
CAP_GRIP = 0.035             # fingertips this far below the cap's top at the pinch
CAP_OPEN = 46.0              # mm the jaws are open over the packed caps (cap 30 mm; the next cap's edge is 45 mm from this one's middle)
CAP_X = 0.42                 # where the robot wants the cap: this far ahead of the waist axis
CAP_TIP_Z = -0.12            # fingertip height in P at the pinch (the lift is set to suit)
CAP_ABOVE = 0.11             # the hand looks from this far above the grasp; the lift then goes down by it
CAP_OUT = 0.23               # the lift raises the bottle by this much out of the carton (bottle 17.5 cm)
# the fingers lean this far forward from the vertical, AT THE PINCH AND UNTIL THE LEFT HAND HAS THE BOTTLE: with the same lean
# the bottle hangs upright whether or not it turns in the jaws. COMPUTED 2026-11-24 (dev/t_handover*.py): fingers straight
# down exist only 0.34-0.42 m ahead and 0.16-0.28 m below the pelvis, where no left side hold fits beside the right arm;
# at 34 deg the pinch has postures 0.36-0.52 m ahead, 0.05-0.20 m below the pelvis.
CAP_TILTS = (0.60, 0.52, 0.68)
NEW_BOTTLE_H = 0.175
# hand-over points tried in this order: (x, y, z) of the holding (right) hand's fingertips in P. COMPUTED 2026-11-24
# (dev/t_handover11.py): 0.44-0.50 m ahead in front of the body's middle the left side hold has postures for every approach
# from -17 to -52 deg - once the right FINGERTIP spheres are left out of the collision test (see _ho_plan)
HO_PTS = [(0.46, 0.03, -0.06), (0.46, 0.0, -0.06), (0.46, 0.06, -0.06), (0.44, 0.0, -0.09), (0.50, 0.0, -0.05), (0.48, 0.03, -0.08), (0.42, 0.04, -0.10)]
HO_DZL = (0.075, 0.09, 0.06) # the left jaws this far below the right fingertips (0.075 = 6.5 cm above the bottle's bottom; its wrist camera then ends below the right fingertips)
HO_PITCH = (0.25, 0.35, 0.18)
HO_APPROACH = (-0.45, -0.3, -0.6, -0.9, -0.15)
HO_PHI = (0.0, 0.5, 1.0)     # the right hand may turn about the vertical (the lean stays): direction its fingers lean toward
HO_RSEEDS = ([-1.02, -0.75, 1.26, 0.01, 0.95, 0.61, 0.29], [-1.15, -0.16, 1.16, 0.35, -1.09, -0.54, 1.08])
HO_LSEEDS = ([-0.03, 0.07, 0.04, 0.37, 0.14, -0.09, -0.76], [-0.3, 0.39, -0.43, 0.71, -0.32, -0.35, -0.85])
HO_KEEP = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12]      # rows of Arms.spheres without the three fingertip spheres (see _ho_plan)
WRIST_SAFE = (1.70, 0.66, 1.15)   # wrist roll / pitch / yaw (rad) the carton pinch and the hand-over stay inside (see _free_arms)
HO_UP = 0.08                 # the right hand leaves straight up by this (the cap ends 3.5 cm above its fingertips)
REST = {"left": [0.075, -0.005, 0.015, 1.404, 0.010, 0.053, -0.003],        # arms hanging (read back released, 2026-11-19);
        "right": [0.032, -0.005, -0.007, 1.459, -0.001, 0.044, 0.010]}     # the controller's own rest pose is used when it gives one
NAME_CN = {"bottle_lying": "倒着的水瓶", "bottle": "水瓶", "pen_holder": "笔筒", "tissue_box": "纸巾盒", "paper_flat": "册子/纸张", "remote": "遥控器",
           "marker": "笔", "paper": "纸团", "small_thing": "小杂物", "strip": "长条", "thing": "物体", "tall_thing": "立着的物体"}


def R2(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def wrap(a, period=2 * math.pi):
    return (a + period / 2) % period - period / 2


# ---- gather near2 (2026-11-27): a stack's near end pushed back onto the table by one hand from outside the edge
# ---- defaults found by the offline sweep of 2026-11-27 (its output file, not shipped). Site / robot numbers only.
# Two hand shapes have the whole action; NEITHER is the one first asked for (fingers plumb, camera outward, wrist free):
#   "back"  the BACK of the open fingers faces the table, wrist camera toward the robot's body. Fingers lean 20 deg.
#           Wrist inside 70 % of WRIST_SAFE; a shoulder joint rides on the end of its planning range.
#           AGAINST the standing rule "wrist camera never toward the body" (operator 2026-11-24, pen) - his OK first.
#   "palm"  the camera side of the fingers faces the table (camera outward, over the table). Needs a 40 deg lean: two
#           wrist joints sit ON the 85 % bound all the way, and a face leaning 40 deg is a ramp for a paper edge.
NEAR2 = {"back": {"cam": -1.0, "d": 0.40, "tilts": (20.0, 30.0, 10.0)},
         "palm": {"cam": 1.0, "d": 0.45, "tilts": (40.0,)}}
NEAR2_LIFT_UP = 100.0     # mm above the site's work lift (= the walking height): lower, the fingers-down hand has no free wrist
NEAR2_WAIST = 0.40        # rad the waist turns toward the working hand's far side when the centre line is too near the middle
NEAR2_FRAC = (0.70, 0.85, 1.0)   # wrist joints inside this share of WRIST_SAFE: tried in this order
NEAR2_BODY = list(range(0, 9)) + [12]            # rows of Arms.spheres that must stay out of the table (forearm, gripper body, camera)


def pp_shift(A, side, q, qp, d, own_above=False):
    """the grasp pose q and the pose qp above it, both shifted level by d (m, P frame): the correction `pick go U V` makes from
    the wrist picture. -> (qn, qpn, d_done, note); (None, None, None, reason) when no useful part of d has a posture.
    The grasp pose keeps its attitude within 4 deg, as before. The pose above:
      1. as before - re-solved with the GRASP pose's attitude within 4 deg (a lying bottle, own_above: with its own attitude);
         when this works the result is what it always was;
      2. when that has no posture: the pose above keeps ITS OWN attitude - the hovering hand is shifted, not re-aimed (what
         the lying bottle has always done);
      3. when the whole of d still has no posture: as far along d as there is one (found by halving the interval, to about
         a millimetre), at least 3 mm.
    Not for a lying bottle: a result whose two poses are more than 0.9 rad apart in a joint is not taken - the rule of the plan
    (2026-11-23: a pose above in another arm posture made the 9 cm descent a 1.8 rad swing). Until now a correction was not
    checked for it; offline the old rule gave such a pair for some steps of 5-6 cm near the end of the reach.
    WHY (2026-12-01; offline, the remote grasp of 2026-11-30 19:41 rebuilt - the script is not part of the package, the wrist
    angles it gives are the ones the robot printed): the pose above is planned with the ik default of 6 deg and came out
    4.5 deg off the grasp attitude (wrist roll and pitch on their caps). The correction then asked for 4 deg and refused ANY
    step, one of 0 mm included - "off by 2 mm, 5 / 1 deg", twice that evening; the agent had to pick back and start again
    (4 min). Reach had nothing to do with it, and half the step (the first remedy, 11-30 night) is refused just the same."""
    q, qp, d = np.asarray(q, float), np.asarray(qp, float), np.asarray(d, float)[:2]
    T, Tp = A.dex(side, q), A.dex(side, qp)
    X, Y, t0, tp0 = T[:3, 0], T[:3, 1], A.tip(side, q), A.tip(side, qp)
    check = not own_above

    def solve(dd, own):
        qn, why = A.ik(side, t0 + np.r_[dd, 0.0], X, Y, [q], clear=-0.02, pos_tol=0.004, ang_tol=4.0, fixed_sign=True)
        if qn is None:
            return None, None, "grasp pose: %s" % (why,)
        if own:
            qpn, why = A.ik(side, tp0 + np.r_[dd, 0.0], Tp[:3, 0], Tp[:3, 1], [qp], clear=0.0, pos_tol=0.004, ang_tol=4.0, fixed_sign=True)
        else:
            qpn, why = A.ik(side, t0 + np.r_[dd, 0.0] + np.array([0, 0, PRE_UP]), X, Y, [qp, qn], clear=0.0, pos_tol=0.004, ang_tol=4.0, fixed_sign=True)
        if qpn is None:
            return None, None, "pose above: %s" % (why,)
        if check and float(np.abs(qpn - qn).max()) > 0.9:
            return None, None, "the pose above would be in a different arm posture than the grasp (%.1f rad apart)" % float(np.abs(qpn - qn).max())
        return qn, qpn, ""

    qn, qpn, why1 = solve(d, bool(own_above))               # 1. as it always was
    if qn is not None:
        return qn, qpn, d.copy(), ""
    if not own_above:
        qn, qpn, why = solve(d, True)                       # 2. the hovering hand shifted with its own attitude
        if qn is not None:
            print("  correction: the pose above keeps its own attitude (re-aimed to the grasp attitude there is none: %s)" % why1, flush=True)
            return qn, qpn, d.copy(), ""
    full = float(np.linalg.norm(d))                         # 3. as far along d as a posture exists
    lo, hi, best = 0.0, full, None
    for _ in range(6):
        mid = 0.5 * (lo + hi)
        qn, qpn, why = solve(d * (mid / full), True) if full > 1e-6 else (None, None, "")
        if qn is not None:
            lo, best = mid, (qn, qpn)
        else:
            hi = mid
    if best is None or lo < 0.003:
        return None, None, None, why1
    rest = d * (1.0 - lo / full)
    return best[0], best[1], d * (lo / full), " (ONLY %.0f of the %.0f mm asked - further there is no posture: %+.0f mm ahead / %+.0f mm left are still missing)" % (
        lo * 1000, full * 1000, rest[0] * 1000, rest[1] * 1000)


def near2_arms(cal, waist, frac=1.0):
    """arm geometry for the push from outside the edge: NO table in it (Arms' own table test refuses anything below the
    table top past the edge with one margin for all spheres; here the fingers go 1 cm below the top right at the edge -
    the table is tested by near2_table_gap instead), wrist joints inside frac * WRIST_SAFE (as mr.py _free_arms does)."""
    A = mrarm.Arms(cal, None, None, waist)
    for s_ in ("left", "right"):
        for k, lim in zip((4, 5, 6), WRIST_SAFE):
            A.lo[s_][k] = max(A.lo[s_][k], -lim * frac)
            A.hi[s_][k] = min(A.hi[s_][k], lim * frac)
    return A


def near2_table_gap(A, s, q, d, tz, rows=NEAR2_BODY):
    """smallest distance (m, negative = inside) between the listed model spheres and the table solid {x > d, z < tz}"""
    S = A.spheres(s, q)[rows]
    dx, dz = d - S[:, 0], S[:, 2] - tz                     # + = in front of the edge / above the top
    out = np.sqrt(np.maximum(dx, 0) ** 2 + np.maximum(dz, 0) ** 2)
    ins = (dx <= 0) & (dz <= 0)
    out = np.where(ins, -np.minimum(-dx, -dz), out)
    return float((out - S[:, 3]).min())


def _near2_line(A, s, p0, p1, q0, dn, Y, other, step):
    """joint poses along the straight fingertip line p0 -> p1, attitude kept (mr.py _g_line without the table)"""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    qs, q = [], np.asarray(q0, float)
    n = max(1, int(round(float(np.linalg.norm(p1 - p0)) / step)))
    for j in range(1, n + 1):
        p = p0 + (p1 - p0) * j / n
        qn, why = A.ik(s, p, dn, Y, [q], clear=0.0, other=other, pos_tol=0.005, ang_tol=6.0, fixed_sign=True)
        if qn is None:
            raise Fail("%s hand cannot follow the straight line at x %.3f y %+.3f z %+.3f (%s)" % (s, p[0], p[1], p[2], why))
        qs.append(qn); q = qn
    return qs


def near2_plan(A, s, d, tz, cy, x_from, tilt, mode="spread", cam=1.0, low=0.010, past=0.015, inn=0.0, z_in=0.002,
               up=PRE_UP, back=0.03, other=None, seeds=None):
    """every pose of the push by hand `s`.
      d, tz        table edge ahead of the waist axis / table top height, both in P (site numbers)
      cy           the near end's centre line (y in P) - from the picture
      x_from       where the fingertips come down: outside the near end as it lies now - from the picture
      tilt         rad, fingers lean from the vertical with the tips leading toward the table
      mode         "spread" = jaws open, the two fingers side by side (closing axis left-right): a 66 mm wide front
                   "inline" = jaws shut, closing axis front-back: one finger behind the other, a front one finger wide
      cam          spread: +1 wrist camera on the table's side (away from the body), -1 toward the body
                   inline: +1 wrist camera toward the robot's outside, -1 toward its middle
      low          fingertips this far BELOW the table top during the push
      past         the push is commanded this far past the edge (the arm's reach is off by 7-13 mm; the contact stops it)
      inn          > 0: afterwards the hand rises to z_in above the table and pushes this far in from the edge
    Returns a dict of pose lists (down / push / out / up, and hop / in / in_up when inn > 0) and numbers."""
    sgn = 1.0 if s == "left" else -1.0
    dn = np.array([math.sin(tilt), 0.0, -math.cos(tilt)])
    if mode == "spread":
        cd, zd = np.array([0.0, 1.0, 0.0]), cam * np.array([math.cos(tilt), 0.0, math.sin(tilt)])     # the hand's camera side: toward the table when the fingers hang, UP when they point forward
    else:
        cd, zd = np.array([1.0, 0.0, 0.0]), np.array([0.0, sgn * cam, 0.0])
    zp = tz - low
    pA, pB, pC = np.array([x_from, cy, tz + up]), np.array([x_from, cy, zp]), np.array([d + past, cy, zp])
    sd = [np.asarray(v, float) for v in (seeds or [])] + [np.array(mrarm.INIT[s], float)] + A.seeds(s, pB, dn, cd, n=4)
    q0, why = A.ik(s, pB, dn, cd, sd, clear=0.0, other=other, pos_tol=0.004, ang_tol=5.0, zdir=zd)
    if q0 is None:
        raise Fail("%s hand has no posture in front of the edge at x %.3f y %+.3f, %.0f mm below the table top, lean %.0f deg (%s)" % (
            s, x_from, cy, low * 1000, math.degrees(tilt), why))
    Y = A.dex(s, q0)[:3, 1]
    R = {"side": s, "dn": dn, "Y": Y, "q0": q0, "tilt": tilt, "mode": mode, "cam": cam, "pA": pA, "pB": pB, "pC": pC}
    R["rise"] = _near2_line(A, s, pB, pA, q0, dn, Y, other, 0.02)             # planned upward from the working pose; driven in reverse
    R["down"] = R["rise"][-2::-1] + [q0]
    R["push"] = _near2_line(A, s, pB, pC, q0, dn, Y, other, 0.005)            # 5 mm steps: the steps that are sent
    # the ways out must exist from wherever the contact stops the push: checked from its end and from its start
    R["out"] = _near2_line(A, s, pC, pC - np.array([back, 0, 0]), R["push"][-1], dn, Y, other, 0.01)
    R["up"] = _near2_line(A, s, pC - np.array([back, 0, 0]), pC + np.array([-back, 0, low + up]), R["out"][-1], dn, Y, other, 0.02)
    if inn > 0.0:
        pH = np.array([d - back, cy, tz + z_in])
        R["hop"] = _near2_line(A, s, pC - np.array([back, 0, 0]), pH, R["out"][-1], dn, Y, other, 0.006)
        R["in"] = _near2_line(A, s, pH, np.array([d + inn, cy, tz + z_in]), R["hop"][-1], dn, Y, other, 0.005)
        R["in_up"] = _near2_line(A, s, np.array([d + inn, cy, tz + z_in]), np.array([d + inn, cy, tz + up]), R["in"][-1], dn, Y, other, 0.02)
    # ---- numbers
    seq = [R["rise"][-1]] + R["down"] + R["push"] + R["out"] + R["up"]
    if inn > 0.0:
        seq = seq + R["hop"] + R["in"] + R["in_up"]
    Q = np.array(seq)
    R["wrist"] = [float(np.abs(Q[:, 4 + i]).max()) for i in range(3)]
    R["wrist_pct"] = [100.0 * R["wrist"][i] / WRIST_SAFE[i] for i in range(3)]
    R["wrist_rng"] = [(float(Q[:, 4 + i].min()), float(Q[:, 4 + i].max())) for i in range(3)]
    R["step"] = float(np.abs(np.diff(Q, axis=0)).max())
    R["step_push"] = float(np.abs(np.diff(np.array([q0] + R["push"]), axis=0)).max())
    lim = np.minimum(Q - A.lo[s], A.hi[s] - Q)[:, :4]
    R["lim4"] = float(lim.min()); R["lim4_j"] = int(np.unravel_index(int(lim.argmin()), lim.shape)[1])
    R["table_gap"] = min(near2_table_gap(A, s, q, d, tz) for q in seq)
    R["far"] = float(np.abs(R["rise"][-1] - np.array(mrarm.INIT[s])).max())
    T = A.dex(s, q0)
    R["face_off"] = math.degrees(math.asin(max(-1.0, min(1.0, float(T[2, 1])))))      # closing axis out of level (spread: one fingertip lower)
    S = np.array([A.spheres(s, q) for q in seq])
    R["elbow"] = S[:, 0, :3][int(np.argmax(np.abs(S[:, 0, 1])))]         # the elbow where it is furthest out sideways
    R["y_out"] = float((sgn * S[:, :, 1] + S[:, :, 3]).max())            # the arm's outermost point, toward its own side
    R["z_low"] = float((S[:, :, 2] - S[:, :, 3]).min())                  # lowest model sphere (P)
    Sw = S.reshape(-1, 4)
    T_ = mrarm.TORSO
    c, s_ = math.cos(A.waist), math.sin(A.waist)
    xw, yw = c * Sw[:, 0] + s_ * Sw[:, 1], -s_ * Sw[:, 0] + c * Sw[:, 1]
    dd = np.sqrt(np.maximum(np.maximum(T_["x0"] - xw, xw - T_["x1"]), 0) ** 2 + np.maximum(np.abs(yw) - T_["y"], 0) ** 2 +
                 np.maximum(np.maximum(T_["z0"] - Sw[:, 2], Sw[:, 2] - T_["z1"]), 0) ** 2) - Sw[:, 3]
    R["torso_gap"] = float(dd.min())
    if other is not None:
        R["other_gap"] = float((np.linalg.norm(Sw[:, None, :3] - other[None, :, :3], axis=2) - Sw[:, None, 3] - other[None, :, 3]).min())
    return R


class Task:
    def __init__(self):
        if os.environ.get("MR_DRY") == "1":
            L.STATE = L.DIR + "/state_dry.json"
            if (os.environ.get("MR_DRY_KEEP") != "1" or not os.path.exists(L.STATE)) and os.path.exists(L.DIR + "/state.json"):   # 2026-11-23: a stale dry copy planned against an old point
                L.jsave(L.jload(L.DIR + "/state.json"), L.STATE)
        self.b = L.Bot()
        self.st = self.b.st
        self.b.rear_check = self._rear_room

    # ------------------------------------------------------------ frames
    def pose(self):
        o = self.b.state()["odom"]
        return np.array(o[:2], float), float(o[2])

    def P2W(self, xy):
        o, a = self.pose()
        return R2(a) @ (np.asarray(xy, float)[:2] + np.array([WAIST_O, 0.0])) + o

    def W2P(self, xy):
        o, a = self.pose()
        return R2(-a) @ (np.asarray(xy, float)[:2] - o) - np.array([WAIST_O, 0.0])

    def yawW2P(self, yaw):
        return wrap(yaw - self.pose()[1], math.pi)

    # ------------------------------------------------------------ the table as last seen
    def edges(self):
        """edges of the last scan in the present P frame: list of (dist, yaw_err, n_P, p0_P, p1_P), nearest-facing first.
        dist = distance of the waist axis from the edge line, yaw_err = turn (+ left) that squares the robot to it."""
        sc = self.st.get("scan") or {}
        out = []
        _, a = self.pose()
        es = sc.get("edges") or []
        if not es and ((self.st.get("map") or {}).get("table") or {}).get("corners"):
            es = self._map_edges()                           # no look at the table yet: the lidar map still knows where it is
        for e in es:
            n = R2(-a) @ np.array(e["n"]); p0, p1 = self.W2P(e["p0"]), self.W2P(e["p1"])
            out.append((float(-(n @ p0)), float(math.atan2(-n[1], -n[0])), n, p0, p1))
        out.sort(key=lambda t: t[2][0])                     # most negative n_x = the edge the robot faces
        return out

    def _map_edges(self):
        """the table edges of the lidar map in the odometry frame, as a scan stores them (n points out of the table)"""
        cw = [self.P2W(self.m2p(c)) for c in self.st["map"]["table"]["corners"]]
        cen = np.mean(cw, axis=0)
        out = []
        for i in range(len(cw)):
            p0, p1 = cw[i], cw[(i + 1) % len(cw)]
            t = (p1 - p0) / max(1e-9, float(np.linalg.norm(p1 - p0)))
            n = np.array([t[1], -t[0]])
            if n @ ((p0 + p1) / 2 - cen) < 0:
                n = -n
            out.append({"p0": p0.tolist(), "p1": p1.tolist(), "n": n.tolist(), "length": float(np.linalg.norm(p1 - p0))})
        return out

    def _really_ahead(self, e):
        """is this edge one the robot stands in front of? It must be on the edge's outer side, and its forward axis must
        cross the edge itself (30 cm of grace at the ends), not the extension of its line. MEASURED 2026-11-20: without
        this the west edge's line was taken for the edge ahead from north of the table (d = -1.69 m)."""
        d, yerr, n, p0, p1 = e
        if d <= 0.0:
            return False
        t = np.asarray(p1, float) - np.asarray(p0, float)
        ln = float(np.linalg.norm(t))
        if ln < 1e-6 or abs(t[1]) < 1e-6:
            return False
        s = -float(p0[1]) / float(t[1])
        return -0.30 / ln <= s <= 1.0 + 0.30 / ln and float(p0[0] + s * t[0]) > 0.0

    def _rear_room(self, m):
        """before ANY reverse: is the strip the body sweeps free? The stored map along it, and what the lidar sees behind
        now (close behind and low down the body hides the floor from the lidar - that part is the map's). Returns the
        reverse allowed (negative metres, never more than asked); ends the verb when there is no room at all."""
        import mrmap
        want = abs(float(m))
        free, why = want, ""
        try:
            pb = mrmap._scan(0.8)
            q = pb[(pb[:, 2] > 0.03) & (pb[:, 2] < 1.3) & (np.abs(pb[:, 1]) < 0.30) & (pb[:, 0] < -0.31) & (pb[:, 0] > -(want + 0.303 + 0.15))]
            if len(q) >= 3:
                near = float(np.sort(-q[:, 0])[2]) - 0.303
                if near - 0.10 < free:
                    free, why = near - 0.10, "the lidar sees something %.2f m behind the body" % near
        except Exception as e:  # noqa: BLE001
            print("  rear look failed (%s)" % str(e)[:80], flush=True)
        if self.st.get("map"):
            try:
                p = self.mpose()
                u = np.array([math.cos(p[2]), math.sin(p[2])])
                ok, far, pt = mrmap.path_free(p[:2], (np.array(p[:2]) - u * (want + 0.303 + 0.10)).tolist(), 0.28, L.DATA)
                if not ok and far - 0.303 - 0.10 < free:
                    free, why = far - 0.303 - 0.10, "the map has something at (%.2f, %+.2f), %.2f m behind the body" % (pt[0], pt[1], far - 0.303)
            except Exception as e:  # noqa: BLE001
                print("  rear map check failed (%s)" % str(e)[:80], flush=True)
        if free < want - 0.005:
            if free < 0.03:
                raise Fail("no room to back off %.2f m: %s" % (want, why))
            print("  reverse shortened from %.2f to %.2f m: %s" % (want, free, why), flush=True)
            return -free
        return -want

    def facing(self):
        ed = [e for e in self.edges() if self._really_ahead(e)]
        if not ed or ed[0][2][0] > -0.7:
            raise Fail("no table edge in front in the last scan - run scan")
        return ed[0]

    def where(self, xy, size, yaw):
        """can the hands get at a thing at xy (P) once the robot stands at the table here? -> (tag, detail).
        here = yes; next = same side but beyond the hands (a later station); side = from a side edge that is in view;
        far = too far in from every edge seen so far."""
        ed = self.edges()
        if not ed or ed[0][2][0] > -0.7:
            return "here", ""
        d, yerr, n, p0, p1 = ed[0]
        xy = np.asarray(xy, float)
        half = 0.5 * min(size)
        t = np.array([n[1], -n[0]])                        # along the edge, + = to the robot's left
        lim = REACH_IN
        if max(size) > 0.08 and min(size) < 0.06 and abs(math.cos(yaw) * t[0] + math.sin(yaw) * t[1]) > 0.85:
            lim = REACH_PAR
        depth = float(n @ p0 - n @ xy) - half
        lat = float(t @ xy)
        if depth <= lim:
            if abs(lat) <= REACH_LAT:
                return "here", "left hand" if lat >= 0 else "right hand"
            return "next", "%.1f m to the %s" % (abs(lat), "left" if lat > 0 else "right")
        for e in ed[1:]:
            if float(e[2] @ e[3] - e[2] @ xy) - half <= lim:
                return "side", "the %s side of the table" % ("left" if e[2][1] > 0 else "right")
        return "far", "%.0f cm in from this edge" % (depth * 100)

    def look(self, p, y):
        """turn the head for a picture (not a measurement)"""
        b = self.b
        if b.dry:
            return
        b.move(T=0.8, tol=0.1, head=[float(p), float(y)])
        time.sleep(0.6)

    def way(self, tag, sg):
        """two pictures while the robot is between stations: straight ahead, and to the side away from the table.
        This is how the bin, the TV, the light switch and the door get found without a separate search."""
        b = self.b
        if b.dry:
            return
        self.look(0.12, 0.0); b.peek(tag + "_ahead", src="head")
        self.look(0.12, sg * 1.3); b.peek(tag + "_out", src="head")
        b.c.move(T=0.8, wait=False, head=[0.42, 0.0])

    def arms(self):
        try:
            e = self.facing()[0]
        except Fail:
            e = None
        return self._ws(mrarm.Arms(self.b.cal, self.b.table_z(), e, self.b.waist))

    def _ws(self, A):
        """with self.wrist_safe set (pen / remote grasp from above, pen into the cup): the three wrist joints stay inside
        WRIST_SAFE (2026-11-24: a posture at the combined wrist limits tripped motor 28 and the wrist camera cable tore)"""
        if getattr(self, "wrist_safe", False):
            for s_ in ("left", "right"):
                for k, lim in zip((4, 5, 6), WRIST_SAFE):
                    A.lo[s_][k] = max(A.lo[s_][k], -lim)
                    A.hi[s_][k] = min(A.hi[s_][k], lim)
        return A

    def _feel_down(self, A, side, q, qp, lowest=0.024):
        """the last 3 cm of a grasp from above in 8 mm steps, each settled before the tracking error is read and compared
        with the error in free air (the way `gather` feels the table; the error DURING a descent is lag, not contact).
        Goes at most `lowest` below the asked height. Returns "contact" or None."""
        b = self.b
        q, qp = np.asarray(q, float), np.asarray(qp, float)
        T = A.dex(side, q)
        X, Y = T[:3, 0], T[:3, 1]
        p_end = A.tip(side, q)
        tz = b.table_z()
        qk = qp + (q - qp) * (1.0 - 0.032 / PRE_UP)
        b.move(T=0.9, **{side: qk})
        time.sleep(0.3)
        e0 = float(np.abs(b.q(side) - qk).max())
        r = None
        for k in range(4, -int(round(lowest / 0.008)), -1):
            pn = p_end + np.array([0, 0, 0.008 * (k - 1)])
            qn, wy = A.ik(side, pn, X, Y, [qk], clear=-0.07, pos_tol=0.005, ang_tol=6.0, fixed_sign=True)
            if qn is None:
                print("  %s hand: no posture %.0f mm above the table (%s)" % (side, (pn[2] - tz) * 1000, wy), flush=True)
                break
            if b.move(T=0.35, contact=0.12, tol=0.12, **{side: qn}) == "contact":
                r = "contact"
                break
            qk = qn
            time.sleep(0.3)
            e = float(np.abs(b.q(side) - qn).max())
            e0 = min(e0, e)
            print("  %s hand at %+.0f mm above the table as set: settled error %.3f rad (free air %.3f)" % (side, (pn[2] - tz) * 1000, e, e0), flush=True)
            if e > e0 + 0.012:
                r = "contact"
                break
        return r

    def obj(self, i):
        sc = self.st.get("scan") or {}
        if str(i) == "pp":
            # a long flat thing given by the last two points (remote, pen, brochure): first point = the end to hold
            pts = self.st.get("points") or []
            if len(pts) < 2:
                raise Fail("pp needs two points: view, point U V 0 on one end, point U V 0 on the other end")
            e, f = self.W2P(pts[-2]["w"]), self.W2P(pts[-1]["w"])
            Lpp = float(np.linalg.norm(f - e))
            if not 0.06 < Lpp < 0.40:
                raise Fail("the two points are %.0f mm apart - not one long thing" % (Lpp * 1000))
            return {"id": 0, "xy": ((e + f) / 2).tolist(), "yaw": math.atan2(f[1] - e[1], f[0] - e[0]), "size": [Lpp, 0.05], "h": 0.02, "tall": False,
                    "guess": "remote", "top_h": 0.02, "pp_e": e.tolist(), "pp_u": ((f - e) / Lpp).tolist()}
        if str(i) == "p":
            # the thing the agent pointed at (view + point U V): an upright thing whose top is that point, or a small
            # flat thing lying there
            pt = self.st.get("point")
            if not pt:
                raise Fail("no point measured - view, then point U V")
            hh = pt["z_floor"] - self.st["site"]["table_h"]
            xy = self.W2P(pt["w"]).tolist()
            return {"id": 0, "xy": xy, "yaw": 0.0, "size": [0.05, 0.04], "h": max(0.0, hh), "tall": hh > 0.05, "guess": "bottle" if hh > 0.11 else "small_thing",
                    "top": xy + [self.b.table_z() + hh], "top_h": max(0.0, hh)}
        for o in sc.get("objects", []):
            if o["id"] == int(i):
                d = dict(o)
                d["xy"] = self.W2P(o["w"]).tolist(); d["yaw"] = self.yawW2P(o["yaw_w"])
                if o.get("narrow_w") is not None:
                    d["cap"] = self.W2P(o["narrow_w"]).tolist()
                if o.get("top_w") is not None:
                    d["top"] = self.W2P(o["top_w"][:2]).tolist() + [self.b.table_z() + o["top_h"]]
                return d
        raise Fail(f"object {i} is not in the last scan")

    def gone(self, i):
        sc = self.st.get("scan") or {}
        if str(i) not in ("p", "pp"):
            sc["objects"] = [o for o in sc.get("objects", []) if o["id"] != int(i)]

    # ------------------------------------------------------------ base
    def backoff(self, dist):
        """reverse until the faced table edge is `dist` ahead of the waist axis (no-op when already further)"""
        try:
            d = self.facing()[0]
        except Fail:
            return 0.0
        if d < dist - 0.01:
            if not self.b.arms_hanging():                   # hanging arms stay down for the walk that follows
                self.arms_home()
            return self.b.drive(-min(dist - d, 0.8))        # never a long reverse: the table edge is at most this near
        return 0.0

    def _map_square(self):
        """the turn (+ left) that squares the robot to the table edge it faces, from the lidar map: the table is 2 m and
        more long, so its direction is known to a fraction of a degree - better than the piece of edge the camera
        sees (MEASURED 2026-11-20: the camera said -0.052 rad where the robot stood within 0.02)."""
        tab = (self.st.get("map") or {}).get("table")
        if not tab or not tab.get("corners") or not self._table_ahead():
            return None
        try:
            p = self.mpose(fresh=not self.b.dry)
        except BaseException:  # noqa: BLE001
            return None
        c = np.array(tab["corners"], float)
        cen = c.mean(0)
        best = None
        for i in range(len(c)):
            a, b_ = c[i], c[(i + 1) % len(c)]
            mid = (a + b_) / 2
            out = mid - cen
            t = (b_ - a) / max(1e-9, float(np.linalg.norm(b_ - a)))
            nrm = np.array([t[1], -t[0]])
            if nrm @ out < 0:
                nrm = -nrm
            if (np.array(p[:2]) - mid) @ nrm <= 0:          # the robot is not on the outer side of this edge
                continue
            e = wrap(math.atan2(-nrm[1], -nrm[0]) - p[2])
            if best is None or abs(e) < abs(best):
                best = e
        return None if best is None or abs(best) > 0.5 else float(best)

    def dock(self, keep=None, at=None):
        """square up to the faced edge and drive in until the base front is `gap` from it. Tall things standing where
        the hands at INIT would arrive keep the robot further out (printed). keep = [(world xy, x_min)]: points that
        must end at least x_min ahead of the waist axis (the bottle a side grasp is about to take)."""
        self.facing()
        self.arms_home()                                    # from the walking posture: up before going in over the table
        d, yerr, n, p0, p1 = self.facing()
        ym = self._map_square()
        if ym is not None:
            print("  square to the table: %+.3f rad by the lidar map (the camera's piece of edge says %+.3f)" % (ym, yerr), flush=True)
            yerr = ym
        gap = float(self.st["site"]["gap"])
        want = L.BASE_FRONT_P + gap
        blk = None
        for o in (self.st.get("scan") or {}).get("objects", []):
            p = self.W2P(o["w"])
            if p[0] - d < -0.03:                            # not over the table at all (a stereo ghost, a chair): not a reason
                continue
            # the hands at INIT travel 6.5 cm above the top, out to 0.31 m either side, and sag a centimetre: everything
            # over 4 cm that reaches into that band counts (MEASURED 2026-11-20: a bottle registered at y 0.335 slipped
            # past the old 0.34 band and was knocked over)
            if o["h"] > 0.04 and abs(p[1]) - 0.5 * max(o["size"]) < 0.38 and p[0] - 0.5 * max(o["size"]) - d < HAND_REACH - want + 0.05:
                need = HAND_REACH + 0.04 - (p[0] - d) + 0.5 * max(o["size"])
                if need > want:
                    want, blk = need, o["id"]
        for wxy, xmin in (keep or []):
            need = float(xmin) - (self.W2P(wxy)[0] - d)
            if need > want:
                want, blk = need, "p"
        if at is not None:                                  # 2026-11-26 night: `near p X` - the pointed thing X ahead, whatever `site gap` says
            need = max(L.BASE_FRONT_P - 0.03, float(at[1]) - (self.W2P(at[0])[0] - d))
            if blk is None or need > want:
                want = need
        if abs(d - want) < 0.012 and abs(yerr) < 0.02:
            return f"already at the table (edge {d:.2f} m ahead)"
        self.arms_home()
        if abs(yerr) > 0.015:
            self.b.turn(yerr)
            d = self.facing()[0]
        self.b.drive(d - want)
        d = self.facing()[0]
        self.st["docked"] = True
        if blk == "p":
            return f"edge {d:.2f} m ahead (stopped where the pointed thing is at the side-grasp distance)"
        return f"edge {d:.2f} m ahead" + (f" (kept back: tall thing #{blk} stands where the hands arrive - take it first)" if blk else "")

    def arms_carry(self):
        """arms to INIT joints (a held thing stays in the hand), waist straight - the posture for lift / base moves"""
        self.arms_home()

    def _edge_clear(self):
        """the hands pass through the space in front of the body on their way up or down: the faced table edge must
        be beyond their reach"""
        try:
            d = self.facing()[0]
        except Fail:
            return
        if d < HAND_REACH + 0.05:
            self.b.drive(-(HAND_REACH + 0.07 - d))
            self.st["docked"] = False
            if self.facing()[0] < HAND_REACH + 0.02:        # the reverse was cut short (something behind)
                raise Fail("cannot move the arms here: the table edge is %.2f m ahead and there is no room behind to back off" % self.facing()[0])

    def _carry(self, s):
        """the joints a hand travels at: INIT, or - holding a bottle by its body - the pose with the hand where INIT
        has it but turned so that the bottle stands upright (INIT itself rolls the jaws 41 deg)"""
        hd = self.st["hold"].get(s) or {}
        return np.array(hd["carry_q"] if hd.get("carry_q") else mrarm.INIT[s], float)

    def arms_home(self):
        b = self.b
        sides = [s for s in ("left", "right") if float(np.abs(b.q(s) - self._carry(s)).max()) >= 0.08 and (self.st.get("door") or {}).get("hand") != s
                 and s not in (self.st.get("fault_ok") or [])]      # an arm with a known motor fault stays where it froze
        if sides:
            tg = {s: self._carry(s) for s in sides}
            tg.update({"grip_" + s: 0.5 for s in sides if not self.st["hold"].get(s)})
            if b.arms_hanging():                            # coming up from the walking posture
                self._edge_clear()
                b.note("抬起双臂，准备干活", "双臂从下垂抬到初始姿态")
                T0 = 4.0
            else:
                T0 = max(b.arm_T(s, tg[s], speed=0.6, tmin=1.2) for s in sides)
            # 2026-12-03: a raise from a work pose (hand low over the table, a chair beside) meets things the map does
            # not know about. Stop at the FIRST sign of contact. The controller only freezes at ~0.35 rad of tracking
            # error; that night the right wrist was pressed into chair 3's armrest, the freeze came, then motor 27
            # reported 512. 0.08 rad is well above free motion and well below the freeze.
            b.err_peak = 0.0
            if b.move(T=T0, tol=0.06, contact=0.08, **tg) == "contact":
                b.note("抬臂碰到东西", "抬臂途中碰到东西，手臂停在原地，不再往初始姿态走")
                raise Fail("the %s arm met something on its way up (tracking error %.2f rad): the arm stays where it stopped; "
                           "move the base away first (`drive -0.2` away from the chair / table, or `go` to another station), "
                           "then `down` again - do NOT send `down` from here again" % ("+".join(sides), float(getattr(b, "err_peak", 0.0))))
        if abs(b.waist) > 0.03:
            b.move(T=max(1.0, abs(b.waist) / 0.3), waist=[0.0])
        if not self.st.get("tare") and not b.dry and not any(self.st["hold"].values()) and all(b.at_init(s) for s in ("left", "right")):
            self.st["tare"] = {s: v.tolist() for s, v in self._tau(["left", "right"]).items()}      # was taken by `start` when it still raised the arms

    def arms_walk(self):
        """the posture between jobs (operator 2026-11-19: "不干活巡视的时候手臂可以放下来，到干活再用手臂", and a little
        taller): empty hands hang at the sides and the lift goes up to the walking height. A hand that holds
        something stays at INIT (carry)."""
        b = self.b
        if any(self.st["hold"].get(s) for s in ("left", "right")) or (self.st.get("door") or {}).get("hand"):
            return self.arms_home()
        if not b.arms_hanging():
            self.arms_home()                                # via INIT: the reverse of the way up
            self._edge_clear()
            rest = (b.state().get("rest") or {}) if not b.dry else {}
            rest = {s: rest.get(s) or REST[s] for s in ("left", "right")}
            b.note("双臂放下", "走动和巡视时双臂自然下垂，到要干活时再抬起")
            # 2026-12-03: same hard gate on the way down - 12-01 the right hand landed in a chair armrest here.
            b.err_peak = 0.0
            if b.move(T=3.5, tol=0.15, contact=0.12, left=rest["left"], right=rest["right"]) == "contact":
                b.note("放下手臂时碰到东西", "手臂停在半空，不再往下垂")
                raise Fail("a hand met something while hanging down (a chair armrest beside the station? tracking error %.2f rad): "
                           "it stays where it stopped; move the base away first (`drive -0.2`, or `go` to another station), "
                           "then `down` again" % float(getattr(b, "err_peak", 0.0)))
        elif abs(b.waist) > 0.03:
            b.move(T=max(1.0, abs(b.waist) / 0.3), waist=[0.0])
        self.st["docked"] = False
        st = self.st["site"]
        b.lift_to(float(np.clip(st["work_lift"] + st.get("walk_up", 100.0), 0.0, 800.0)))

    def to_work_lift(self):
        want = float(self.st["site"]["work_lift"])
        if abs(self.b.lift_now - want) > 15:
            self.arms_carry()
            self.b.lift_to(want)

    def front(self):
        self.b.need_rec()
        self.b.engage()
        self.b.head_front()
        return "head straight ahead"

    def down(self):
        b = self.b
        b.need_rec()
        b.engage()
        bad = b.faults()
        if bad:                                     # 2026-12-03: never raise / lower the arms on a faulted motor
            raise Fail("MOTOR FAULT %s - nothing is moved; the robot needs a power cycle" % bad)
        if not b.arms_hanging() and not (b.at_init("left") and b.at_init("right")):
            # hands are still at a work pose (low over the table): they sweep up in front of the body on the way to
            # INIT. Back off the table edge first. (2026-12-03's 512 was NOT this leg: `down` had already backed off
            # 0.38 m and the arms were at INIT; the LOWERING leg caught the right elbow on chair 3's armrest - the
            # back-off does not move away from a chair beside the station; that leg is gated by the contact in arms_walk.)
            self._edge_clear()
        self.arms_walk()
        if b.faults():
            raise Fail("MOTOR FAULT %s while putting the arms down - nothing else is moved; the robot needs a power cycle" % b.faults())
        return "arms %s | lift %.0f" % ("down" if b.arms_hanging() or b.dry else "at INIT (a hand holds something)", b.lift_now)

    # ------------------------------------------------------------ planning
    def reach(self, xy, z, yaws, hand=None, clear=0.0):
        """choose hand, waist angle and closing direction for a top-down pose at xy (P). Returns (side, q, tilt, yaw,
        waist). Order: waist as it is, then straight, then turned; the hand on the object's side first."""
        b = self.b
        sides = [hand] if hand else (["left", "right"] if xy[1] >= 0 else ["right", "left"])
        if not hand:
            if self.st.get("bin") and abs(xy[1]) < 0.12:          # in the middle: the hand on the bin's side saves a walk
                sides = ["left", "right"] if self.W2P(self.st["bin"]["w"])[1] >= 0 else ["right", "left"]
            sides = [s for s in sides if not self.st["hold"].get(s)] or sides
        w0 = round(b.waist, 2)
        why = ""
        wt = 0.45 if xy[1] >= 0 else -0.45                    # turning toward the object's side brings it in front
        for w in sorted({w0, 0.0, wt}, key=lambda v: (abs(v - w0) > 0.02, abs(v))):
            A = self._ws(mrarm.Arms(b.cal, b.table_z(), self._edge(), w))
            for s in sides:
                for yaw in yaws:
                    try:
                        q, t = self._top_at(A, s, xy, z, yaw, clear)
                        return s, q, t, yaw, w
                    except Fail as e:
                        why = str(e)
        raise Fail(why or "not reachable")

    def _edge(self):
        try:
            return self.facing()[0]
        except Fail:
            return None

    def _pp_stance(self, A, side, o, inn, z, pen, q, qp, tilt, moves=(0.04, 0.08, 0.12, 0.16, 0.20, 0.24)):
        """after the plan of a grasp from above of a long flat thing (pen, remote): how well does the hand hovering 9 cm above
        meet the grasp attitude here, and would it do better with the robot a few centimetres further along the table edge?
        Advice only: nothing is moved, the grasp goes on as planned. -> (line to print, short text for the result line).
        Grades of a stance, best first: (the hovering pose's attitude differs from the grasp attitude by more than 1 deg,
        that difference, number of wrist joints on a WRIST_SAFE cap in the two poses). A stance where the plan would be
        refused (no posture, or the pose above in another arm posture) does not count.
        The other stances are worked out as the SAME thing lying D to the side in the robot's frame - what the robot would see
        after stepping D the other way along the edge. Dock distance and waist as now; the finger lean the plan chose."""
        b = self.b
        e0, u = np.array(o["pp_e"], float), np.array(o["pp_u"], float)
        cyaw = math.atan2(u[1], u[0]) + math.pi / 2
        u3 = np.r_[u, 0.0]
        oth = "right" if side == "left" else "left"
        other = A.spheres(oth, b.q(oth))
        init = np.array(mrarm.INIT[side], float)
        caps = np.array(WRIST_SAFE, float)

        def ang(va, vb, either=False):
            c = float(va @ vb)
            return math.degrees(math.acos(max(-1.0, min(1.0, abs(c) if either else c))))

        def grade(qa, qb):
            Ta, Tb = A.dex(side, qa), A.dex(side, qb)
            off = max(ang(Ta[:3, 0], Tb[:3, 0]), ang(Ta[:3, 1], Tb[:3, 1], True))
            ncap = int((caps - np.abs(np.asarray(qa, float)[4:7]) < 0.011).sum() + (caps - np.abs(np.asarray(qb, float)[4:7]) < 0.011).sum())
            return (off > 1.0, round(off, 1), ncap)

        def at(dy):
            xy = e0 + u * inn + np.array([0.0, dy])
            perp = np.array([-math.sin(cyaw), math.cos(cyaw)])
            out = xy - R2(A.waist) @ np.array([0.0, 0.20 if side == "left" else -0.20])
            lean = perp if perp @ out >= 0 else -perp
            hand_up = (u3 if float(u3[:2] @ xy) >= 0 else -u3) if pen else -u3
            for sd in ([init], None):
                q_, _ = A.top(side, xy, z, cyaw, tilt=tilt, lean=lean, seeds=sd, clear=-0.02, other=other,
                              ref=init if sd else None, near=1.3 if sd else None, ang_tol=6.0, zdir=hand_up)
                if q_ is not None:
                    break
            if q_ is None:
                return None
            T_ = A.dex(side, q_)
            qp_, _ = A.ik(side, A.tip(side, q_) + np.array([0, 0, PRE_UP]), T_[:3, 0], T_[:3, 1], [q_], clear=0.0, pos_tol=0.006, fixed_sign=True)
            if qp_ is None or float(np.abs(qp_ - q_).max()) > 0.9:
                return None
            return grade(q_, qp_)

        here = grade(q, qp)
        txt_here = "the hand above meets the grasp attitude within %.1f deg, %d wrist joint(s) on a cap" % (here[1], here[2])
        if not here[0]:
            return "  stance: %s - fine here" % txt_here, ""
        best, why = None, here
        for m in moves:                                     # nearest first: the smallest step that is clearly better
            for sgn in (1.0, -1.0):
                g = at(sgn * m)                             # the thing sgn*m further to the robot's LEFT in its frame
                if g is not None and not g[0]:
                    best = (m, sgn, g)
                    break
            if best:
                break
        if best is None:
            return ("  stance: %s - a correction from the wrist picture keeps this difference; no place within %.0f cm along the edge is better" % (
                txt_here, moves[-1] * 100)), ""
        m, sgn, g = best
        way = "RIGHT" if sgn > 0 else "LEFT"                # the thing must end further left in the robot's frame = the robot steps right
        try:                                                # the step as a shift of the MAP position (the heading stays)
            yaw_m = self.mpose()[2]
            a_ = yaw_m + (-math.pi / 2 if sgn > 0 else math.pi / 2)
            go = (" = before the hand goes up: go to the map place `status` shows, shifted by (%+.2f, %+.2f), heading %.0f. With the hand already up:"
                  " pick back, down, then the same go; point the two ends again afterwards") % (m * math.cos(a_), m * math.sin(a_), math.degrees(yaw_m))
        except BaseException:  # noqa: BLE001
            go = ""
        line = "  stance: %s. With the robot %.0f cm further to its %s along the table edge the hand above would meet it within %.1f deg (%d on a cap)%s" % (
            txt_here, m * 100, way, g[1], g[2], go)
        return line, " | STANCE: the hovering hand is %.0f deg off the grasp attitude here; %.0f cm further %s along the edge it would not be (see the `stance:` line) - a correction still works, the grasp as planned too" % (
            here[1], m * 100, way)

    def _top_at(self, A, side, xy, z, close_yaw, clear, seeds=None):
        o = "right" if side == "left" else "left"
        other = A.spheres(o, self.b.q(o))
        sh = np.array([0.0, 0.20 if side == "left" else -0.20])
        out = np.asarray(xy, float) - R2(A.waist) @ sh
        perp = np.array([-math.sin(close_yaw), math.cos(close_yaw)])
        lean = perp if perp @ out >= 0 else -perp
        why = ""
        for t in TILTS:
            q, info = A.top(side, xy, z, close_yaw, tilt=t, lean=lean, seeds=seeds, clear=clear, other=other,
                            ref=None if not seeds else seeds[0], near=None if not seeds else 1.3, ang_tol=getattr(self, "ang_tol", 6.0), zdir=getattr(self, "hand_up", None))
            if q is not None:
                return q, t
            why = info
        raise Fail(f"{side} hand cannot get there ({why})")

    def go_arm(self, side, q, A, speed=0.7, via_up=None, **kw):
        """one calm arm move to q; when the straight joint path is not free, go over a raised pose first"""
        b = self.b
        o = "right" if side == "left" else "left"
        other = A.spheres(o, b.q(o))
        q0 = b.q(side)
        ok, why = A.path(side, q0, q, clear=0.01, other=other)
        if not ok and via_up is not None:
            ok1, _ = A.path(side, q0, via_up, clear=0.01, other=other)
            ok2, _ = A.path(side, via_up, q, clear=0.01, other=other)
            if ok1 and ok2:
                b.move(T=b.arm_T(side, via_up, speed), **{side: via_up})
                ok = True
        if not ok:
            print(f"  note: straight path of the {side} arm is tight ({why}) - going slowly", flush=True)
            speed *= 0.6
        return b.move(T=b.arm_T(side, q, speed), **{side: q}, **kw)

    def turn_waist(self, w):
        b = self.b
        if abs(b.waist - w) > 0.02:
            b.move(T=max(1.0, abs(b.waist - w) / 0.3), waist=[float(np.clip(w, -0.55, 0.55))])

    # ------------------------------------------------------------ verbs
    def status(self):
        b = self.b
        s = b.state()
        sc = self.st.get("scan") or {}
        print("robot: active", s["active"], "| lift %.0f" % s["height"], "| waist %.2f" % s["q_raw"]["waist"][0],
              "| grips %.2f %.2f" % (b.grip("left"), b.grip("right")), "| faults", b.faults() or "none", flush=True)
        print("hands:", {k: (v and v.get("what")) for k, v in self.st["hold"].items()}, "| bin", self.st.get("bin"), flush=True)
        try:
            d, yerr = self.facing()[:2]
            print("table: edge %.2f m ahead, off square %+.2f rad | scan age %.0f s | objects %s" % (
                d, yerr, time.time() - sc.get("t", 0), [o["id"] for o in sc.get("objects", [])]), flush=True)
        except Fail as e:
            print("table:", e, flush=True)
        p = self.st.get("patrol")
        if p:
            print("patrol: lap %d, side %d, station %d, %d things done this lap, next step %s" % (
                p["lap"], p["side"], p["station"], p["acts"], p["next"]), flush=True)
        m = self.st.get("map")
        if m:
            try:
                mp = self.mpose()
                print("map: robot at x %.2f y %+.2f heading %+.0f deg | stations %s | %d chairs | map age %.0f min" % (
                    mp[0], mp[1], math.degrees(mp[2]), [t["id"] for t in m["stations"]], len(m["chairs"]), (time.time() - m["t"]) / 60), flush=True)
            except Exception as e:  # noqa: BLE001
                print("map:", str(e)[:100], flush=True)
        self._todos()
        return ""

    def _todos(self):
        op = [t for t in self.st.get("todo", []) if not t["done"]]
        for t in op:
            print("NOTE %d (station %s): %s" % (t["n"], t.get("station", "-"), t["text"]), flush=True)
        return len(op)

    def todo(self, op=None, *a):
        tl = self.st.setdefault("todo", [])
        if op == "add":
            tl.append({"n": len(tl) + 1, "text": " ".join(a), "done": False, "station": (self.st.get("patrol") or {}).get("station"), "t": time.time()})
        elif op == "done":
            for t in tl:
                if str(t["n"]) in a:
                    t["done"] = True
        return "%d open" % self._todos()

    # ---- finding the table
    def search(self):
        b = self.b
        b.need_rec()
        self._no_dry_write("search")                       # saves the raw picture pairs under the data directory
        import cv2
        import mrsee
        new = b.engage()                                     # arms stay as they are; only the head moves
        b.note("找会议桌：头向左右各看一圈", "五个方向各拍一张，用双目判断哪里有桌面高度的平面")
        th = self.st["site"]["table_h"]
        tiles, found = [], []
        for y in (1.65, 0.85, 0.0, -0.85, -1.65):
            b.head_to(0.30, y)
            yr = float(b.state()["q_raw"]["head"][1])
            V = b.view(yaw0=yr)
            r = V.rectify()
            t = mrsee.far_table(V, th)
            deg = math.degrees(yr)
            try:                                             # keep the raw pair: the table finder is developed on these
                d_ = L.DATA + "/search"; os.makedirs(d_, exist_ok=True)
                cv2.imwrite(f"{d_}/{deg:+04.0f}_left.png", V.L); cv2.imwrite(f"{d_}/{deg:+04.0f}_right.png", V.R)
                L.jsave({"head": list(V.head), "waist": V.waist, "height": V.lift, "left": [0] * 7, "right": [0] * 7, "odom": b.state()["odom"],
                         "yaw": 0, "grip_left": 0.5, "grip_right": 0.5}, f"{d_}/{deg:+04.0f}_state.json")
            except Exception as e:  # noqa: BLE001
                print("  raw pair not saved:", e, flush=True)
            im = cv2.resize(r["rl"], (480, 408))
            lab = "%+.0f deg" % deg
            if t:
                # back into the robot's own frame
                near = R2(yr) @ np.array(t["near"]); cen = R2(yr) @ np.array(t["centre"])
                t.update(near=near.tolist(), centre=cen.tolist(), bearing=float(math.atan2(near[1], near[0])), look=deg)
                found.append(t)
                lab += ": TABLE %.1f m" % t["dist"]
                print("LOOK %+4.0f deg: table top seen - nearest point %.1f m away at bearing %+.0f deg, about %.1f x %.1f m in view, %.2f m high (%d stereo points, %.0f%% at table height)" % (
                    deg, t["dist"], math.degrees(t["bearing"]), t["size"][0], t["size"][1], t["height"], t["n"], 100 * t["frac"]), flush=True)
            else:
                print("LOOK %+4.0f deg: no table top" % deg, flush=True)
            cv2.putText(im, lab, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4); cv2.putText(im, lab, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            tiles.append(im)
        b.peek("search", np.hstack(tiles))
        if not b.dry:
            b.c.move(T=1.2, wait=False, head=[0.30, 0.0])
        if not found:
            self.st.pop("found", None)
            return "no table in the front half | look at picture search (left to right = +95 .. -95 deg); if it shows none either: turn 180, search again"
        t = max(found, key=lambda v: v["n"])
        o, a = self.pose()
        self.st["found"] = {"near_w": self.P2W(t["near"]).tolist(), "centre_w": self.P2W(t["centre"]).tolist(), "t": time.time()}
        return "table at bearing %+.0f deg, nearest point %.1f m away | picture search | then: approach" % (math.degrees(t["bearing"]), t["dist"])

    def approach(self, stop=1.3):
        b = self.b
        b.need_rec()
        f = self.st.get("found")
        if not f:
            raise Fail("no table found yet - search first")
        stop = float(stop)
        b.note("走向会议桌", "先转向桌子，再直行到离它 %.1f m（椅子外面），然后重新看" % stop)
        if b.arms_hanging() or all(b.at_init(s) for s in ("left", "right")):
            pass                                             # either posture is fine for driving in the open
        else:
            self.arms_home()
        near = self.W2P(f["near_w"])
        th = b.turn(wrap(math.atan2(near[1], near[0] + WAIST_O)))
        near = self.W2P(f["near_w"])
        d = float(near[0]) - stop
        dd = b.drive(d) if d > 0.03 else 0.0
        self.leave()
        return "turned %+.0f deg, drove %.2f m, the table should be %.1f m ahead | search again to confirm, or start / scan" % (
            math.degrees(th), dd, float(self.W2P(f["near_w"])[0]))

    # ---- the room map (lidar)
    def survey(self, how=None, *more):
        b = self.b
        self._no_dry_write("survey " + " ".join(str(v) for v in (how,) + more if v is not None))      # writes map.npz / map.json
        import mrmap
        b.note("用激光雷达量场地", "桌子轮廓、椅子、椅子之间的空位、地上的东西；和已有的地图对齐，修正里程计")
        o, a = self.pose()
        new = how in ("new", "reset") or not self.st.get("map")
        T0 = None
        clear = None
        if how == "room":
            # 2026-11-26: the room was rearranged, the corridor not. survey room [X0 Y0 X1 Y1]: the rectangle (MAP metres,
            # just inside the room's walls) is kept in the site settings once it was given.
            if new:
                raise Fail("survey room needs the map so far (it keeps the walls and the corridor) - there is none: survey new")
            if len(more) >= 4:
                self.st["site"]["room"] = [float(v) for v in more[:4]]
            clear = self.st["site"].get("room")
            if not clear:
                raise Fail("survey room X0 Y0 X1 Y1 - the four numbers are two opposite corners of the room, in map metres, just inside its walls "
                           "(X0 Y0 = one corner, X1 Y1 = the other); they are kept in the site settings once given")
        if how == "fresh" and not new:
            # the same room mapped afresh (2026-11-25): old points out, frame kept, so the places keep their meaning. The
            # frame is only as good as the fix taken now against the old map - without one the old map does not fit here.
            r0 = mrmap.localize([float(o[0]), float(o[1]), a], L.DATA)
            if not r0.get("ok"):
                raise Fail("the lidar does not find the robot on the map so far (rms %.3f m, %.0f%% matched) - `here charge` (or `here`) first; if the room or the table is another one: `survey new` (drops all saved places)" % (
                    r0.get("rms", 0.0), 100 * r0.get("frac", 0.0)))
            T0 = [float(v) for v in r0["T"]]
            print("  fresh map in the old frame: robot confirmed at map x %.2f y %+.2f heading %+.0f deg (rms %.3f m, %.0f%% matched); %d saved places kept" % (
                r0["pose"][0], r0["pose"][1], math.degrees(r0["pose"][2]), r0["rms"], 100 * r0["frac"], len(self.st.get("places") or {})), flush=True)
        if new and self.st.get("places"):
            print("NOTE: a new map has a new frame - the saved places %s no longer mean anything and are dropped once the new map is stored" % list(self.st["places"].keys()), flush=True)
        r = mrmap.survey([float(o[0]), float(o[1]), a], float(self.st["site"]["table_h"]), L.DATA, L.PEEK, reset=new or T0 is not None, T0=T0, clear=clear)
        # 2026-12-18: the drops below used to happen BEFORE the survey: a survey that failed then left the robot without
        # its places, its bin, its doorway and its keep-out areas, and the state was still saved. Now the old site is
        # given up only after the new map has been stored.
        # 2026-12-21: the new map is stored in the STATE first, then the old frame's places go, then the keep-out file is
        # moved aside. Before, the keep-out list was read while the state still held the OLD frame: a nogo.json that
        # could not be read raised there, and the state was then saved with the old frame over a new map. A keep-out
        # file that cannot be read is still moved aside (the new frame makes it meaningless); one that cannot be moved
        # is a failure that says what to do, because `go` would take the old frame's rectangles as solid.
        self.st["map"] = {"T": [float(v) for v in r["T"]], "table": r.get("table"), "chairs": r.get("chairs") or [], "things": r.get("things") or [],
                          "stations": r.get("stations") or [], "lines": r.get("lines") or [], "t": time.time()}
        if new:
            self.st.pop("places", None)
            self.st.pop("bin", None)                        # its map coordinates belong to the old frame
            self.st.pop("doorway_map", None)                # so does the doorway kept for `door out map`
            if os.path.exists(L.DATA + "/nogo.json"):       # ... and the keep-out areas
                try:
                    names = [z.get("name") for z in __import__("mrnav").nogo(L.DATA)]
                except RuntimeError as e:
                    names = "(the file could not be read: %s)" % str(e)[:80]
                print("NOTE: a new map has a new frame - the keep-out areas (nogo) are dropped: %s. Set them again once the place is mapped" % names, flush=True)
                try:
                    os.replace(L.DATA + "/nogo.json", L.DATA + "/nogo_prev.json")
                except OSError as e:
                    raise Fail("the new map is stored, but its keep-out areas could NOT be moved aside (%s): %s/nogo.json still holds the OLD frame's rectangles - delete that file by hand before driving" % (e, L.DATA))
        for ln in r.get("lines") or []:
            print(ln, flush=True)
        x, y, yaw = r["pose"]
        return "%s | robot at x %.2f y %+.2f heading %+.0f deg of the map | %d chairs, %d stations, %d things | picture map" % (
            "new map" if new else "fresh map, old frame and places kept" if T0 is not None else "map extended", x, y, math.degrees(yaw),
            len(self.st["map"]["chairs"]), len(self.st["map"]["stations"]), len(self.st["map"]["things"]))

    def stops(self, what=None, *a):
        """the stops of a patrol (operator 2026-11-24: the middle of every table edge + a look at the four corners), worked
        out from the table of the lidar map; `stops p`: where to stand for the thing at the last point. Nothing moves."""
        import mrmap
        if what == "make":
            self._no_dry_write("stops make")                # saves places (and a picture) for the site
        if not self.st.get("map"):
            raise Fail("no map yet - survey first")
        th = float(self.st["site"]["table_h"])
        p = self.mpose()
        deg = math.degrees
        if what == "p":
            pt = self.st.get("point")
            if not pt:
                raise Fail("no point measured - view, then point U V 0")
            hand = next((v for v in a if v in ("left", "right")), None)
            lat = {"left": 0.16, "right": -0.16}.get(hand, 0.0)
            mxy = mrmap.odom2map(self.st["map"]["T"], [float(pt["w"][0]), float(pt["w"][1])])
            print("the pointed thing is at map (%.2f, %+.2f)" % (mxy[0], mxy[1]), flush=True)
            best = None
            for c in mrmap.stand_for(L.DATA, th, mxy, lat):
                side = c["side"].upper()
                if c["how"] == "blocked":
                    print("STAND edge %s (the thing is %.2f m in from it): no - %s" % (side, c["depth"], c["text"]), flush=True)
                    continue
                reach = "within reach" if c["depth"] <= 0.27 else "a look only: beyond the hands (they reach about 0.25 m in)" if c["depth"] <= 0.60 else "far: a look from a distance only"
                line = "that shoulder's line" if hand else "straight ahead"
                if abs(c["off"]) < 0.04:
                    where = ("in front of the %s shoulder" % hand) if hand else "straight ahead"
                else:                                       # the stop is `off` toward the robot's right of the wanted one: the thing ends that much to its left
                    where = "%.2f m to the %s of %s (the free stretch does not allow nearer)" % (abs(c["off"]), "left" if c["off"] > 0 else "right", line)
                if c["how"] == "go":
                    cmd = "go %.2f %.2f %.0f" % (c["x"], c["y"], deg(c["yaw"]))
                else:
                    cmd = "go %.2f %.2f %.0f, then squeeze %.2f%s" % (c["pre"][0], c["pre"][1], deg(c["yaw"]), mrmap.PRE_RUN,
                                                                      "" if c["how"] == "squeeze" else " (the map reads the gap only %.2f m - it may refuse)" % c["gap"])
                print("STAND edge %s (the thing is %.2f m in from it, %s): %s | the thing ends %s | %.2f m of room there" % (
                    side, c["depth"], reach, cmd, where, c["room"]), flush=True)
                if best is None:
                    best = cmd
            if best is None:
                return "no free place at the table in front of that thing - look at picture stops, or ask for a chair to be moved"
            return "nearest: %s | then view 0.5 0 (a look), or scan + near (to work)" % best
        r = mrmap.stops(L.DATA, th, p)
        tab = r["table"]
        print("TABLE %.2f x %.2f m, centre map (%.2f, %+.2f) | sides: %s" % (tab["size"][0], tab["size"][1], tab["centre"][0], tab["centre"][1], ", ".join(
            "%s %.2f m%s" % (mrmap._compass(e["n"]).upper(), e["len"], "" if e["seen"] else " (INFERRED)") for e in tab["edges"])), flush=True)
        pl = self.st.setdefault("places", {})
        made, lost = [], []
        for s in r["stops"]:
            old = pl.get(s["name"])
            if "x" not in s:
                print("STOP %-6s NOT PLACED: %s%s" % (s["name"], s["text"], " | the saved place of this name is kept as it was" if old else ""), flush=True)
                lost.append(s["name"])
                continue
            dif = "" if not old else " | saved one is %.2f m, %+.0f deg from this" % (math.hypot(old["x"] - s["x"], old["y"] - s["y"]), deg(wrap(old["yaw"] - s["yaw"])))
            if what == "make" and not (s["kind"] == "bin" and old):
                pl[s["name"]] = {"x": s["x"], "y": s["y"], "yaw": s["yaw"], "t": time.time(), "kind": s["kind"], "how": s["how"], "auto": True}
                made.append(s["name"])
                dif = (" | SAVED" + (" (was %.2f m away)" % math.hypot(old["x"] - s["x"], old["y"] - s["y"]) if old else " (new)"))
            elif what == "make":
                dif += " | kept (a bin place is only made when there is none)"
            print("STOP %-6s map x %.2f y %+.2f heading %+.0f deg | %s%s" % (s["name"], s["x"], s["y"], deg(s["yaw"]), s["text"], dif), flush=True)
        for n_ in r["notes"]:
            print("NOTE:", n_, flush=True)
        room = mrmap._room_fn(L.DATA)
        auto = {s["name"] for s in r["stops"]}
        tight = []
        for k, v in pl.items():
            if k.startswith("_"):
                continue
            rm = room([v["x"], v["y"]])
            if k not in auto or rm < 0.25:
                print("PLACE %-6s map x %.2f y %+.2f heading %+.0f deg | %.2f m of room%s" % (
                    k, v["x"], v["y"], deg(v["yaw"]), rm, "" if rm >= 0.25 else " - UNDER 0.25 m: `go %s` will refuse (something stands there now, or it is a place reached by squeeze)" % k), flush=True)
            if rm < 0.25 and not k.endswith("_mid"):
                tight.append(k)
        miss = [k for k in ("charge", "bin_a", "water", "acbox") if k not in pl]
        if miss:
            print("NOT SAVED YET: %s - drive there (go X Y DEG), look, and `mark NAME` (charge: `mark charge` where the robot is charged)" % ", ".join(miss), flush=True)
        try:
            mrmap.draw_places(L.DATA, L.PEEK, th, p, pl, an=r["an"])
        except Exception as e:  # noqa: BLE001 - the numbers matter more than the picture
            print("picture stops NOT drawn: %r" % (e,), flush=True)
        return "%s | %d places in all%s%s%s | picture stops" % (
            ("saved " + " ".join(made)) if what == "make" else "nothing saved (stops make saves)", len([k for k in pl if not k.startswith("_")]),
            (" | NOT PLACED: " + " ".join(lost)) if lost else "", (" | no room now at: " + " ".join(tight)) if tight else "",
            (" | still to mark: " + " ".join(miss)) if miss else "")

    def mpose(self, fresh=False):
        """the robot (turning centre) in the MAP frame: (x, y, yaw). fresh = measured now with the lidar; the odometry
        drift found is kept for everything that follows."""
        import mrmap
        m = self.st.get("map")
        if not m:
            raise Fail("no map yet - survey first")
        o, a = self.pose()
        od = [float(o[0]), float(o[1]), a]
        if fresh and not self.b.dry:
            try:
                r = mrmap.localize(od, L.DATA)
                if not r.get("ok", True):
                    print("  LIDAR FIX REFUSED (rms %.3f m, %d points, %.0f%% matched) - going on with the odometry. If the base was blocked or slipped the position is now wrong: `here` finds it again" % (
                        r.get("rms", 0.0), r.get("n", 0), 100 * r.get("frac", 0.0)), flush=True)
                    return [float(v) for v in mrmap.odom2map(m["T"], od)]
                was = mrmap.odom2map(m["T"], od)
                m["T"] = [float(v) for v in r["T"]]
                print("  lidar fix: odometry was off by %.0f cm, %+.1f deg (rms %.3f m, %d points)" % (
                    100 * math.hypot(r["pose"][0] - was[0], r["pose"][1] - was[1]), math.degrees(wrap(r["pose"][2] - was[2])), r.get("rms", 0.0), r.get("n", 0)), flush=True)
                return [float(v) for v in r["pose"]]
            except Exception as e:  # noqa: BLE001
                print("  lidar fix failed (%s) - going on with the odometry" % str(e)[:120], flush=True)
        return [float(v) for v in mrmap.odom2map(m["T"], od)]

    def m2p(self, xy):
        """a MAP point in the present P frame"""
        import mrmap
        return self.W2P(mrmap.map2odom(self.st["map"]["T"], [float(xy[0]), float(xy[1])]))

    def _route(self, tgt, force=False, tol=0.06):
        """drive to a MAP point round whatever stands in the way: before every leg a live lidar look (things that were
        not there when the map was made count; things that were moved away are forgotten), a path on the map, one
        straight leg of at most 2 m, then a lidar fix of where the robot really is. Returns the number of legs."""
        import mrnav
        b = self.b
        tgt = np.array(tgt, float)
        rad = max(mrnav.R_BODY, 0.40) if any(self.st["hold"].get(s) for s in ("left", "right")) else mrnav.R_BODY      # arms at INIT: elbows out to 0.34 m (was 0.50: MEASURED 2026-11-20, no way at all out of the west side with a bottle in the hand)
        legs, wps = 0, None
        for it in range(12):
            p = self.mpose(fresh=it > 0)
            left = float(np.linalg.norm(tgt - np.array(p[:2])))
            if left < tol:
                return legs
            extra = None
            # 2026-12-02 (operator: "防止一切绕路" - a go from the south end to seat 2 went round the north end, 11 legs, with
            # people and a tripod standing by the table; "除了你建图的那些东西根本没有任何能阻挡你的"): site map_only 1 = the
            # way is planned on the SAVED map alone, the same way every time; what the lidar sees now is not counted.
            map_only = float(self.st["site"].get("map_only", 0)) > 0
            if map_only and it == 0:
                print("  map only: planning on the saved map, the live lidar look is off (site map_only 0 = as before)", flush=True)
            if not b.dry and not map_only:
                o, a = self.pose()
                try:
                    lk = mrnav.look([float(o[0]), float(o[1]), a], self.st["map"]["T"], L.DATA)
                    extra = lk["xy"]
                    if lk["new"] > 60 or lk["gone"] > 60:
                        print("  live look: %d points of things the map did not have, %d map points of things no longer there (forgotten)" % (lk["new"], lk["gone"]), flush=True)
                except Exception as e:  # noqa: BLE001
                    print("  live look failed (%s) - planning on the map alone" % str(e)[:100], flush=True)
            # keep to the way chosen before as long as it is still free (MEASURED 2026-11-19: planning afresh after every
            # leg made the robot change its mind between two ways round the table - 9 legs and 192 s for 4 m)
            if wps:
                while len(wps) > 1 and float(np.linalg.norm(np.array(wps[0]) - np.array(p[:2]))) < 0.15:
                    wps = wps[1:]
                if not mrnav.still_free(p[:2], wps, L.DATA, extra, rad):
                    print("  the way chosen before is no longer free - planning again", flush=True)
                    wps = None
            if not wps:
                try:
                    wps = mrnav.plan(p[:2], tgt.tolist(), L.DATA, extra, rad)
                except RuntimeError as e:
                    if not force:
                        raise Fail("%s | robot now at map (%.2f, %+.2f) | survey again if things were moved, choose another point, or add `force` (straight line, no check)" % (e, p[0], p[1]))
                    # 2026-12-18: `force` takes a straight line past ordinary obstacles (a moved chair, a person, the edge of
                    # the map) - never into or through a keep-out area, which the package promises `go` never enters or
                    # crosses. A keep-out file that cannot be read is not "no keep-out areas": nothing is driven then.
                    try:
                        hit = mrnav.seg_hits_nogo(p[:2], tgt.tolist(), L.DATA)
                    except RuntimeError as e2:
                        raise Fail("%s | no route was driven (the robot only backed off / lowered its arms)" % e2)
                    if hit is not None:
                        raise Fail("the straight line to (%.2f, %+.2f) would touch the keep-out area %s - `force` does not apply to keep-out areas; choose another point" % (
                            tgt[0], tgt[1], hit))
                    wps = [tgt.tolist()]
                print("  way (%d legs): %s" % (len(wps), " -> ".join("(%.2f, %+.2f)" % (w[0], w[1]) for w in wps)), flush=True)
            d = np.array(wps[0]) - np.array(p[:2])
            dist = float(np.linalg.norm(d))
            if dist < 0.04 and len(wps) > 1:
                d = np.array(wps[1]) - np.array(p[:2]); dist = float(np.linalg.norm(d))
            dist_full = dist
            # 2026-11-26 (operator: the corridor walk stops and starts - "一顿一顿的"; 12 m took 7 legs): how far before
            # the next lidar fix follows from the room along the leg, like the speed below. Wide and free (the corridor's
            # middle line has 1.05 m): up to site leg_open (4 m). Open floor in the room: 3 m. Anything tighter, or a hand
            # holding something: 2 m as before. NOT YET RUN ON THE ROBOT when written.
            cap = 2.0
            if not b.dry and dist > 2.0 and not any(self.st["hold"].get(s) for s in ("left", "right")):
                try:
                    u = d / max(dist, 1e-6)
                    for c_, need in ((float(self.st["site"].get("leg_open", 4.0)), 0.85), (3.0, 0.52)):
                        c_ = max(2.0, min(c_, 6.0, dist))
                        if mrnav.leg_room(p[:2], (np.array(p[:2]) + u * c_).tolist(), L.DATA, extra) >= need:
                            cap = c_
                            break
                except Exception as e:  # noqa: BLE001
                    print("  leg length: room not read (%s) - 2 m" % str(e)[:80], flush=True)
            dist = min(dist, cap)                           # look again at least every 2 m (4 m where it is wide open)
            # 2026-11-25 (operator: fast on open floor, slow where it is tight / for the last bit): the speed of this leg
            # from the room along it. MEASURED before: every leg at 0.16 m/s (2 m in 12.7 s), turns at 0.35 rad/s.
            v_leg, w_leg = None, None
            if not b.dry:
                try:
                    end = np.array(p[:2]) + d / max(dist_full, 1e-6) * dist
                    room = mrnav.leg_room(p[:2], end.tolist(), L.DATA, extra)
                    carry = any(self.st["hold"].get(s) for s in ("left", "right"))
                    sp = self.st["site"]
                    if dist >= 0.8 and room >= 0.52:      # (0.60 / 0.45 until 21:20: in the room every lane was taken slow)
                        v_leg, w_leg = (float(sp.get("v_carry", 0.30)), 0.45) if carry else (float(sp.get("v_open", 0.45)), float(sp.get("w_open", 0.60)))
                    elif dist >= 0.5 and room >= 0.395:
                        v_leg, w_leg = (0.22, 0.40) if carry else (0.30, 0.45)
                    print("  speed: leg %.2f m, %.2f m of room%s -> %s" % (dist, room, ", a hand holds something" if carry else "",
                                                                            ("%.2f m/s" % v_leg) if v_leg else "0.16 m/s and under"), flush=True)
                except Exception as e:  # noqa: BLE001
                    print("  speed: room along the leg not read (%s) - slow" % str(e)[:80], flush=True)
            ang = wrap(math.atan2(d[1], d[0]) - p[2])
            # 2026-12-02 (operator: "丢垃圾的时候第一次转了一圈在垃圾桶前，这个是为什么"; head video 18:44: in front of the bin the robot
            # turned right round to the table and back): the last leg had ended 9 cm PAST the place, and those 9 cm were driven as
            # turn 180 -> drive -> turn back. 2026-12-04 (corridor: the lidar fix put the robot 27 cm past the goal and it turned
            # round and drove back; operator: "不用退吧直接走就行了"): a place that ends up BEHIND by at most half a metre is
            # taken as reached - no turn-round, no reversing; the next command carries on from there.
            left_final = left
            ang_final = wrap(math.atan2(tgt[1] - p[1], tgt[0] - p[0]) - p[2])
            # 2026-12-04 night (operator: "完全不用有任何走过掉头的可能"): after the robot has driven at least one leg,
            # if the FINAL place is now behind it by up to 1.5 m, that is an overshoot - stop there and let the next
            # command carry on. Never turn round and drive back for it. (The 0.50 m rule below needed len(wps)==1 and
            # was not enough: a 5.8 m go to a saved place overshot, turned 180 deg and came back, 6 legs / 85 s.)
            if legs > 0 and left_final <= 1.50 and abs(ang_final) > math.radians(120.0):
                print("  the place is %.0f cm behind after %d leg(s): stopping here, no turn-round (2026-12-04 night)" % (left_final * 100, legs), flush=True)
                return legs
            if left <= 0.50 and len(wps) == 1 and abs(ang) > math.radians(120.0):
                print("  the place is %.0f cm behind: stopping here, no turn-round (2026-12-04)" % (left * 100), flush=True)
                return legs
            b.turn(ang, w=w_leg if (w_leg and abs(ang) > 0.5) else None)
            b.drive(dist, v=v_leg)
            legs += 1
        p = self.mpose()
        raise Fail("not there after %d legs: at map (%.2f, %+.2f), asked (%.2f, %+.2f)" % (legs, p[0], p[1], tgt[0], tgt[1]))

    def _hold_gone(self):
        """a hand that holds a pen / the remote by the state, but whose jaws have closed further than the thing lets them
        (2026-11-30: see Bot.closed_further). The state is put right and the verb ends before anything moves."""
        b = self.b
        if b.dry:
            return
        for s in ("left", "right"):
            hd = self.st["hold"].get(s) or {}
            if hd.get("grip_r") and b.closed_further(s, hd["grip_r"]):
                what = hd.get("what", "thing")
                self.st["hold"][s] = None
                b.save()
                raise Fail("the %s hand does NOT hold the %s any more: its jaws have closed from reading %.2f to %.2f since the grasp - it was lost on the way. "
                           "Nothing moved; the state now says the hand is empty. view to find where it lies (table / floor), then take it again or hand back" % (
                               s, what, float(hd["grip_r"]), b.grip(s)))

    def go(self, *a):
        b = self.b
        b.need_rec()
        self._hold_gone()
        force = "force" in a
        a = [v for v in a if v != "force"]
        m = self.st.get("map")
        if not m:
            raise Fail("no map yet - survey first")
        if not a:
            raise Fail("go X Y [DEG] | go S<n> | go NAME")
        if a[0] in (self.st.get("places") or {}):
            pl = self.st["places"][a[0]]
            a = ["%.3f" % pl["x"], "%.3f" % pl["y"], "%.1f" % math.degrees(pl["yaw"])]
        # 2026-12-18: everything is checked BEFORE the first motion (engage / back off / arms / leave). Until now a wrong
        # place name, a station that is not in the map or a number that is not one moved the robot and failed afterwards.
        stn = None
        if str(a[0]).upper().startswith("S"):
            try:
                sid = int(str(a[0])[1:])
            except ValueError:
                raise Fail("go S<n>: %s is not a station number (stations: %s) | go X Y [DEG] | go NAME" % (a[0], [t["id"] for t in m["stations"]]))
            stn = next((t for t in m["stations"] if int(t["id"]) == sid), None)
            if stn is None:
                raise Fail("no station %s in the map (stations: %s)" % (a[0], [t["id"] for t in m["stations"]]))
        else:
            if len(a) < 2 or len(a) > 3:
                raise Fail("go X Y [DEG] | go S<n> | go NAME - not understood: %s" % " ".join(str(v) for v in a))
            try:
                x, y = float(a[0]), float(a[1])
                deg = float(a[2]) if len(a) > 2 else None
            except ValueError:
                raise Fail("go X Y [DEG]: X, Y and DEG are numbers - not understood: %s | a place name is one of %s" % (
                    " ".join(str(v) for v in a), list((self.st.get("places") or {}).keys())))
        b.engage()
        self.backoff(TURN_CLEAR)
        self.arms_walk()
        self.leave()
        if stn is not None:
            import mrmap
            sid = int(stn["id"])
            b.note("去 %d 号站位" % sid, "按地图绕开障碍走到空位正对面，转向桌子，再直着进到桌边")
            legs = self._route(stn["pre"], force)
            p = self.mpose()
            b.turn(wrap(float(stn["yaw"]) - p[2]))
            p = self.mpose()
            u = np.array([math.cos(stn["yaw"]), math.sin(stn["yaw"])])
            ahead = float((np.array(stn["xy"]) - np.array(p[:2])) @ u)              # the table edge ahead of the turning centre
            side = float((np.array(stn["xy"]) - np.array(p[:2])) @ np.array([-u[1], u[0]]))
            dd = 0.0
            if ahead - LOOK_OUT > 0.03:
                end = (np.array(p[:2]) + u * (ahead - LOOK_OUT)).tolist()
                ok, far, pt = mrmap.path_free(p[:2], end, 0.29, L.DATA)
                if not ok and not force:
                    raise Fail("the way in to station %d is blocked %.2f m ahead by something at (%.2f, %+.2f) of the map" % (sid, far, pt[0], pt[1]))
                # 2026-12-21: this last straight stretch is driven past the planner, which is what keeps its distance from
                # the keep-out areas - and path_free only knows the map's obstacle points. It is checked against the
                # keep-out areas here as well, `force` or not: `go` never enters or crosses one. A keep-out file that
                # cannot be read stops the drive.
                import mrnav
                try:
                    hit = mrnav.seg_hits_nogo(p[:2], end, L.DATA)
                except RuntimeError as e:
                    raise Fail("%s | the way in to station %d was not driven" % (e, sid))
                if hit is not None:
                    raise Fail("the way in to station %d would touch the keep-out area %s - `go` never enters or crosses one (`force` does not apply to keep-out areas); choose another station" % (sid, hit))
                dd = b.drive(ahead - LOOK_OUT)
            p = self.mpose(fresh=True)
            self.st["at"] = {"station": sid, "t": time.time()}
            return "at station %d (%d legs): table edge about %.2f m ahead of the base front, %.0f cm %s of the gap's middle | map x %.2f y %+.2f heading %+.0f deg | then: scan" % (
                sid, legs, ahead - dd - WAIST_O - L.BASE_FRONT_P, abs(side) * 100, "right" if side > 0 else "left", p[0], p[1], math.degrees(p[2]))
        b.note("走到地图上的点", "x %.2f y %+.2f%s；按地图自动绕开障碍" % (x, y, ("，到了以后朝向 %s°" % a[2]) if len(a) > 2 else ""))
        legs = self._route([x, y], force)
        p = self.mpose()
        if deg is not None:
            b.turn(wrap(math.radians(deg) - p[2]))
            p = self.mpose()
        self.st.pop("at", None)
        return "at map x %.2f y %+.2f heading %+.0f deg (asked %.2f %+.2f, %.0f cm off, %d legs)" % (
            p[0], p[1], math.degrees(p[2]), x, y, 100 * math.hypot(p[0] - x, p[1] - y), legs)

    def _no_dry_write(self, what):
        """2026-12-18: MR_DRY=1 redirects the STATE file only - a verb that writes under the data directory would change
        the REAL site on the robot (nogo.json, map.npz / map.json). Such a verb refuses in a dry run; reading stays allowed."""
        if self.b.dry:
            raise Fail("dry run (MR_DRY=1): %s would write a file of the site on the robot - nothing was written" % what)

    def nogo(self, *a):
        """keep-out areas of the map (operator 2026-11-25: "这个不要走进去" - the stairwell off the corridor). `go` takes them
        as solid: it refuses a goal in or within 0.25 m of one and never plans through one (mrnav.nogo). The lidar map
        only knows what stands in the way, a staircase going down is empty space to it. No motion, no recording needed.
          nogo                      list them
          nogo NAME X0 Y0 X1 Y1     add / replace a rectangle given by two opposite corners (MAP metres)
          nogo NAME here R          a square of R m (half side) round the spot R+0.6 m straight ahead of the robot now
          nogo NAME off             remove it"""
        import mrnav
        f = L.DATA + "/nogo.json"
        zs = mrnav.nogo(L.DATA)
        if a:
            self._no_dry_write("nogo " + " ".join(str(v) for v in a))
            name = str(a[0])
            if len(a) == 2 and a[1] == "off":
                if not any(z.get("name") == name for z in zs):
                    raise Fail("no keep-out area %s (there are: %s)" % (name, [z.get("name") for z in zs]))
                zs = [z for z in zs if z.get("name") != name]
            elif len(a) == 3 and a[1] == "here":
                r = float(a[2])
                if not 0.2 <= r <= 3.0:
                    raise Fail("nogo NAME here R: R between 0.2 and 3 m")
                p = self.mpose()
                c = np.array(p[:2]) + (r + 0.6) * np.array([math.cos(p[2]), math.sin(p[2])])
                zs = [z for z in zs if z.get("name") != name] + [{"name": name, "x0": float(c[0] - r), "y0": float(c[1] - r), "x1": float(c[0] + r), "y1": float(c[1] + r), "t": time.time()}]
            elif len(a) == 5:
                x0, y0, x1, y1 = (float(v) for v in a[1:])
                if abs(x1 - x0) < 0.1 or abs(y1 - y0) < 0.1:
                    raise Fail("the two corners give a rectangle thinner than 0.1 m")
                if self.st.get("map"):
                    p = self.mpose()
                    if min(x0, x1) - 0.3 < p[0] < max(x0, x1) + 0.3 and min(y0, y1) - 0.3 < p[1] < max(y0, y1) + 0.3:
                        raise Fail("the robot itself stands in / within 0.3 m of that rectangle (map x %.2f y %+.2f) - `go` could not leave it" % (p[0], p[1]))
                zs = [z for z in zs if z.get("name") != name] + [{"name": name, "x0": min(x0, x1), "y0": min(y0, y1), "x1": max(x0, x1), "y1": max(y0, y1), "t": time.time()}]
            else:
                raise Fail("nogo | nogo NAME X0 Y0 X1 Y1 | nogo NAME here R | nogo NAME off")
            L.jsave(zs, f)
        for z in zs:
            print("NOGO %s: map x %.2f … %.2f, y %+.2f … %+.2f (%.1f x %.1f m)" % (z.get("name"), z["x0"], z["x1"], z["y0"], z["y1"], z["x1"] - z["x0"], z["y1"] - z["y0"]), flush=True)
        return "%d keep-out areas%s" % (len(zs), " | `go` plans round them from now on" if a else "")

    def mark(self, name=None):
        """remember where the robot stands now under a name (MAP frame): `go NAME` drives back to it"""
        pl = self.st.setdefault("places", {})
        if name:
            p = self.mpose(fresh=not self.b.dry)
            pl[name] = {"x": p[0], "y": p[1], "yaw": p[2], "t": time.time()}
        for k, v in pl.items():
            print("PLACE %s: map x %.2f y %+.2f heading %+.0f deg" % (k, v["x"], v["y"], math.degrees(v["yaw"])), flush=True)
        return ("place %s saved | " % name if name else "") + "%d places" % len(pl)

    def _find(self):
        """find the robot again on the map: the lidar scan is tried against the map from many guesses round the
        odometry's position (up to 1.6 m along the heading either way, 0.6 m to either side, +-20 deg)"""
        import mrmap
        m = self.st.get("map")
        if not m:
            raise Fail("no map - survey first")
        o, a = self.pose()
        od = [float(o[0]), float(o[1]), a]
        old = mrmap._load(L.DATA)
        T = list(old["meta"]["T"])
        p0 = mrmap.odom2map(T, od)
        pb = mrmap._scan(1.5)
        A2 = mrmap._reg2d(old["P"], old["cnt"])
        u = np.array([math.cos(p0[2]), math.sin(p0[2])])
        best = None
        for s in np.arange(-1.6, 1.61, 0.4):
            for dy in (-0.6, 0.0, 0.6):
                for da in (-20.0, 0.0, 20.0):
                    g = [p0[0] + u[0] * s - u[1] * dy, p0[1] + u[1] * s + u[0] * dy, p0[2] + math.radians(da)]
                    pw = mrmap._to(pb, g)
                    Pn, cn = mrmap._vox(pw[pw[:, 2] >= 0.03])
                    yaw, t, r, ok = mrmap._register(A2, mrmap._reg2d(Pn, cn), g[:2])
                    if best is None or r["frac"] > best[0]:
                        c = np.array(g[:2])
                        p = mrmap.R2(yaw) @ c + t
                        best = (float(r["frac"]), float(r["rms"]), [float(p[0]), float(p[1]), float(wrap(g[2] + yaw))])
                    if best[0] > 0.85:
                        break
                if best[0] > 0.85:
                    break
            if best[0] > 0.85:
                break
        frac, rms, p = best
        if frac < 0.6 or rms > 0.03:
            raise Fail("could not find the robot on the map (best guess map x %.2f y %+.2f heading %+.0f deg, only %.0f%% matched) - `here X Y DEG` with the place it stands at, or `here NAME`" % (
                p[0], p[1], math.degrees(p[2]), 100 * frac))
        dyaw = wrap(p[2] - a)
        d = np.array(p[:2]) - R2(dyaw) @ o
        Tn = [float(dyaw), float(d[0]), float(d[1])]
        j = L.jload(L.DATA + "/map.json"); j["T"] = Tn; L.jsave(j, L.DATA + "/map.json")
        m["T"] = Tn
        return "found on the map: x %.2f y %+.2f heading %+.0f deg (%.0f%% of the scan matched, rms %.3f m) | the odometry had it at x %.2f y %+.2f heading %+.0f deg, %.2f m away" % (
            p[0], p[1], math.degrees(p[2]), 100 * frac, rms, p0[0], p0[1], math.degrees(p0[2]), math.hypot(p[0] - p0[0], p[1] - p0[1]))

    def here(self, name=None, y=None, deg=None):
        """the robot stands at place NAME: put the map there (after a power cycle or a controller restart the odometry
        starts anew, so the map of yesterday has to be told where the robot is), then confirm with the lidar.
        `here X Y DEG` = the same with a position given in numbers; `here` alone = search for it with the lidar."""
        import mrmap
        self._no_dry_write("here " + " ".join(str(v) for v in (name, y, deg) if v is not None))      # writes map.json
        if name is None:
            return self._find()
        if y is not None:
            self.st.setdefault("places", {})["_given"] = {"x": float(name), "y": float(y), "yaw": math.radians(float(deg or 0.0)), "t": time.time()}
            name = "_given"
        pl = (self.st.get("places") or {}).get(name)
        m = self.st.get("map")
        if not pl or not m:
            raise Fail("no place %s / no map (places: %s)" % (name, list((self.st.get("places") or {}).keys())))
        o, a = self.pose()
        dyaw = wrap(pl["yaw"] - a)
        d = np.array([pl["x"], pl["y"]]) - R2(dyaw) @ o
        T = [float(dyaw), float(d[0]), float(d[1])]
        j = L.jload(L.DATA + "/map.json")
        j["T"] = T
        L.jsave(j, L.DATA + "/map.json")
        m["T"] = T
        r = mrmap.localize([float(o[0]), float(o[1]), a], L.DATA)
        if not r.get("ok"):
            return "map put at place %s, but the lidar does NOT confirm it (rms %.3f m, %d points, %.0f%% matched): the robot is not standing there, or the room changed a lot - look at picture map after `survey`, or start a new map with `survey new`" % (
                name, r.get("rms", 0), r.get("n", 0), 100 * r.get("frac", 0))
        m["T"] = [float(v) for v in r["T"]]
        p = r["pose"]
        try:                                                # just in through the door: its place goes into the map frame for `door out map` (mrdoor.keep_map)
            import mrdoor
            km = mrdoor.keep_map(self)
            if km:
                print("  " + km, flush=True)
        except Exception as e:  # noqa: BLE001
            print("  doorway not kept in the map frame (%s)" % str(e)[:100], flush=True)
        low = "" if r.get("frac", 0) >= 0.90 else (" | LOW MATCH (under 90%): NOT to be trusted yet - a long room also fits the wrong way round (2026-11-26: 64% 'confirmed' was 4 m off). "
                                                    "Compare a head picture (view 0.25 0 after start) with picture map before any go")
        return ("at place %s, confirmed by the lidar: map x %.2f y %+.2f heading %+.0f deg (%.0f cm, %+.1f deg from the saved place; rms %.3f m, %.0f%% matched)" % (
            name, p[0], p[1], math.degrees(p[2]), 100 * math.hypot(p[0] - pl["x"], p[1] - pl["y"]), math.degrees(wrap(p[2] - pl["yaw"])), r["rms"], 100 * r.get("frac", 0))) + low

    def squeeze(self, m, *a):
        """straight through a narrow place (wider than the base, narrower than `go` accepts): aim by the live lidar"""
        import mrmap
        import mrnav
        b = self.b
        b.need_rec()
        m = float(m)
        need = 0.015 if "force" in a else 0.03
        if b.dry:
            raise Fail("squeeze needs the robot's lidar (no dry walk-through)")
        if any(self.st["hold"].get(s) for s in ("left", "right")):
            raise Fail("a hand holds something (that arm sticks out at INIT) - put it down first")
        b.engage()
        self.backoff(TURN_CLEAR)
        self.arms_walk()
        self.leave()
        b.note("过窄道", "用雷达现量两侧的空隙，对准中间，慢速直行 %.2f m" % m)
        left, legs, turned = m, 0, 0.0
        while left > 0.03:
            for k in range(4):
                r = mrnav.lane(mrmap._scan(1.5), left)
                tl, tr = r["tight"]
                print("  lane: %s wide at its narrowest for the %.2f m ahead | going straight leaves left %.0f mm, right %.0f mm | best line %+.1f deg leaves %.0f / %.0f mm%s" % (
                    ("%.2f m" % r["width"]) if r["width"] else "open on one side", left, 1000 * min(r["left0"], 9), 1000 * min(r["right0"], 9), math.degrees(r["theta"]),
                    1000 * min(r["left"], 9), 1000 * min(r["right"], 9),
                    "".join(" | nearest %s (%.2f ahead, %.2f %s, %.2f m high)" % (n_, t[0], abs(t[1]), n_, t[2]) for n_, t in (("left", tl), ("right", tr)) if t)), flush=True)
                if r["clear"] < need:
                    raise Fail("too narrow: the best line leaves %.0f mm on the left and %.0f mm on the right of the body (need %.0f mm a side; base 484 mm wide) - %.2f m of %.2f m driven" % (
                        1000 * r["left"], 1000 * r["right"], 1000 * need, m - left, m))
                if r["clear0"] >= max(need, r["clear"] - 0.012):
                    break                                   # the present heading is as good as it gets
                if r["clear0"] >= 0.08:
                    break                                   # 8 cm a side going straight: no lining up needed (2026-11-25; on 11-24 the
                    #                                         south gap, 0.8 m wide, ended in "could not line up" - my reading: the best
                    #                                         line jumps about from scan to scan when both sides are far. NOT YET RUN)
                if legs and r["clear0"] >= need:
                    break                                   # already between the two things and straight is enough: no turning in
                    #                                         there (MEASURED 2026-11-19: with 41 / 69 mm it asked for 4.3 deg and stopped)
                if legs and abs(r["theta"]) > math.radians(4.0):
                    raise Fail("inside the narrow place the line asks for a %+.1f deg turn - stopping here, %.2f m of %.2f m driven" % (math.degrees(r["theta"]), m - left, m))
                if abs(turned + r["theta"]) > math.radians(15.0):
                    raise Fail("the line with the most room is %+.0f deg off the way the robot faced - this is not a straight passage seen from here (one side open?). Stand in front of the gap, facing it, near enough that both sides are within the distance asked" % math.degrees(turned + r["theta"]))
                turned += b.turn(r["theta"], w=0.12)
            else:
                if r["clear0"] < need:
                    raise Fail("could not line up with the gap in 4 tries (straight leaves %.0f mm) - %.2f m of %.2f m driven" % (1000 * r["clear0"], m - left, m))
                print("  not lined up any better in 4 tries - going straight, which leaves left %.0f mm, right %.0f mm" % (1000 * min(r["left0"], 9), 1000 * min(r["right0"], 9)), flush=True)
            d = b.drive(min(left, 0.9), v=0.08)
            left -= max(d, 0.05)
            legs += 1
        out = "through: %.2f m in %d legs, turned %+.1f deg in all" % (m - left, legs, math.degrees(turned))
        if self.st.get("map"):
            p = self.mpose(fresh=True)
            out += " | map x %.2f y %+.2f heading %+.0f deg" % (p[0], p[1], math.degrees(p[2]))
        return out

    # ---- the patrol
    def patrol(self, direction=None):
        b = self.b
        b.need_rec()
        p = self.st.get("patrol")
        if p is None:
            p = self.st["patrol"] = {"dir": -1.0 if direction == "right" else 1.0, "station": 0, "side": 1, "corners": 0, "lap": 1,
                                     "acts": 0, "next": "here", "start": None, "lap_done": False}
        elif direction in ("left", "right"):
            p["dir"] = 1.0 if direction == "left" else -1.0
        sg = p["dir"]
        if p["next"] != "here" and not self.st.get("scan"):
            raise Fail("the robot left the table since the last station - `back` first")
        if p["lap_done"]:
            p.update(lap=p["lap"] + 1, corners=0, acts=0, lap_done=False)
        step = p["next"]
        if step == "here":
            b.note("巡视开始：先看眼前这一段桌面", "只做这一站够得到的事；看到但够不到的先记下，走到那边再做")
            out = self.scan(quiet=True)
        elif step == "around":
            out = self.around("left" if sg > 0 else "right")
            p["corners"] += 1
            p["side"] = p["corners"] % 4 + 1
        else:
            out = self.shift(sg * float(step))
        p["station"] += 1
        o, a = self.pose()
        p["pose"] = [float(o[0]), float(o[1]), a]
        if p["start"] is None:
            p["start"] = [float(o[0]), float(o[1]), a]
        # what the next call will do: another station on this side, or round the corner
        ed = self.edges()
        d, yerr, n, p0, p1 = ed[0]
        end = max((p0, p1), key=lambda q: sg * q[1])
        corner = any(abs(e[2][1]) > 0.7 and min(np.linalg.norm(e[3] - end), np.linalg.norm(e[4] - end)) < 0.10 for e in ed[1:])
        left = sg * float(end[1])                           # table edge still ahead in the travel direction
        if corner and left <= REACH_LAT:
            p["next"], nxt = "around", "round the corner to the next side"
        elif corner:
            p["next"] = "%.2f" % min(STEP, left - 0.35)
            nxt = "%s m further along this side (corner %.1f m away)" % (p["next"], left)
        else:
            p["next"], nxt = "%.2f" % STEP, "%.2f m further along this side (its end is not in view yet)" % STEP
        # lap complete = four corners turned and back at the stretch where the patrol began
        u = R2(p["start"][2]) @ np.array([0.0, sg])
        if p["corners"] >= 4 and float((o - np.array(p["start"][:2])) @ u) > -0.45:
            p["lap_done"] = True
        n_open = self._todos()
        line = "station %d | side %d | lap %d | %s | " % (p["station"], p["side"], p["lap"], out)
        if p["lap_done"]:
            return line + "LAP %d COMPLETE: %d things done in it, %d notes open" % (p["lap"], p["acts"], n_open)
        return line + "next patrol: " + nxt + " | %d notes open" % n_open

    # ---- leaving the table
    def goto(self, *a):
        b = self.b
        b.need_rec()
        a = [float(v) for v in a]
        if len(a) >= 2:
            tgt, stop = np.array(a[:2]), (a[2] if len(a) > 2 else 0.60)
        elif self.st.get("point"):
            tgt, stop = self.W2P(self.st["point"]["w"]), (a[0] if a else 0.60)
        else:
            raise Fail("no point given and none measured - view, point U V, then goto")
        tw = self.P2W(tgt)
        b.note("走过去", "目标在 x %.2f y %+.2f，停在它前面 %.2f m" % (tgt[0], tgt[1], stop))
        self.backoff(TURN_CLEAR)
        self.arms_walk()
        t = self.W2P(tw)
        # the straight line from here to the stopping point must not run over the table (its outline is known from
        # the looks so far; the body with the arms at INIT needs about 0.4 m to either side)
        hull = self.st.get("table_w")
        if hull:
            import cv2
            hp = np.array(hull, np.float32)
            o, _ = self.pose()
            gw = self.P2W(t) - o
            dist = max(0.0, float(np.linalg.norm(gw)) - stop)
            gw = gw / max(1e-6, float(np.linalg.norm(gw)))
            for sdist in np.arange(0.0, dist + 0.01, 0.05):
                q = o + gw * sdist
                if cv2.pointPolygonTest(hp, (float(q[0]), float(q[1])), True) > -0.38:
                    raise Fail("the table is in the way of a straight drive to that point (%.1f m along it) - patrol to the side "
                               "of the table that faces it, or go in two legs with turn / drive" % sdist)
        th = b.turn(wrap(math.atan2(t[1], t[0] + WAIST_O)))
        t = self.W2P(tw)
        dd = b.drive(float(t[0] - stop))
        self.leave()
        return "turned %+.0f deg, drove %+.2f m, the point is %.2f m ahead | view again before press | `back` returns to the patrol" % (
            math.degrees(th), dd, float(self.W2P(tw)[0]))

    def leave(self):
        """the robot is no longer at the table: forget the table edge of the last look (a stale edge once sent a
        dry-run 1.1 m backwards, 2026-11-19)"""
        self.st.pop("scan", None)
        self.st["docked"] = False

    def back(self):
        """return to the last patrol station (odometry), face the table, look again"""
        b = self.b
        b.need_rec()
        p = self.st.get("patrol") or {}
        if not p.get("pose"):
            raise Fail("no patrol station to return to - drive / turn until the table is in front, then patrol")
        b.note("回到巡视的位置", "按里程计回到上一站，面向桌子重新看一眼")
        self.arms_walk()
        x, y, yaw = p["pose"]
        tgt = np.array([x, y]) - 0.20 * np.array([math.cos(yaw), math.sin(yaw)])       # a little further out: room to turn
        t = self.W2P(tgt) + np.array([WAIST_O, 0.0])                                    # relative to the turning centre
        dist = float(np.linalg.norm(t))
        if dist > 0.10:
            b.turn(wrap(math.atan2(t[1], t[0])))
            b.drive(dist)
        b.turn(wrap(yaw - self.pose()[1]))
        return "at the station again | " + self.scan(quiet=True)

    def turn(self, deg, *a):
        """turn DEG [w W]: in place, + left. w W (rad/s, at most 0.7) = a speed for trying; without it the old 0.35 / 0.2."""
        b = self.b
        b.need_rec()
        if not b.arms_hanging():
            self.arms_home()
        w = None
        if len(a) == 2 and a[0] == "w":
            w = float(a[1])
            if not 0.06 <= w <= 0.7:
                raise Fail("turn DEG w W: W between 0.06 and 0.7 rad/s")
        elif a:
            raise Fail("turn DEG [w W]")
        self.backoff(TURN_CLEAR)
        t0 = time.time()
        r = b.turn(math.radians(float(deg)), w=w)
        dt_ = time.time() - t0
        self.leave()
        return "turned %+.0f deg%s" % (math.degrees(r), (" in %.1f s (asked %.2f rad/s)" % (dt_, w)) if w else "")

    def drive(self, m, *a):
        """drive M [v V]: straight, + forward. v V (m/s, at most 0.5) = a speed for trying; without it the old tiers."""
        b = self.b
        b.need_rec()
        if not b.arms_hanging():
            self.arms_home()
        v = None
        if len(a) == 2 and a[0] == "v":
            v = float(a[1])
            if not 0.03 <= v <= 0.5:
                raise Fail("drive M v V: V between 0.03 and 0.5 m/s")
        elif a:
            raise Fail("drive M [v V]")
        t0 = time.time()
        r = b.drive(float(m), v=v)
        dt_ = time.time() - t0
        self.leave()
        return "drove %+.2f m%s" % (r, (" in %.1f s (asked %.2f m/s)" % (dt_, v)) if v else "")

    def start(self):
        b = self.b
        b.need_rec()
        if b.faults():
            raise Fail(f"motor fault {b.faults()}")
        new = b.engage()
        # operator 2026-11-24: the arms stay DOWN through start-up, driving and looking; they come up only at the table for
        # the job itself (start used to raise them to INIT, and the next command lowered them again)
        b.note("开工：接管机器人，双臂保持下垂", "走动和找东西全程垂臂，到桌前干活才抬")
        self.arms_walk()
        self.st.pop("fault_ok", None)
        self.st.pop("tare", None)                           # empty-hand reference for `check`: taken the first time both arms stand at INIT (arms_home)
        if not b.dry:
            b.c.move(T=1.0, wait=False, head=[0.42, 0.0])
        self.st["hold"] = {"left": None, "right": None}
        self.st.pop("scan", None); self.st["docked"] = False
        self.st.pop("patrol", None); self.st["todo"] = []; self.st.pop("point", None); self.st.pop("into_wait", None)
        self.st.pop("table_w", None); self.st.pop("door", None); self.st.pop("points", None)
        self.st.pop("door_press", None)                     # 2026-12-03: a press kept armed for a second press is stale after a restart
        # 2026-11-25 review: a grasp left waiting over a pen / paper / bottle cap (stop button, a job cut off) stayed in the
        # state, and the next `pick go L R` of a bottle would have been read as that grasp's pixel
        self.st.pop("pp_pre", None); self.st.pop("cap_pre", None); self.st.pop("side_pre", None)
        return f"engaged {new} | arms down | lift {b.lift_now:.0f}"

    def inspect(self):
        b = self.b
        b.need_rec()
        import cv2
        b.note("检查会议室：左、中、右各看一眼", "头部转动拍三张，给模型判断电视、灯、门和桌面的整体情况")
        for name, (p, y) in (("left", (0.12, 1.0)), ("center", (0.20, 0.0)), ("right", (0.12, -1.0))):
            b.head_to(p, y)
            V = b.view()
            r = V.rectify()
            b.peek("inspect_" + name, cv2.resize(r["rl"], None, fx=0.75, fy=0.75))
        if not b.dry:
            b.c.move(T=1.2, wait=False, head=[0.42, 0.0])
        return "pictures inspect_left / inspect_center / inspect_right"

    def _table_ahead(self):
        """does the lidar map have the table within 1.3 m straight ahead of the robot?"""
        import cv2
        tab = (self.st.get("map") or {}).get("table")
        if not tab or not tab.get("corners"):
            return False
        try:
            p = self.mpose()
        except BaseException:  # noqa: BLE001
            return False
        c = np.array(tab["corners"], np.float32).reshape(-1, 1, 2)
        for d in (0.6, 0.8, 1.0, 1.3):
            q = (float(p[0] + d * math.cos(p[2])), float(p[1] + d * math.sin(p[2])))
            if cv2.pointPolygonTest(c, q, False) >= 0:
                return True
        return False

    def _scan_map(self, quiet=False, zoom=None):
        """the look at the table where the lidar map knows the table (operator 2026-11-20: the colour segmentation
        "没法用…直接根据大模型自己的视觉去分析"): the table edges come from the lidar map, the picture is the plain top
        view of the table plane with a metric grid - no colour segmentation, no automatic boxes. The agent reads it."""
        b = self.b
        import cv2
        import mrsee
        if not quiet:
            b.note("看桌面", "桌沿用雷达地图；出一张带米制刻度的桌面俯视图，东西由模型自己看图认")
        if not b.arms_hanging() and not (b.at_init("left") and b.at_init("right")):
            self.arms_home()
        elif abs(b.waist) > 0.03:
            b.move(T=max(1.0, abs(b.waist) / 0.3), waist=[0.0])
        self.mpose(fresh=not b.dry)
        b.head_to(0.50, 0.0)
        V = b.view()
        tz = V.table_z(self.st["site"]["table_h"])
        bev, valid = V.bev(tz)
        o, a = self.pose()
        cw = [self.P2W(self.m2p(c)) for c in self.st["map"]["table"]["corners"]]
        cen = np.mean(cw, axis=0)
        edges = []
        for i in range(len(cw)):
            p0, p1 = cw[i], cw[(i + 1) % len(cw)]
            t = (p1 - p0) / max(1e-9, float(np.linalg.norm(p1 - p0)))
            n = np.array([t[1], -t[0]])
            if n @ ((p0 + p1) / 2 - cen) < 0:
                n = -n
            edges.append({"p0": p0.tolist(), "p1": p1.tolist(), "n": n.tolist(), "length": float(np.linalg.norm(p1 - p0))})
        keep = [k for k in (self.st.get("scan") or {}).get("objects", []) if k.get("by") == "agent"] if zoom else []
        self.st["table_w"] = [c.tolist() for c in cw]
        self.st["scan"] = {"t": time.time(), "odom": [float(o[0]), float(o[1]), a], "objects": keep, "edges": edges,
                           "hull_w": [c.tolist() for c in cw], "lift": b.lift_now, "by": "map"}
        d, yerr = self.facing()[:2]
        # the faced edge as the camera sees it: where the wood colour of the top begins, column by column straight ahead
        # (Lab b: wood is yellow, the white steel frame under the board and the grey floor are not). The 25th percentile
        # over the columns: a brochure or a bottle lying at the edge hides it in some columns only (those read far).
        bch = cv2.cvtColor(cv2.GaussianBlur(bev, (5, 5), 0), cv2.COLOR_BGR2LAB)[..., 2].astype(np.float32)
        xs = np.arange(max(mrsee.X0 + 0.004, d - 0.14), d + 0.14, mrsee.RES)
        vs = np.round(np.asarray(mrsee.xy_bev(xs, 0.0)[1], float)).astype(int)
        k = int(round(0.02 / mrsee.RES))
        found = []
        for yc in np.arange(-0.36, 0.361, 0.03):
            ua = int(float(mrsee.xy_bev(0.0, yc + 0.015)[0])); ub = int(float(mrsee.xy_bev(0.0, yc - 0.015)[0]))
            if ua < 0 or ub >= bch.shape[1] or vs.min() < 0 or vs.max() >= bch.shape[0]:
                continue
            if not valid[vs][:, ua:ub].all():
                continue
            prof = bch[vs][:, ua:ub].mean(1)
            best, at = 0.0, None
            for i in range(k + 1, len(prof) - k - 1):
                st_ = float(prof[i + 1:i + k].mean() - prof[i - k:i - 1].mean())
                if st_ > best:
                    best, at = st_, float(xs[i])
            if at is not None and best > 5.0:
                found.append(at)
        txt = "camera: wood edge not found"
        if len(found) >= 6:
            dcam = float(np.percentile(found, 25))
            txt = "lidar outline %.2f, camera wood edge %.2f" % (d, dcam)
            if abs(d - dcam) < 0.12 and dcam < d - 0.005:      # the nearer of the two: never closer to the table than either says
                sh = d - dcam
                for e in edges:
                    n = R2(-self.pose()[1]) @ np.array(e["n"])
                    if n[0] < -0.7:
                        e["p0"] = (np.array(e["p0"]) + sh * np.array(e["n"])).tolist(); e["p1"] = (np.array(e["p1"]) + sh * np.array(e["n"])).tolist()
                d = self.facing()[0]
                txt += " - the camera's is nearer and is used"
        print("TABLE edge %.2f m ahead of the waist axis, robot off square %+.3f rad (%s)" % (d, yerr, txt), flush=True)
        # the picture: plain top view, thin grid every 10 cm with its numbers on the border, the lidar outline as a thin line
        cp = np.array([self.W2P(c) for c in cw])
        if zoom:
            xa, xb, ya, yb = zoom[0] - 0.30, zoom[0] + 0.30, zoom[1] - 0.30, zoom[1] + 0.30
        else:
            xa, xb = max(mrsee.X0, float(cp[:, 0].min()) - 0.12), min(mrsee.X1, float(cp[:, 0].max()) + 0.05)
            ya, yb = max(mrsee.Y0, float(cp[:, 1].min()) - 0.10), min(mrsee.Y1, float(cp[:, 1].max()) + 0.10)
            xb = min(xb, xa + 1.5)
        img = bev.copy()
        lay = img.copy()
        for x in np.arange(math.ceil(mrsee.X0 * 10) / 10, mrsee.X1, 0.1):
            (ua, va), (ub, vb) = mrsee.xy_bev(x, mrsee.Y1), mrsee.xy_bev(x, mrsee.Y0)
            cv2.line(lay, (int(ua), int(va)), (int(ub), int(vb)), (255, 255, 255), 1)
        for y in np.arange(-1.0, 1.01, 0.1):
            (ua, va), (ub, vb) = mrsee.xy_bev(mrsee.X0, y), mrsee.xy_bev(mrsee.X1, y)
            cv2.line(lay, (int(ua), int(va)), (int(ub), int(vb)), (255, 255, 255), 1)
        uu, vv = mrsee.xy_bev(cp[:, 0], cp[:, 1])
        cv2.polylines(lay, [np.c_[uu, vv].astype(np.int32)], True, (0, 220, 0), 1)
        for o_ in self.st["scan"]["objects"]:
            q = self.W2P(o_["w"]); uo, vo = mrsee.xy_bev(q[0], q[1])
            cv2.circle(lay, (int(uo), int(vo)), 9, (0, 0, 255), 1)
        img = cv2.addWeighted(lay, 0.45, img, 0.55, 0)
        ul, vt = mrsee.xy_bev(xb, yb); ur, vb_ = mrsee.xy_bev(xa, ya)
        ul, ur, vt, vb_ = int(max(0, ul)), int(min(img.shape[1], ur)), int(max(0, vt)), int(min(img.shape[0], vb_))
        img = img[vt:vb_, ul:ur]
        sc_ = 2.0 if zoom else max(1.0, 900.0 / max(1, img.shape[1]))
        img = cv2.resize(img, None, fx=sc_, fy=sc_, interpolation=cv2.INTER_LINEAR)
        img = cv2.copyMakeBorder(img, 22, 0, 46, 0, cv2.BORDER_CONSTANT, value=(255, 255, 255))
        for y in np.arange(-1.0, 1.01, 0.1):
            uq = (float(mrsee.xy_bev(0.0, y)[0]) - ul) * sc_ + 46
            if 46 <= uq < img.shape[1] - 30:
                cv2.putText(img, "%+.1f" % y, (int(uq) - 16, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 200), 1, cv2.LINE_AA)
        for x in np.arange(math.ceil(mrsee.X0 * 10) / 10, mrsee.X1, 0.1):
            vq = (float(mrsee.xy_bev(x, 0.0)[1]) - vt) * sc_ + 22
            if 30 <= vq < img.shape[0]:
                cv2.putText(img, "%.1f" % x, (6, int(vq) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 0, 0), 1, cv2.LINE_AA)
        b.peek("scan_zoom" if zoom else "scan_top", img)
        if not zoom:
            b.peek("scan_cam", cv2.resize(V.L, None, fx=0.75, fy=0.75))
        return "picture %s: top view of the table plane, x = m ahead of the waist axis (numbers on the left border), y = m to the left (numbers on top); green line = table outline by the lidar | shows x %.2f..%.2f, y %+.2f..%+.2f | read the things off the picture yourself; `scan X Y` zooms in; `thing X Y H_MM` tells the robot about a tall thing" % (
            "scan_zoom" if zoom else "scan_top", xa, xb, ya, yb)

    def thing(self, x, y, h=200, *a):
        """the agent saw a thing in the scan picture: tell the robot where it stands (P coordinates of the picture) and
        how tall it is. `dock` keeps the hands clear of tall things; `pick ID` takes it."""
        sc = self.st.get("scan")
        if not sc:
            raise Fail("no scan - scan first")
        o, a_ = self.pose()
        if float(np.hypot(o[0] - sc["odom"][0], o[1] - sc["odom"][1])) > 0.015 or abs(wrap(a_ - sc["odom"][2])) > 0.02:
            raise Fail("the robot moved since the scan picture was taken - scan again and read the coordinates off the new picture")
        xy, hh = [float(x), float(y)], float(h) / 1000.0
        ln = float(a[0]) / 1000.0 if a else 0.07
        i = 1 + max([k["id"] for k in sc["objects"]] or [0])
        w = self.P2W(xy).tolist()
        sc["objects"].append({"id": i, "size": [max(ln, 0.06), 0.06], "h": hh, "tall": hh > 0.05, "guess": "bottle" if hh > 0.11 else "small_thing",
                              "bgr": [0, 0, 0], "area_cm2": 36.0, "chroma": 0.0, "dark": False, "w": w, "yaw_w": float(a_),
                              "top_h": hh, "top_w": w + [0.0], "reach": "here", "by": "agent"})
        return "object #%d at x %.2f y %+.2f, %.0f mm tall (told by the agent) | %d objects known" % (i, xy[0], xy[1], hh * 1000, len(sc["objects"]))

    def scan(self, quiet=False, y=None):
        b = self.b
        b.need_rec()
        import cv2
        import mrsee
        if quiet != "auto" and self._table_ahead():
            zoom = None
            if y is not None:
                zoom = (float(quiet), float(y)); quiet = True
            return self._scan_map(quiet is True, zoom)      # writes nothing under the data directory
        # 2026-12-21: the dry-run refusal stands here, not at the top of the verb. `patrol`, `back`, `shift` and `around`
        # end with a quiet scan; where the lidar map knows the table they take the branch above, which writes no file of
        # the site - refusing there made those four verbs fail in every dry run. Only the path below saves scan_last.json.
        self._no_dry_write("scan")
        quiet = quiet is True
        if not quiet:
            b.note("看桌面：量出桌沿和每件东西的位置、大小、朝向", "双目立体 + 俯视图；东西叫什么由模型看图决定")
        if not b.arms_hanging():
            self.arms_home()
        elif abs(b.waist) > 0.03:
            b.move(T=max(1.0, abs(b.waist) / 0.3), waist=[0.0])
        self.backoff(L.BASE_FRONT_P + STANDOFF)
        self.st["docked"] = False
        b.head_to(0.50, 0.0)
        V = b.view()
        # MEASURED 2026-11-20 at the test site: with the window glaring on the table top the stereo put the top at 0.68 m
        # (tape: 0.735) and the plausibility check refused the scan. Where the lidar map says the table is right ahead,
        # the stereo is not asked.
        prior = None
        if self._table_ahead():                             # the table outline of the lidar map, in P
            prior = np.array([self.m2p(c) for c in self.st["map"]["table"]["corners"]])
        scn = mrsee.scan(V, self.st["site"]["table_h"], check=prior is None, prior=prior)
        if not scn.get("ok"):
            b.peek("scan_cam", V.L)
            raise Fail(scn.get("why") or "no table seen in front")
        o, a = self.pose()
        objs = []
        for d in scn["objects"]:
            w = self.P2W(d["xy"])
            e = {k: d[k] for k in ("id", "size", "h", "tall", "guess", "bgr", "area_cm2", "chroma", "dark")}
            e.update(w=w.tolist(), yaw_w=float(d["yaw"] + a), top_h=float(d["top"][2] - scn["table_z"]) if d.get("top") else float(d["h"]),
                     top_w=None if not d.get("top") else self.P2W(d["top"][:2]).tolist() + [0.0])
            if d.get("narrow"):
                ax = np.array([math.cos(d["yaw"]), math.sin(d["yaw"])])
                e["narrow_w"] = self.P2W(np.array(d["xy"]) + d["narrow"] * ax * d["size"][0] / 2).tolist()
            objs.append(e)
        edges = [{"p0": self.P2W(e["p0"]).tolist(), "p1": self.P2W(e["p1"]).tolist(), "n": (R2(a) @ np.array(e["normal"])).tolist(),
                  "length": e["length"]} for e in scn["table"]["edges"]]
        self.st["table_w"] = [self.P2W(p).tolist() for p in scn["table"]["hull"]]
        self.st["scan"] = {"t": time.time(), "odom": [float(o[0]), float(o[1]), a], "objects": objs, "edges": edges,
                           "hull_w": [self.P2W(p).tolist() for p in scn["table"]["hull"]], "lift": b.lift_now}
        cam, bev = mrsee.draw(V, scn)
        hull = np.array(scn["table"]["hull"])
        u, v = mrsee.xy_bev(hull[:, 0], hull[:, 1])
        u0, u1, v0, v1 = int(max(0, u.min() - 60)), int(min(bev.shape[1], u.max() + 60)), int(max(0, v.min() - 20)), int(min(bev.shape[0], v.max() + 90))
        bev = mrsee.axes(bev)[v0:v1, u0:u1]
        b.peek("scan_top", bev); b.peek("scan_cam", cv2.resize(cam, None, fx=0.75, fy=0.75))
        L.jsave(mrsee.public(scn), L.DATA + "/scan_last.json")
        try:
            d, yerr = self.facing()[:2]
            print("TABLE edge %.2f m ahead, off square %+.3f rad, sides %s" % (d, yerr, ", ".join("%.2f m" % e["length"] for e in edges)), flush=True)
        except Fail:
            print("TABLE edge in front not seen", flush=True)
        grp = {"here": [], "next": [], "side": [], "far": []}
        for k, d in enumerate(scn["objects"]):
            tag, det = self.where(d["xy"], d["size"], d["yaw"])
            objs[k]["reach"] = tag
            grp[tag].append(d["id"])
            print("OBJ #%d %s(%s) at x %.2f y %+.2f | %d x %d mm | long axis %+.0f deg | height %d mm | %s%s" % (
                d["id"], d["guess"], NAME_CN.get(d["guess"], "?"), d["xy"][0], d["xy"][1], d["size"][0] * 1000, d["size"][1] * 1000,
                math.degrees(d["yaw"]), d["h"] * 1000, REACH_TXT[tag], (" (" + det + ")") if det else ""), flush=True)
        return "%d objects | within reach here %s | later on this side %s | from another side %s | far %s" % (
            len(objs), grp["here"], grp["next"], grp["side"], grp["far"])

    def shift(self, dist):
        b = self.b
        b.need_rec()
        dist = float(dist)
        b.note("沿桌边挪位 %.2f m（向%s）" % (abs(dist), "左" if dist > 0 else "右"), "底盘不能横移：后退 → 转 90° → 直行 → 转回 → 重新看桌面")
        self.backoff(TURN_CLEAR)
        self.arms_walk()
        sg = 1.0 if dist > 0 else -1.0
        b.turn(sg * math.pi / 2)
        self.way("way", sg)
        b.drive(abs(dist)); b.turn(-sg * math.pi / 2)
        try:
            d = self.facing()[0]
            b.drive(d - (L.BASE_FRONT_P + STANDOFF))
        except Fail:
            pass
        return "moved | " + self.scan(quiet=True)

    def around(self, side, past=0.45):
        b = self.b
        b.need_rec()
        past = float(past)
        d, yerr, n, p0, p1 = self.facing()
        sg = 1.0 if side == "left" else -1.0
        corner = max((p0, p1), key=lambda p: sg * p[1])
        b.note("绕到桌子%s侧" % ("左" if sg > 0 else "右"), "后退 → 转身 → 绕过桌角 → 面向新的桌边 → 重新看桌面")
        self.backoff(TURN_CLEAR)
        d = self.facing()[0]
        self.arms_walk()
        out = TURN_CLEAR                                    # how far outside the next edge the robot drives along it
        b.turn(sg * math.pi / 2)
        self.way("way", sg)
        b.drive(sg * corner[1] + out + WAIST_O)
        b.turn(-sg * math.pi / 2)
        self.way("way2", sg)
        b.drive(d + past)
        b.turn(-sg * math.pi / 2)
        b.drive(out - (L.BASE_FRONT_P + STANDOFF) - 0.10)
        self.st.pop("scan", None)
        return "at the next side | " + self.scan(quiet=True)

    def bin(self, x, y, h=0.30, *a):
        if x == "map":                                      # bin map X Y [H]: coordinates of the lidar map
            import mrmap
            mx, my, h = float(y), float(h), (float(a[0]) if a else 0.30)
            self.st["bin"] = {"w": [float(v) for v in mrmap.map2odom(self.st["map"]["T"], [mx, my])], "m": [mx, my], "h": float(h)}
            return "bin at x %.2f y %+.2f of the map, rim %.2f m above the floor" % (mx, my, float(h))
        w = self.P2W([float(x), float(y)])
        self.st["bin"] = {"w": w.tolist(), "h": float(h)}
        if self.st.get("map"):
            import mrmap
            o, a_ = self.pose()
            T = self.st["map"]["T"]
            mp = mrmap.odom2map(T, [float(w[0]), float(w[1]), 0.0])
            self.st["bin"]["m"] = [float(mp[0]), float(mp[1])]
        return "bin at x %.2f y %+.2f, rim %.2f m above the floor" % (float(x), float(y), float(h))

    def _bin_now(self):
        """the bin in the odometry frame as the map has it now (the map correction moves with every lidar fix)"""
        bn = self.st.get("bin")
        if bn and bn.get("m") and self.st.get("map"):
            import mrmap
            bn["w"] = [float(v) for v in mrmap.map2odom(self.st["map"]["T"], bn["m"])]

    # ---- pick
    def pick(self, i, hand=None, mode=None, *a):
        b = self.b
        b.need_rec()
        words = [v for v in (hand, mode) + a if v is not None]
        hand = next((v for v in words if v in ("left", "right")), None)
        mode = next((v for v in words if v in ("end", "soft", "neck", "screen", "side")), None)
        nums = []
        for v in words:
            try:
                nums.append(float(v))
            except ValueError:
                pass
        if str(i) == "go":                                  # pick go [L R]: second half of a side grasp, centred by the wrist camera
            if self.st.get("pp_pre"):                       # ... or of a pen grasp from above: pick go [U V]
                return self._pick_pp_go(nums)
            if self.st.get("cap_pre"):                      # ... or of a cap pinch over the carton: pick go [U V | mm DX DY]
                return self._pick_cap_go(nums, "mm" in words)
            return self._pick_side_go(nums)
        if str(i) == "ok":                                  # pick ok: the picture shows the paper in the jaws - keep it, stop waiting
            sp = self.st.pop("pp_pre", None)
            if not (sp and sp.get("lifted")):
                raise Fail("nothing was lifted and waiting to be looked at")
            return "kept: %s hand holds the paper" % sp["side"]
        if str(i) == "back":                                # pick back: give the side grasp up from the pre-grasp pose
            pp_ = self.st.get("pp_pre")
            if pp_ and pp_.get("lifted"):                   # a paper grasp that the picture showed empty
                self.st["hold"][pp_["side"]] = None
            cp = self.st.pop("cap_pre", None)
            if cp:                                          # over the carton: straight up with the body first, then the arm
                b.lift_to(min(820.0, b.lift_now + 120.0))
            sp = self.st.pop("side_pre", None) or cp or self.st.pop("pp_pre", None)
            for s_ in ("left", "right"):
                if not self.st["hold"].get(s_):
                    b.to_init(sides=[s_])
            self.turn_waist(0.0)
            return "hands back at INIT" + ("" if sp else " (no side grasp was waiting)")
        def get():
            if str(i) != "pp":
                return self.obj(i)
            # a long flat thing given by two points (the AC remote): first the end to HOLD, then the other end
            pts = self.st.get("points") or []
            if len(pts) < 2:
                raise Fail("pick pp needs two points: first the end to hold (the remote's display end), then the other end (view, point U V 0, point U V 0)")
            e, f = self.W2P(pts[-2]["w"]), self.W2P(pts[-1]["w"])
            Lpp = float(np.linalg.norm(f - e))
            if not 0.06 < Lpp < 0.30:
                raise Fail("the two points are %.0f mm apart - not one long thing" % (Lpp * 1000))
            return {"id": 0, "xy": ((e + f) / 2).tolist(), "yaw": math.atan2(f[1] - e[1], f[0] - e[0]), "size": [Lpp, 0.05], "h": 0.02, "tall": False,
                    "guess": "remote", "top_h": 0.02, "pp_e": e.tolist(), "pp_u": ((f - e) / Lpp).tolist()}
        o = get()
        if "lying" in words:                                # a bottle lying on the table: across the body from above, then mouth up
            if not o.get("pp_e"):
                raise Fail("pick pp HAND lying: the bottle is given by two points - view, point U V 27 on its bottom end, point U V 27 on its cap")
            return self._pick_lying(hand, nums)
        # crumpled paper pointed at: stop above it and look through the wrist camera first, like a pen (operator 2026-11-24)
        soft_look = mode == "soft" and str(i) == "p" and "old" not in words
        self.wrist_safe = bool(o.get("pp_e")) or soft_look
        pen = "pen" in words and bool(o.get("pp_e"))
        look = "look" in words and bool(o.get("pp_e")) and not pen      # 2026-11-26 night: the remote also stops above and waits
        if pen:
            o["guess"] = "marker"
        if soft_look:
            o["guess"] = "paper"
        if mode == "side" or (mode is None and o["tall"] and o["h"] > 0.11):
            return self._pick_side(i, o, hand, (nums[0] if nums else 0.0) / 1000.0)
        if mode == "screen":
            pt = self.st.get("point") or {}
            if i == "p" or pt.get("t", 0) < self.st["scan"]["t"] or "w" not in pt:
                raise Fail("point at the face-up remote's display end after the current scan")
            if (hand and self.st["hold"].get(hand)) or all(self.st["hold"].values()):
                raise Fail("a free hand is required for the remote")
        free = str(i) == "p" and mode == "neck"             # a bottle cap pointed at, not necessarily on the table
        if free and "old" not in words:                     # 2026-11-24: the carton pinch with the wrist-camera look (`old` = the 11-20 code below, never run)
            return self._pick_cap(hand or "right")
        if free:
            zf = float(self.st["point"]["z_floor"])
            bh = float(self.st["site"]["bottle_h"])
            o.update(tall=True, h=bh, top_h=bh, guess="bottle", size=[0.06, 0.06])
        elif (pen or look) and (not self.st.get("docked") or not 0.42 <= o["xy"][0] <= 0.54):
            # 2026-11-26 night (operator: things laid out by hand are never in the same place): the robot takes its distance
            # from the pointed thing - not nearer than 0.47 m ahead of the waist axis (the pen grasps that worked were at 0.46-0.50) - instead of the agent tuning `site gap`
            print("  dock:", self.dock(keep=[(self.P2W(np.array(o["xy"], float)), 0.47)]), flush=True)
            o = get()
            if pen:
                o["guess"] = "marker"
        elif not self.st.get("docked"):
            print("  dock:", self.dock(), flush=True)
            o = get()
        self.arms_home()
        Lg, Wd, h = o["size"][0], o["size"][1], o["h"]
        if mode == "screen":
            axis = np.array([math.cos(o["yaw"]), math.sin(o["yaw"])])
            offset = self.W2P(pt["w"]) - o["xy"]
            along = float(offset @ axis)
            if (o["tall"] or Lg <= 0.08 or Wd > 0.058 or h <= 0 or
                    abs(offset @ np.array([-axis[1], axis[0]])) > Wd / 2 or
                    not Lg * 0.18 < abs(along) <= Lg * 0.55):
                raise Fail("need a measured flat remote and a point near its display end")
            screen_axis = axis * np.sign(along)
            o["guess"] = "remote"
        # the hand works best at the height it has over the table at the working lift: for a grasp high above the
        # table (a bottle neck) the whole body goes up by that much
        up = (o.get("top_h", h) - 0.06) * 1000.0 * float(os.environ.get("MR_NECK_LIFT", "1")) if (o["tall"] and h > 0.11) else 0.0
        if free:                                            # the same hand height relative to the cap, wherever the cap is
            up = (zf - self.st["site"]["table_h"] - 0.06) * 1000.0
        want = float(np.clip(self.st["site"]["work_lift"] + (up if free else max(0.0, up)), 0, 820))
        if abs(b.lift_now - want) > 15:
            self.arms_carry()
            b.lift_to(want)
        tz = b.table_z()
        if o["tall"] and h > 0.11:                              # upright bottle: take it by the neck from above
            kind, xy = "neck", np.array(o["top"][:2])
            z = tz + o["top_h"] - 0.035
            width, yaws = 40.0, [math.pi / 2, 0.0]            # 66 mm open (was 56: a 1.3 cm margin either side of the neck was too little, 2026-11-20)
            across = "any"
            if free:                                        # cap height from the point itself; bottles may stand packed: narrower opening
                z = zf - (L.PELVIS_Z0 + b.lift_now / 1000.0) - 0.035
                width = 20.0
        else:
            kind = "flat"
            xy = np.array(o["xy"], float)
            if mode == "soft":                              # crumpled paper and the like: it gives way, so size does not matter
                width, yaws, across = 40.0, [o["yaw"] + math.pi / 2, o["yaw"]], "width"
            elif Wd * 1000 <= 58:
                width, yaws, across = Wd * 1000, [o["yaw"] + math.pi / 2], "width"
            elif Lg * 1000 <= 58:
                width, yaws, across = Lg * 1000, [o["yaw"]], "length"
            else:
                raise Fail(f"object {i} is {Lg * 1000:.0f} x {Wd * 1000:.0f} mm - wider than the jaws (66 mm): "
                           f"`pick {i} soft` if it is soft (paper), else align")
            z = tz + max(0.004, (h if h > 0 else 0.015) - 0.035)
            if mode == "screen":
                xy = xy + screen_axis * (Lg / 2 - 0.025)
                z = tz + h / 2
            if mode == "soft":
                z = tz + 0.012
            if mode == "end" and Lg > 0.08:                     # near the end that is closer to the robot
                u = np.array([math.cos(o["yaw"]), math.sin(o["yaw"])])
                e = xy + u * (Lg / 2 - 0.03); f = xy - u * (Lg / 2 - 0.03)
                xy = e if np.linalg.norm(e) < np.linalg.norm(f) else f
            if o.get("pp_e"):                               # pick pp [IN_MM] [DX_MM DY_MM]: IN_MM from the first-pointed end, then a hand correction
                xy = np.array(o["pp_e"]) + np.array(o["pp_u"]) * ((nums[0] if nums else 40.0) / 1000.0)
                if len(nums) >= 3:
                    xy = xy + np.array([nums[1], nums[2]]) / 1000.0
                if len(nums) >= 4:                          # 4th number: fingertips this many mm above the table (the thing then sticks out past the fingertips)
                    z = tz + nums[3] / 1000.0
        name = NAME_CN.get(o["guess"], "物体")
        b.note(f"拿 {i} 号（{name}）", "位置 x %.2f y %+.2f，%s，张口 %d mm" % (xy[0], xy[1], "捏瓶颈" if kind == "neck" else "从上往下夹", min(66, width + 26)))
        b.gaze(np.r_[xy, z])
        # the hand the right way round for a grasp from above: wrist camera on the far side, as when the wrist simply bends down
        # from the carry pose (operator 2026-11-23: the grasp of 18:16 was with the hand turned over)
        # the first-pointed end (the display end of a remote) goes to the camera side of the hand: display end far = the plain
        # grasp straight down, display end near = the hand turned over (operator 2026-11-23)
        self.hand_up = (np.r_[-np.array(o["pp_u"]), 0.0] if o.get("pp_u") else np.array([1.0, 0.0, 0.0])) if kind == "flat" else None
        if pen:                                             # a pen has no display side: the wrist camera always on the far side
            u3 = np.r_[np.array(o["pp_u"]), 0.0]           # (operator 2026-11-24: never the hand turned over), whichever end was pointed first
            self.hand_up = u3 if float(u3[:2] @ xy) >= 0 else -u3
        side, q, tilt, yaw, w = self.reach(xy, z, yaws, hand, clear=-0.02)
        self.turn_waist(w)
        A = self.arms()
        try:                                                # the posture nearest INIT first: reach straight out and down, no winding of the forearm
            q, tilt = self._top_at(A, side, xy, z, yaw, -0.02, seeds=[np.array(mrarm.INIT[side], float)])
        except Fail:
            q, tilt = self._top_at(A, side, xy, z, yaw, -0.02)
        qp, _ = A.ik(side, A.tip(side, q) + np.array([0, 0, PRE_UP]), A.dex(side, q)[:3, 0], A.dex(side, q)[:3, 1], [q], clear=0.0, pos_tol=0.006, fixed_sign=True)
        if qp is None:                                      # fixed_sign takes the closing axis as given: try the other sense, same hand side
            qp, _ = A.ik(side, A.tip(side, q) + np.array([0, 0, PRE_UP]), A.dex(side, q)[:3, 0], -A.dex(side, q)[:3, 1], [q], clear=0.0, pos_tol=0.006, fixed_sign=True, zdir=self.hand_up)
        if qp is None:
            qp, _ = self._top_at(A, side, xy, z + PRE_UP, yaw, 0.0, seeds=[q])
        dq = float(np.abs(np.asarray(qp, float) - np.asarray(q, float)).max())
        print("  pre-grasp pose to grasp pose: largest joint step %.2f rad" % dq, flush=True)
        if dq > 0.9:                                        # 2026-11-23 18:23: a pre pose in another arm posture made the 9 cm descent a 1.8 rad swing
            raise Fail("%s hand: the pose above the thing is in a different arm posture than the grasp (%.1f rad apart) - try the other hand or another station" % (side, dq))
        fd = A.dex(side, q)[:3, 0]
        print("  plan: hand %s | waist %+.2f | lift %.0f | closing yaw %.0f deg | finger lean %.0f deg | fingers point (%.2f %.2f %.2f) | tip planned x %.3f y %+.3f, %.0f mm above the table" % (
            side, b.waist, b.lift_now, math.degrees(yaw), math.degrees(tilt), fd[0], fd[1], fd[2], A.tip(side, q)[0], A.tip(side, q)[1], (A.tip(side, q)[2] - tz) * 1000), flush=True)
        print("  wrist roll / pitch / yaw at the grasp %+.2f %+.2f %+.2f, above it %+.2f %+.2f %+.2f (keep inside %.2f / %.2f / %.2f)" % (
            tuple(np.asarray(q, float)[4:7]) + tuple(np.asarray(qp, float)[4:7]) + WRIST_SAFE), flush=True)
        st_note = ""
        if o.get("pp_e") and (pen or look):                 # 2026-12-01: where along the table edge would the wrist have room? (advice only)
            try:
                st_line, st_note = self._pp_stance(A, side, o, (nums[0] if nums else 40.0) / 1000.0, z, pen, q, qp, tilt)
                print(st_line, flush=True)
            except Exception as e_:  # noqa: BLE001  (advice must never stop a grasp)
                print("  stance: not worked out (%s)" % str(e_)[:80], flush=True)
        b.set_grip(side, L.reading_for(side, min(66.0, width + 26.0)), T=0.6)
        self.go_arm(side, qp, A, speed=0.75)
        time.sleep(0.25)
        if not b.dry and kind == "flat":
            self._wrist_pic(side, "wrist_pre", [np.r_[xy, tz]])      # the hand 9 cm above the thing, jaws open: is it between the fingers?
        if pen or soft_look or look:
            # stop here, 9 cm above the pen, and LOOK (operator 2026-11-24: a point from the head camera is 1-2.5 cm off - twice
            # a finger came down on the pen and rolled it away). The agent reads wrist_pre and answers with pick go U V / pick go.
            mm = self._jaws_to(side, 66.0)
            if not b.dry:
                self._wrist_pic(side, "wrist_pre", [np.r_[xy, tz]])
            self.st["pp_pre"] = {"side": side, "q": np.asarray(q, float).tolist(), "qp": np.asarray(qp, float).tolist(), "xy": np.asarray(xy, float).tolist(),
                                 "z": float(z), "mid": [float(v) for v in o["xy"]], "yaw": float(o["yaw"]), "close_yaw": float(yaw), "tilt": float(tilt),
                                 "size": o["size"], "h": h, "n": 0, "t": time.time(),
                                 "what": "paper" if soft_look else ("remote" if look else "marker"), "ray_h": 0.03 if soft_look else (0.022 if look else 0.009)}
            T_ = A.dex(side, qp)
            if look:
                return ("WAITING 9 cm above the remote (hand %s, jaws %.0f mm, wrist camera side points x %+.2f y %+.2f) | picture wrist_pre: red cross = where the model has the grasp point, "
                        "green line = middle of the jaws | the remote lies in the middle between the two fingers -> pick go ; it does not -> pick go U V (pixel ON the remote where the jaws should close) ; give up -> pick back") % (
                            side, mm, T_[0, 2], T_[1, 2]) + st_note
            if soft_look:
                return ("WAITING 9 cm above the paper (hand %s, jaws %.0f mm, wrist camera side points x %+.2f y %+.2f) | picture wrist_pre: red cross = where the model has the grasp point, "
                        "green line = middle of the jaws | the paper is in the middle between the two fingers -> pick go ; it is not -> pick go U V (pixel on the MIDDLE of the paper ball) ; give up -> pick back") % (
                            side, mm, T_[0, 2], T_[1, 2])
            return ("WAITING 9 cm above the pen (hand %s, jaws %.0f mm, wrist camera side points x %+.2f y %+.2f) | picture wrist_pre: red cross = where the model has the grasp point, "
                    "green line = middle of the jaws | the pen is in the middle between the two fingers -> pick go ; it is not -> pick go U V (pixel ON the pen where the jaws should close) ; give up -> pick back") % (
                        side, mm, T_[0, 2], T_[1, 2]) + st_note
        tau0 = np.array(b.state()["tau_est"][side], float)
        if "feel" in words and kind == "flat" and not b.dry:    # pick pp HAND ... feel: settled 8 mm steps down to the table
            r = self._feel_down(A, side, q, qp)
        else:
            r = b.move(T=1.1, contact=0.05 if kind == "flat" else None, **{side: q})
        if not b.dry and kind == "flat":
            self._wrist_pic(side, "wrist_grasp", [np.r_[xy, tz]])
        touched = r == "contact"
        if not b.dry:
            time.sleep(0.2)
            tp = self.arms().tip(side, b.q(side))
            print("  at the grasp: tip by the joint readings x %.3f y %+.3f, %.0f mm above the table (asked x %.3f y %+.3f, %.0f mm) | waist %+.3f | joint error max %.3f rad" % (
                tp[0], tp[1], (tp[2] - b.table_z()) * 1000, xy[0], xy[1], (z - tz) * 1000, b.waist, float(np.abs(b.q(side) - q).max())), flush=True)
            try:
                import mrsee
                V = b.view(); img = mrsee.ticks(V.rectify()["rl"])
                self._mark_tips(V, img, target=np.r_[xy, z], tag="grasp")
                b.peek("grasp", img)
            except Exception as e:  # noqa: BLE001
                print("  grasp picture failed:", e, flush=True)
        held, wmm, rd = b.close_on(side)
        if not held:
            b.set_grip(side, L.reading_for(side, min(66.0, width + 26.0)), T=0.4)
            b.move(T=0.9, **{side: qp})
            b.to_init(sides=[side])
            raise Fail(f"jaws closed on nothing at object {i} (reading {rd:.2f}) - scan again")
        b.move(T=0.9, **{side: qp})
        time.sleep(0.35)
        held = b.still_held(side)
        tau1 = np.array(b.state()["tau_est"][side], float)
        grams = self._grams(A, side, qp, tau1 - tau0)
        if not held:
            b.to_init(sides=[side])
            raise Fail(f"object {i} slipped out while lifting - scan again")
        u = np.array([math.cos(o["yaw"]), math.sin(o["yaw"])])
        self.st["hold"][side] = {"id": o["id"], "what": o["guess"], "kind": kind, "h": h, "top_h": o.get("top_h", h), "size": o["size"],
                                 "dz": float(z - tz), "across": across, "width_mm": wmm, "grams": grams, "t": time.time(),
                                 "long": float((np.array(o["xy"]) - xy) @ u),
                                 "long_dir": (A.dex(side, q)[:3, :3].T @ np.r_[np.array(o["xy"]) - xy, 0.0]).tolist(),
                                 "lean_deg": float(math.degrees(tilt)), "long_sign": float(np.sign(np.r_[np.array(o["xy"]) - xy, 0.0] @ A.dex(side, q)[:3, 2])), "close_yaw_rel": float(wrap(yaw - o["yaw"], math.pi))}
        if mode == "screen":
            # Rigid object frame measured at grasp: display direction, button-face normal and lower-end centre.
            rotation = A.dex(side, q)[:3, :3]
            lower = np.r_[np.array(o["xy"]) - screen_axis * Lg / 2, tz + h / 2]
            self.st["hold"][side]["remote_grasp"] = {
                "up": (rotation.T @ np.r_[screen_axis, 0.0]).tolist(),
                "face": rotation.T[:, 2].tolist(),
                "bottom": (rotation.T @ (lower - A.tip(side, q))).tolist()}
        self.gone(i)
        b.gaze(A.tip(side, qp))
        return f"held True | hand {side} | width {wmm:.0f} mm | weight about {grams:.0f} g | touched table {touched} | finger lean {math.degrees(tilt):.0f} deg"

    # ---- a bottle lying on the table (2026-11-26)
    def _lying_plan(self, c, u, hand=None):
        """hand and postures for a lying bottle whose middle is at c (P) and whose cap end lies toward u (unit, P):
        fingers down (leaning along the bottle), jaws across it, wrist-camera side toward the CAP - so that the side-carry
        pose (fingers forward, camera side up) has the bottle standing mouth up. The three wrist joints stay inside
        WRIST_SAFE. The body height is chosen too (LYING_LIFTS). Of the postures found the calmest wins: near INIT, wrist
        away from its limits, a short turn to the carry pose. -> dict(side, lift, q, qp, qh, qc, tilt, p)"""
        b = self.b
        self.wrist_safe = True
        cy = math.atan2(u[1], u[0]) + math.pi / 2
        p = float(SIDE_PITCH[0])
        best, why = None, "no posture"
        ext = abs(float(u[0])) * 0.085                      # how far the bottle reaches toward the robot from its middle
        for up_ in LYING_LIFTS:
            lift = float(np.clip(self.st["site"]["work_lift"] + up_, 0.0, 800.0))
            if up_ < 25.0 and c[0] - ext < 0.35:          # at the low lift the wrist of a hand at INIT passes 6-7 cm over the table up to x 0.335
                why = "the bottle's near end is too close for the low body height"
                continue
            tz = b.table_z(lift)
            A = self._ws(mrarm.Arms(b.cal, tz, self._edge(), b.waist))
            for sd in ([hand] if hand else ["left", "right"]):
                if self.st["hold"].get(sd):
                    why = f"the {sd} hand holds something"
                    continue
                o_ = "right" if sd == "left" else "left"
                other = A.spheres(o_, b.q(o_))
                I = np.array(mrarm.INIT[sd], float)
                try:
                    qc = self._carry_q(sd, p)
                except Fail as e:
                    why = str(e)
                    continue
                for tilt in (0.6, 0.5, 0.4, 0.25, 0.0):
                    for ln in ((u, -u) if tilt else (u,)):
                        q, info = A.top(sd, c, tz + LYING_Z, cy, tilt=tilt, lean=ln, seeds=[I], clear=-0.02, other=other, ang_tol=6.0, zdir=np.r_[u, 0.0])
                        if q is None:
                            why = f"{sd} hand, lift {lift:.0f}: {info}"
                            continue
                        far = float(np.abs(q - I).max())
                        # the pose 9 cm above: the same lean, or leaning further (MEASURED offline 2026-11-26: straight above a calm
                        # grasp the wrist stood at roll -1.48 / pitch 0.66 / yaw 1.15, all three at the edge; leaning 0.15 more: calm)
                        for tp in (tilt, tilt + 0.15, tilt + 0.3, tilt + 0.45):
                            qp, info = A.top(sd, c, tz + LYING_Z + PRE_UP, cy, tilt=tp, lean=ln, seeds=[q], clear=0.0, other=other, ang_tol=6.0, zdir=np.r_[u, 0.0])
                            if qp is None:
                                why = f"{sd} hand, lift {lift:.0f}: no pose 9 cm above the grasp ({info})"
                                continue
                            step = float(np.abs(qp - q).max())
                            if step > 0.9:
                                why = f"{sd} hand, lift {lift:.0f}: the pose 9 cm above the grasp is in another arm posture ({step:.1f} rad apart)"
                                continue
                            # how far the fingertip leaves the vertical line on the joint-space way down (the jaws leave 5 mm a side)
                            drift = max(float(np.linalg.norm(A.tip(sd, qp + (q - qp) * f)[:2] - np.asarray(c, float)[:2])) for f in np.linspace(0.0, 1.0, 9))
                            turn = float(np.abs(qc - qp).max())
                            wr = float(np.abs(np.r_[q[4:7], qp[4:7]] / np.r_[WRIST_SAFE, WRIST_SAFE]).max())
                            cost = far + 0.5 * step + 0.3 * turn + (3.0 * (wr - 0.8) if wr > 0.8 else 0.0) + 60.0 * max(0.0, drift - 0.004)
                            if best is None or cost < best["cost"]:
                                Tp = A.dex(sd, qp)
                                qh, _ = A.ik(sd, A.tip(sd, qp) + np.array([0, 0, 0.06]), Tp[:3, 0], Tp[:3, 1], [qp], clear=0.0, other=other, pos_tol=0.008, fixed_sign=True)
                                if qh is not None and float(np.abs(qh - qp).max()) > 0.7:
                                    qh = None
                                best = {"side": sd, "lift": lift, "q": q, "qp": qp, "qh": qh, "qc": qc, "tilt": tilt, "tilt_up": tp, "p": p, "cost": cost,
                                        "far": far, "turn": turn, "step": step, "drift": drift}
        if best is None:
            raise Fail("no posture for the lying bottle at x %.2f y %+.2f, cap toward %+.0f deg (%s) - it wants the bottle's middle 0.40-0.44 m ahead and "
                       "0.20-0.26 m to the side, in front of a shoulder; cap pointing to the left: right hand, to the right: left hand. Move the robot (go / shift), point again" % (
                           c[0], c[1], math.degrees(math.atan2(u[1], u[0])), why))
        return best

    def _pick_lying(self, hand, nums):
        """pick pp [left|right] lying [IN_MM], first half: to 9 cm above the middle of the body, jaws open across the bottle,
        wrist picture, WAIT (operator 2026-11-26: an empty bottle is light, the jaws push it away at the slightest touch -
        so the wrist camera centres the jaws before they come down, as for a pen)."""
        b = self.b
        o = self.obj("pp")
        cw = self.P2W(np.array(o["xy"], float))
        near_end = min(float(np.array(o["pp_e"])[0]), float((np.array(o["pp_e"]) + np.array(o["pp_u"]) * o["size"][0])[0]))
        if not self.st.get("docked") or not (LYING_X - 0.06 <= o["xy"][0] <= LYING_X + 0.04):
            print("  dock:", self.dock(keep=[(cw, LYING_X)]), flush=True)
            o = self.obj("pp")
        self.arms_home()
        o = self.obj("pp")
        e, u, Lb = np.array(o["pp_e"], float), np.array(o["pp_u"], float), float(o["size"][0])
        if not 0.11 < Lb < 0.24:
            raise Fail("the two points are %.0f mm apart - a bottle is 150-180 mm long: point U V 27 on the middle of the bottom end, then on the cap" % (Lb * 1000))
        s_in = float(np.clip(nums[0] / 1000.0 if nums else 0.5 * Lb, 0.04, Lb - 0.04))
        c = e + u * s_in
        pl = self._lying_plan(c, u, hand)
        side, q, qp, qc = pl["side"], pl["q"], pl["qp"], pl["qc"]
        if abs(b.lift_now - pl["lift"]) > 15:               # the body height the plan chose (hands at INIT, nothing in them)
            self.arms_carry()
            b.lift_to(pl["lift"])
        tz = b.table_z()
        A = self.arms()
        b.note("拿倒着的空瓶：从上往下横着夹瓶身", "瓶子中段在 x %.2f y %+.2f，瓶盖朝 %+.0f°，%s手；先停在上方 9 cm 看腕部图" % (
            c[0], c[1], math.degrees(math.atan2(u[1], u[0])), "左" if side == "left" else "右"))
        b.gaze(np.r_[c, tz + 0.03])
        T = A.dex(side, q)
        print("  plan: hand %s | lift %.0f | bottle %.0f mm long, middle x %.3f y %+.3f, cap toward %+.0f deg, grasp %.0f mm from the bottom end | finger lean %.0f deg | "
              "fingers point (%.2f %.2f %.2f), camera side (%.2f %.2f %.2f) | tip planned %.0f mm above the table" % (
                  side, b.lift_now, Lb * 1000, c[0], c[1], math.degrees(math.atan2(u[1], u[0])), s_in * 1000, math.degrees(pl["tilt"]),
                  T[0, 0], T[1, 0], T[2, 0], T[0, 2], T[1, 2], T[2, 2], (A.tip(side, q)[2] - tz) * 1000), flush=True)
        print("  wrist roll / pitch / yaw at the grasp %+.2f %+.2f %+.2f, above it %+.2f %+.2f %+.2f, in the carry pose (mouth up) %+.2f %+.2f %+.2f (keep inside %.2f / %.2f / %.2f)" % (
            tuple(q[4:7]) + tuple(qp[4:7]) + tuple(qc[4:7]) + WRIST_SAFE), flush=True)
        print("  largest joint step: INIT -> grasp %.2f rad, above -> grasp %.2f rad (fingers lean %.0f deg above, %.0f deg at the grasp; fingertip drifts %.0f mm sideways on the way down), lifted -> carry pose %.2f rad" % (
            pl["far"], pl["step"], math.degrees(pl["tilt_up"]), math.degrees(pl["tilt"]), pl["drift"] * 1000, pl["turn"]), flush=True)
        print("  joints: grasp %s | above %s | carry %s" % (np.round(q, 2).tolist(), np.round(qp, 2).tolist(), np.round(qc, 2).tolist()), flush=True)
        if near_end < 0.33:
            print("  note: the bottle's near end is only %.2f m ahead - the wrist of a hand at INIT passes 6-7 cm above the table there" % near_end, flush=True)
        mm = self._jaws_to(side, 66.0)
        if pl["qh"] is not None:                             # arrive from above: the plain joint move could dip toward the bottle
            self.go_arm(side, pl["qh"], A, speed=0.7)
        self.go_arm(side, qp, A, speed=0.6)
        time.sleep(0.4)
        if not b.dry:
            self._wrist_pic(side, "wrist_pre", [np.r_[c, tz + LYING_TOP]])
        self.st["pp_pre"] = {"side": side, "q": np.asarray(q, float).tolist(), "qp": np.asarray(qp, float).tolist(), "xy": np.asarray(c, float).tolist(),
                             "z": float(tz + LYING_Z), "mid": [float(v) for v in c], "yaw": float(math.atan2(u[1], u[0])),
                             "close_yaw": float(math.atan2(u[1], u[0]) + math.pi / 2), "tilt": float(pl["tilt"]), "size": [Lb, 0.055], "h": 0.055, "n": 0, "t": time.time(),
                             "what": "bottle", "ray_h": LYING_TOP, "qc": np.asarray(qc, float).tolist(), "p": pl["p"], "len": Lb, "s_in": s_in}
        return ("WAITING 9 cm above the lying bottle (hand %s, jaws %.0f mm, wrist camera side points x %+.2f y %+.2f = toward the cap) | picture wrist_pre: red cross = where the model has "
                "the bottle's ridge, green line = middle of the jaws | the body of the bottle lies in the middle between the two fingers -> pick go ; it does not -> "
                "pick go U V (pixel on the RIDGE of the bottle, mid-body) ; give up -> pick back") % (side, mm, T[0, 2], T[1, 2])

    def _lying_up(self, A, side, sp, wmm, touched):
        """the lifted bottle is turned mouth up: the hand goes to the side-carry pose, and the hold is recorded as a side
        hold - go, drop, place then treat it like a bottle taken from the side"""
        b = self.b
        qc = np.array(sp["qc"], float)
        b.note("把瓶子转成瓶口朝上", "手转到侧夹的携带姿态：手指朝前、腕部相机一侧朝上，瓶子立在手里")
        self.wrist_safe = False                             # the carry pose is the side grasp's own (wrist pitch 0.70)
        A = self.arms()
        self.go_arm(side, qc, A, speed=0.5)
        time.sleep(0.5)
        if not b.dry and not b.still_held(side):
            b.to_init(sides=[side])
            raise Fail("the bottle slipped out while the hand turned it mouth up - view, where is it now")
        Lb = float(sp.get("len", 0.16))
        self.st["hold"][side] = {"id": 0, "what": "bottle", "kind": "side", "h": Lb, "top_h": Lb, "size": [0.06, 0.06], "dz": float(sp.get("s_in", 0.5 * Lb)),
                                 "across": "any", "width_mm": wmm, "grams": 0.0, "t": time.time(), "long": 0.0, "long_sign": 0.0,
                                 "close_yaw_rel": 0.0, "carry_q": qc.tolist(), "p": float(sp.get("p", SIDE_PITCH[0])), "was_lying": True}
        b.gaze(A.tip(side, qc))
        return ("held True | hand %s | lying bottle taken across its body, width %.0f mm, felt the table %s | turned into the carry pose | LOOK at head: the bottle "
                "stands in the hand, mouth UP -> go bin_a, drop %s ; mouth down or gone -> say so, do not drop") % (side, wmm, touched, side)

    def _pick_pp_go(self, nums):
        """pick go U V : put the middle of the jaws over the pixel (U, V) of wrist_pre (a point ON the pen), new picture, waits
        again.   pick go : down in settled 8 mm steps until the table is felt, close, lift 9 cm."""
        b = self.b
        sp = self.st["pp_pre"]
        side = sp["side"]
        self.wrist_safe = True
        soft = sp.get("what") == "paper"
        bottle = sp.get("what") == "bottle"
        remote = sp.get("what") == "remote"
        if soft and sp.get("lifted"):                       # trying again after a lift that came up empty
            self.st["hold"][side] = None
            sp["lifted"] = False
            self._jaws_to(side, 66.0)
        A = self.arms()
        tz = b.table_z()
        q, qp = np.array(sp["q"], float), np.array(sp["qp"], float)
        T = A.dex(side, q)
        X, Y = T[:3, 0], T[:3, 1]
        t0 = A.tip(side, q)
        if len(nums) >= 2:
            cn = self._wrist_ray(side, nums[0], nums[1], tz + float(sp.get("ray_h", 0.009)))[:2]
            d = cn - A.tip(side, b.q(side))[:2] if not b.dry else cn - t0[:2]
            name = "bottle" if bottle else ("remote" if remote else ("paper" if soft else "pen"))
            if float(np.linalg.norm(d)) > 0.07:
                raise Fail("that puts the %s %+.0f mm ahead / %+.0f mm left of the jaws - too much for a correction: pick back, view, point again" % (name, d[0] * 1000, d[1] * 1000))
            # 2026-12-01: see pp_shift. The pose above may keep its own attitude (it is planned within 6 deg of the grasp attitude,
            # the correction asked for 4 and refused every step of the remote on 2026-11-30 evening); when the whole step has no
            # posture the hand goes as far toward it as there is one. The "half the step" of 11-30 night is gone: offline it was
            # refused wherever the whole step was.
            d_asked = d
            qn, qpn, d, how = pp_shift(A, side, q, qp, d_asked, own_above=bottle)
            if qn is None:
                raise Fail(f"{side} hand cannot stand over that point, nor part of the way to it ({how}) - if the {name} already lies between the fingers: pick go ; else pick back, then stand differently")
            if how:
                print("  correction%s" % how, flush=True)
            pn = t0 + np.r_[d, 0.0]
            print("  wrist roll / pitch / yaw at the grasp %+.2f %+.2f %+.2f, above it %+.2f %+.2f %+.2f" % (tuple(qn[4:7]) + tuple(qpn[4:7])), flush=True)
            b.note("腕部相机对瓶身" if bottle else "腕部相机对笔", "手挪 %+.0f mm（前后）、%+.0f mm（左右），再看一次" % (d[0] * 1000, d[1] * 1000))
            b.move(T=max(0.8, float(np.linalg.norm(d)) / 0.03), **{side: qpn})
            time.sleep(0.6)
            sp.update(q=np.asarray(qn, float).tolist(), qp=np.asarray(qpn, float).tolist(), xy=pn[:2].tolist(),
                      mid=(np.array(sp["mid"]) + d).tolist(), n=int(sp.get("n", 0)) + 1)
            if not b.dry:
                time.sleep(0.8)
                try:                                        # 2026-11-26: the first frame after the move was the old one - take it and drop it
                    L.sc.snap("wrist_%s_raw" % side)
                    time.sleep(0.3)
                except Exception:  # noqa: BLE001
                    pass
                self._wrist_pic(side, "wrist_pre", [np.r_[pn[:2], tz + (LYING_TOP if bottle else 0.0)]])
            return "WAITING again: the hand moved %+.0f mm ahead, %+.0f mm left%s | new picture wrist_pre (if it looks exactly like the one before, it is a stale frame: look at the live page) | the %s between the fingers -> pick go ; not yet -> pick go U V again" % (
                d[0] * 1000, d[1] * 1000, how, name)
        xy, z = np.array(sp["xy"], float), float(sp["z"])
        b.gaze(np.r_[xy, z])
        if not b.dry and L.open_mm(side, b.grip(side)) < 58.0:
            self._jaws_to(side, 66.0)
        b.note("夹纸团" if soft else ("夹倒着的瓶子" if bottle else ("夹遥控器" if remote else "夹笔")), "手直着往下，分小步停稳、碰到桌面就停，再合爪")
        tau0 = np.array(b.state()["tau_est"][side], float)
        r = self._feel_down(A, side, q, qp, lowest=0.0 if remote else 0.024) if not b.dry else b.move(T=1.1, **{side: q})
        touched = r == "contact"
        if not b.dry:
            self._wrist_pic(side, "wrist_grasp", [np.r_[xy, tz]])
            tp = A.tip(side, b.q(side))
            print("  at the grasp: tip by the joint readings x %.3f y %+.3f, %.0f mm above the table (asked x %.3f y %+.3f, %.0f mm) | felt the table %s" % (
                tp[0], tp[1], (tp[2] - tz) * 1000, xy[0], xy[1], (z - tz) * 1000, touched), flush=True)
        if bottle and touched and not b.dry and (A.tip(side, b.q(side))[2] - tz) > 0.032:
            # stopped well above the table: a finger stands ON the bottle, not beside it. Do not close - back up and look again
            b.move(T=0.9, **{side: qp})
            time.sleep(0.5)
            self._wrist_pic(side, "wrist_pre", [np.r_[xy, tz + LYING_TOP]])
            raise Fail("the hand met something %.0f mm above the table - a finger came down on the bottle. Jaws not closed; the hand is back 9 cm above, still WAITING: "
                       "look at wrist_pre (is the bottle still there?), then pick go U V or pick back" % ((A.tip(side, b.q(side))[2] - tz) * 1000))
        held, wmm, rd = b.close_on(side)
        if soft:
            # crumpled tissue squashes to almost nothing: the jaw reading cannot tell it from empty jaws (2026-11-24: read 0.55,
            # the code let go of a ball it had). Never let go here: stay closed, lift, and the agent looks at the picture.
            b.move(T=0.9, **{side: qp})
            time.sleep(0.5)
            if not b.dry:
                self._wrist_pic(side, "wrist_lift", [np.r_[xy, tz]])
            sp["lifted"] = True
            self.st["hold"][side] = {"id": 0, "what": "paper", "kind": "flat", "h": sp["h"], "top_h": sp["h"], "size": sp["size"],
                                     "dz": float(z - tz), "across": "width", "width_mm": wmm, "grams": 0.0, "t": time.time(),
                                     "long": 0.0, "long_dir": [0.0, 0.0, 0.0], "lean_deg": float(math.degrees(sp["tilt"])), "long_sign": 1.0,
                                     "close_yaw_rel": float(wrap(sp["close_yaw"] - sp["yaw"], math.pi))}
            b.gaze(A.tip(side, qp))
            return ("lifted with the jaws closed (reading %.2f, %.0f mm - says nothing for paper) | hand %s | LOOK at wrist_lift and head: "
                    "paper in the jaws -> pick ok ; still on the table -> pick go U V (again) or pick back") % (rd, wmm, side)
        wrong = None
        if held and not b.dry and not bottle:               # a marker closes to 13-18 mm, the remote to 33-37 mm; anything else is not it
            if remote and not 28.0 <= wmm <= 42.0:
                wrong = "the jaws stopped %.0f mm apart - the remote is 33-37 mm" % wmm
            elif not remote and wmm > 26.0:
                wrong = "the jaws stopped %.0f mm apart - a pen is 13-18 mm: they did not close on it" % wmm
        if not held or wrong:
            b.set_grip(side, L.reading_for(side, 66.0), T=0.8, wait=0.3)
            b.move(T=0.9, **{side: qp})
            time.sleep(0.5)
            if not b.dry:
                self._wrist_pic(side, "wrist_pre", [np.r_[xy, tz]])
            raise Fail((wrong or f"jaws closed on nothing (reading {rd:.2f})") + " - jaws open, nothing held, the hand is back 9 cm above, still WAITING: look at wrist_grasp / wrist_pre, then pick go U V or pick back")
        b.move(T=0.9, **{side: qp})
        time.sleep(0.35)
        if not b.dry and not bottle:
            # 2026-11-30 17:23: the remote was reported `held True | width 36 mm`, was not in the hand, and the agent walked to
            # the wall box with empty jaws. The controller log shows it: jaws stopped at 2.67, and 0.6 s AFTER the lift they
            # read 2.36 - closed by the 0.30 that close_on keeps as squeeze. The width was only looked at before the lift.
            time.sleep(0.9)                                 # the reading fell 0.5-0.6 s after the hand had arrived above
            if b.closed_further(side, rd):
                r1 = b.grip(side)
                b.set_grip(side, L.reading_for(side, 66.0), T=0.8, wait=0.3)
                self._wrist_pic(side, "wrist_pre", [np.r_[xy, tz]])
                raise Fail("NOT in the hand: the jaws stopped on the %s at %.0f mm, but closed further while the hand rose (reading %.2f -> %.2f) - it slipped out and lies on the table. "
                           "Jaws open again, the hand is 9 cm above, still WAITING: look at wrist_pre (it may have been moved), then pick go U V / pick go, or pick back" % (
                               "remote" if remote else "pen", wmm, rd, r1))
        self.st.pop("pp_pre", None)
        if not b.still_held(side):
            b.to_init(sides=[side])
            raise Fail("the %s slipped out while lifting - view, point again" % ("bottle" if bottle else ("remote" if remote else "pen")))
        if bottle:
            return self._lying_up(A, side, sp, wmm, touched)
        tau1 = np.array(b.state()["tau_est"][side], float)
        grams = self._grams(A, side, qp, tau1 - tau0)
        mid = np.array(sp["mid"], float)
        u = np.array([math.cos(sp["yaw"]), math.sin(sp["yaw"])])
        ld = T[:3, :3].T @ np.r_[mid - xy, 0.0]
        self.st["hold"][side] = {"id": 0, "what": sp.get("what", "marker"), "kind": "flat", "h": sp["h"], "top_h": sp["h"], "size": sp["size"],
                                 "dz": float(z - tz), "across": "width", "width_mm": wmm, "grams": grams, "t": time.time(), "grip_r": float(rd),
                                 "long": float((mid - xy) @ u), "long_dir": ld.tolist(),
                                 "lean_deg": float(math.degrees(sp["tilt"])), "long_sign": float(np.sign(ld[2])), "close_yaw_rel": float(wrap(sp["close_yaw"] - sp["yaw"], math.pi))}
        b.gaze(A.tip(side, qp))
        return f"held True | hand {side} | width {wmm:.0f} mm, the same after the lift | touched table {touched} | finger lean {math.degrees(sp['tilt']):.0f} deg | look at head / wrist_grasp before walking on"

    # ---- a new bottle out of the carton: the right hand pinches it below the cap from above (operator 2026-11-24)
    def _free_arms(self):
        """arm geometry with no table in it (at the carton the meeting table is somewhere else), and with the three wrist
        joints kept inside WRIST_SAFE. MEASURED 2026-11-24 16:05: a posture with wrist roll 1.86 (its limit), pitch 0.65 and
        yaw asked -1.41 stopped at yaw -1.28, pushed there for 7 s and tripped the motor (fault 512, power cycle). The
        ranges of the calibration (1.865 / 0.715 / 1.52) were found one joint at a time; together they do not all exist."""
        A = mrarm.Arms(self.b.cal, None, None, self.b.waist)
        for s_ in ("left", "right"):
            for k, lim in zip((4, 5, 6), WRIST_SAFE):
                A.lo[s_][k] = max(A.lo[s_][k], -lim)
                A.hi[s_][k] = min(A.hi[s_][k], lim)
        return A

    def _cap_q(self, A, side, xy, z, seeds, other=None, tilts=None):
        """fingers down leaning forward by the first of `tilts` (CAP_TILTS) that has a posture, closing left-right,
        wrist camera on the far side -> (q, tilt, info)"""
        info = ""
        p3 = np.r_[np.asarray(xy, float)[:2], float(z)]
        cd = np.array([0.0, 1.0, 0.0])
        for tilt in (CAP_TILTS if tilts is None else tilts):
            down = np.array([math.sin(tilt), 0.0, -math.cos(tilt)])
            sd = [np.asarray(s_, float) for s_ in seeds] + A.seeds(side, p3, down, cd, n=4)
            q, info = A.ik(side, p3, down, cd, sd, clear=0.0, other=other, pos_tol=0.004, ang_tol=3.0, zdir=np.array([1.0, 0.0, 0.0]))
            if q is not None:
                return q, tilt, info
        return None, None, info

    def _jaws_to(self, side, mm):
        """jaws to MM open and looked at (the first jaw command after the arms came up was short twice on 2026-11-24)"""
        b = self.b
        if b.dry:
            return float(mm)
        got = 0.0
        for k in range(3):
            b.set_grip(side, L.reading_for(side, float(mm)), T=0.6 + 0.5 * k, wait=0.2)
            got = L.open_mm(side, b.grip(side))
            if got > float(mm) - 6.0:
                break
            print("  %s jaws opened to %.0f mm only (asked %.0f) - again" % (side, got, float(mm)), flush=True)
        return got

    def _wrist_ray(self, side, u, v, z):
        """where the line of sight through pixel (u, v) of the raw wrist picture meets the level plane z (P)"""
        import cv2
        b = self.b
        Tc = b.cal.wrist_cam(side, b.q(side), b.waist)
        n = cv2.undistortPoints(np.array([[[float(u), float(v)]]], float), b.cal.wrist_K[side], b.cal.wrist_D[side]).reshape(2)
        d = Tc[:3, :3] @ np.array([n[0], n[1], 1.0])
        k = (float(z) - Tc[2, 3]) / d[2]
        if not 0.02 < k < 1.0:
            raise Fail("pixel (%.0f, %.0f) of the wrist picture does not look at the height of the caps" % (u, v))
        return Tc[:3, 3] + k * d

    def _pick_cap(self, side):
        """pick p [right] neck, first half. The cap is at the last `point`. Stage 1 (robot not yet close): arms up while
        the carton is still far, drive so that the cap is CAP_X ahead -> result MOVED, look and point again. Stage 2:
        the hand stands CAP_ABOVE over the grasp with the jaws open, picture wrist_pre -> result WAITING."""
        b = self.b
        pt = self.st.get("point")
        if not pt:
            raise Fail("no point measured - view, then point U V on the cap")
        if self.st["hold"].get(side):
            raise Fail(f"{side} hand already holds something")
        cw = np.array(pt["w"], float)
        zf = float(pt["z_floor"])
        c = self.W2P(cw)
        if abs(b.waist) > 0.03:
            self.turn_waist(0.0)
            c = self.W2P(cw)
        if b.arms_hanging() or not (CAP_X - 0.045 <= c[0] <= CAP_X + 0.04):
            if b.arms_hanging() and c[0] < 0.55:            # too near to swing the arms up: the hands pass 0.3 m ahead at the height of the carton
                b.drive(-(0.60 - c[0]))
                c = self.W2P(cw)
            b.note("到水箱跟前", "先在远处抬臂，再靠到瓶盖在腰轴前 %.2f m 的位置；到位后重新看图点瓶盖" % CAP_X)
            self.arms_home()
            st_ = self.st["site"]
            b.lift_to(float(np.clip(st_["work_lift"] + st_.get("walk_up", 100.0), 0.0, 800.0)))
            c = self.W2P(cw)
            if abs(c[1]) > 0.30:
                raise Fail("the pointed cap is %.2f m to the side - stand in front of the carton first (go)" % c[1])
            step = float(c[0] - CAP_X)
            if abs(step) > 0.012:
                b.drive(step)
            c = self.W2P(cw)
            self.st["docked"] = False
            return ("MOVED: the pointed cap is now x %.3f y %+.3f, %.2f m above the floor | arms at INIT, lift %.0f | NOW view 0.57 0 and point the cap again "
                    "(a point taken from further away is centimetres off), then pick p %s neck again") % (c[0], c[1], zf, b.lift_now, side)
        if not 0.45 < zf < 1.10:
            raise Fail("the pointed cap would be %.2f m above the floor - point again (stereo, or point U V H_MM against the table height)" % zf)
        lift_g = float(np.clip((zf - CAP_GRIP - L.PELVIS_Z0 - CAP_TIP_Z) * 1000.0, 20.0, 820.0 - CAP_ABOVE * 1000.0 - 10.0))
        zt = zf - CAP_GRIP - L.PELVIS_Z0 - lift_g / 1000.0      # fingertip height in P at the grasp (= CAP_TIP_Z unless the lift was clipped)
        lift_pre = lift_g + CAP_ABOVE * 1000.0
        lift_hi = min(820.0, lift_pre + 120.0)
        A = self._free_arms()
        o_ = "right" if side == "left" else "left"
        other = A.spheres(o_, b.q(o_))
        q, tilt, info = self._cap_q(A, side, c, zt, [mrarm.INIT[side]], other)
        if q is None:
            raise Fail("%s hand cannot come down on the cap at x %.3f y %+.3f (%s) - it works 0.36-0.50 m ahead" % (side, c[0], c[1], info))
        tp = A.tip(side, q)
        fd = A.dex(side, q)[:3, 0]
        print("  plan: hand %s | cap x %.3f y %+.3f, %.3f m above the floor | lift now %.0f -> arm moves at %.0f -> look at %.0f (fingertips %.0f mm above the cap top) -> grasp at %.0f -> out at %.0f" % (
            side, c[0], c[1], zf, b.lift_now, lift_hi, lift_pre, (CAP_ABOVE - CAP_GRIP) * 1000, lift_g, min(820.0, lift_g + CAP_OUT * 1000.0)), flush=True)
        print("  plan: fingers lean %.0f deg forward, point (%.2f %.2f %.2f) | tip x %.3f y %+.3f z %+.3f (P) | jaws %.0f mm | joints %s" % (
            math.degrees(tilt), fd[0], fd[1], fd[2], tp[0], tp[1], tp[2], CAP_OPEN, np.round(q, 2).tolist()), flush=True)
        b.note("从箱里拿一瓶新水：右手从上往下捏瓶盖下面", "瓶盖在 x %.2f y %+.2f、离地 %.2f m；手先停在瓶盖上方 %.0f cm 看腕部相机" % (c[0], c[1], zf, (CAP_ABOVE - CAP_GRIP) * 100))
        b.lift_to(lift_hi)
        b.gaze(np.r_[c, zf - L.PELVIS_Z0 - b.lift_now / 1000.0])
        mm = self._jaws_to(side, CAP_OPEN)
        self.go_arm(side, q, A, speed=0.6)
        b.lift_to(lift_pre)
        time.sleep(0.5)
        self.st["cap_pre"] = {"side": side, "cw": cw.tolist(), "zf": zf, "lift_g": lift_g, "lift_pre": lift_pre, "zt": zt, "tilt": tilt, "n": 0, "t": time.time()}
        zc = zf - L.PELVIS_Z0 - b.lift_now / 1000.0
        if not b.dry:
            self._wrist_pic(side, "wrist_pre", [np.r_[c, zc]])
        return ("WAITING %.0f mm above the cap (hand %s, jaws %.0f mm, fingers lean %.0f deg) | picture wrist_pre: red cross = where the model has the cap, green line = middle of the jaws | "
                "the cap is in the middle between the two fingers -> pick go ; it is not -> pick go U V (pixel of the cap's centre) or pick go mm DX DY (hand moves, x ahead / y left) ; give up -> pick back") % (
                    (CAP_ABOVE - CAP_GRIP) * 1000, side, mm, math.degrees(tilt))

    def _pick_cap_go(self, nums, mm=False):
        """pick go U V | pick go mm DX DY : put the jaws over the cap seen at pixel (U, V) of wrist_pre / move the hand by
        DX DY mm; new picture, waits again.   pick go : straight down with the body, close, lift the bottle out."""
        b = self.b
        sp = self.st["cap_pre"]
        side = sp["side"]
        A = self._free_arms()
        o_ = "right" if side == "left" else "left"
        other = A.spheres(o_, b.q(o_))
        q0 = b.q(side)
        t0 = A.tip(side, q0)
        zc = sp["zf"] - L.PELVIS_Z0 - b.lift_now / 1000.0
        if len(nums) >= 2:
            if mm:
                cn = t0[:2] + np.array(nums[:2], float) / 1000.0
            else:
                cn = self._wrist_ray(side, nums[0], nums[1], zc)[:2]
            d = cn - t0[:2]
            if float(np.linalg.norm(d)) > 0.07:
                raise Fail("that puts the cap %+.0f mm ahead / %+.0f mm left of the jaws - too much for a correction: pick back, view, point again" % (d[0] * 1000, d[1] * 1000))
            q, tilt, info = self._cap_q(A, side, cn, t0[2], [q0], other, tilts=[sp["tilt"]] + list(CAP_TILTS))
            if q is None:
                raise Fail(f"{side} hand cannot stand over that point ({info}) - pick back, then stand nearer")
            b.note("腕部相机对瓶盖", "手挪 %+.0f mm（前后）、%+.0f mm（左右），再看一次" % (d[0] * 1000, d[1] * 1000))
            b.move(T=max(0.8, float(np.linalg.norm(d)) / 0.03), **{side: q})
            time.sleep(0.5)
            sp["n"] = int(sp.get("n", 0)) + 1
            sp["tilt"] = tilt
            sp["cw"] = self.P2W(cn).tolist()
            if not b.dry:
                self._wrist_pic(side, "wrist_pre", [np.r_[cn, zc]])
            t1 = A.tip(side, b.q(side)) if not b.dry else np.r_[cn, t0[2]]
            return "WAITING again: the hand moved %+.0f mm ahead, %+.0f mm left (by the joint readings %+.0f / %+.0f) | new picture wrist_pre | the cap between the fingers -> pick go ; not yet -> pick go U V again" % (
                d[0] * 1000, d[1] * 1000, (t1[0] - t0[0]) * 1000, (t1[1] - t0[1]) * 1000)
        b.gaze(np.r_[t0[:2], zc])
        if L.open_mm(side, b.grip(side)) < CAP_OPEN - 8.0 and not b.dry:
            self._jaws_to(side, CAP_OPEN)
        b.note("捏住瓶盖下面，提出来", "身体直着降 %.0f cm → 合爪 → 升降把瓶子提出箱子" % (CAP_ABOVE * 100))
        b.lift_to(sp["lift_g"])
        time.sleep(0.4)
        if not b.dry:
            self._wrist_pic(side, "wrist_grasp", [np.r_[t0[:2], sp["zf"] - L.PELVIS_Z0 - b.lift_now / 1000.0]])
        held, wmm, rd = b.close_on(side)
        if not held:
            b.set_grip(side, L.reading_for(side, CAP_OPEN), T=0.5)
            b.lift_to(sp["lift_pre"])
            raise Fail(f"jaws closed on nothing (reading {rd:.2f}) - the hand is back above the caps, still WAITING: look at wrist_grasp / wrist_pre, then pick go U V or pick back")
        lift_out = min(820.0, sp["lift_g"] + CAP_OUT * 1000.0)
        b.lift_to(sp["lift_g"] + 60.0, rate=25.0)             # the first centimetres slowly: the neighbours stand against it
        b.lift_to(lift_out)
        time.sleep(1.0)                                     # the bottle hangs and swings
        self.st.pop("cap_pre", None)
        if not b.dry and not b.still_held(side):
            b.to_init(sides=[side])
            raise Fail("the bottle slipped out of the jaws while it was lifted - view the carton")
        self.st["hold"][side] = {"id": 0, "what": "bottle", "kind": "neck", "h": NEW_BOTTLE_H, "top_h": NEW_BOTTLE_H, "size": [0.06, 0.06], "dz": NEW_BOTTLE_H - CAP_GRIP,
                                 "across": "any", "width_mm": wmm, "grams": 0.0, "t": time.time(), "long": 0.0, "long_sign": 0.0, "close_yaw_rel": 0.0,
                                 "lean_deg": float(math.degrees(sp["tilt"])), "lean": float(sp["tilt"]), "carry_q": [float(v) for v in b.q(side)], "cap": True, "zf0": sp["zf"]}
        return "held True | hand %s by the neck | width %.0f mm | lifted out: lift %.0f, the bottle's bottom about %.0f cm above the other caps | next: handover" % (
            side, wmm, b.lift_now, ((lift_out - sp["lift_g"]) / 1000.0 - NEW_BOTTLE_H) * 100)

    # ---- a bottle by its body, from the side, mouth up
    def _side_q(self, A, side, c, z, a, p, seeds, back=0.0, up=0.0, lat=0.0, clear=0.0):
        """joints for the side hold: fingers pointing along the horizontal direction a (rad in P), p rad below level,
        closing axis level, camera side up; the fingertips SIDE_PAST beyond the point c at height z (P).
        back / up / lat move the hand back along the approach, up, and to its left."""
        o_ = "right" if side == "left" else "left"
        other = A.spheres(o_, self.b.q(o_))
        hd = np.array([math.cos(a), math.sin(a)])
        X = np.array([hd[0] * math.cos(p), hd[1] * math.cos(p), -math.sin(p)])
        Y = np.array([-hd[1], hd[0], 0.0])
        tip = np.r_[np.asarray(c, float)[:2] + (SIDE_PAST - back) * hd + lat * Y[:2], z + up]
        return A.ik(side, tip, X, Y, [np.asarray(s_, float) for s_ in seeds], clear=clear, other=other, pos_tol=0.005, fixed_sign=True)

    def _side_plan(self, c, z, hand=None, lat=0.0, pitches=None):
        """hand, waist, approach direction, finger pitch for a side hold at c (P), with the three postures: pre (back),
        grasp, lifted. The hand on the bottle's side first; the waist as it is, then straight, then turned."""
        b = self.b
        sides = [hand] if hand else (["left", "right"] if c[1] >= 0 else ["right", "left"])
        if not hand:
            sides = [s for s in sides if not self.st["hold"].get(s)] or sides
        w0 = round(b.waist, 2)
        why = "not reachable"
        for w in sorted({w0, 0.0, 0.3, -0.3, 0.5, -0.5}, key=lambda v: (abs(v - w0) > 0.02, abs(v))):
            A = mrarm.Arms(b.cal, b.table_z(), self._edge(), w)
            for s in sides:
                I = np.array(mrarm.INIT[s], float)
                sg = 1.0 if s == "left" else -1.0
                shd = R2(w) @ np.array([0.0, 0.20 * sg])                # the shoulder: a bottle far out to the side is approached along the line from it
                brg = math.atan2(c[1] - shd[1], c[0] - shd[0])
                for a in (w, w - 0.25 * sg, w + 0.25 * sg, brg, 0.5 * (brg + w)):
                    for p in (pitches or SIDE_PITCH):
                        q, info = self._side_q(A, s, c, z, a, p, [I], lat=lat)
                        if q is None:
                            why = f"{s} hand, waist {w:+.1f}: {info}"; continue
                        qp, info = self._side_q(A, s, c, z, a, p, [q, I], back=SIDE_BACK, lat=lat)
                        if qp is None:
                            why = f"{s} hand, waist {w:+.1f}, pre-grasp: {info}"; continue
                        qu, info = self._side_q(A, s, c, z, a, p, [q], up=0.05, lat=lat)
                        if qu is None:
                            why = f"{s} hand, waist {w:+.1f}, lifted: {info}"; continue
                        way = self._way_in(A, s, self._carry_q(s, p), qp, c, a, p, w)
                        if way is None:
                            why = f"{s} hand, waist {w:+.1f}: the hand would sweep through the bottle on its way to stand in front of it"; continue
                        return {"side": s, "w": w, "a": a, "p": p, "q": q, "qp": qp, "qu": qu, "way": way}
        raise Fail(f"no side hold on the point x {c[0]:.2f} y {c[1]:+.2f} ({why}) - a side hold wants the bottle in front of a shoulder: 0.50-0.55 m ahead, 0.12-0.32 m to the side of the middle. Move the robot (shift / go), then near p")

    def _gap_to(self, A, side, q, c):
        """room (m) between the open jaws / hand and a bottle standing at c (P): horizontal distance of the nearest
        point of the two open fingers and the palm to the bottle's axis, less the bottle's radius"""
        T = A.dex(side, np.asarray(q, float))
        o, X, Y = T[:3, 3], T[:3, 0], T[:3, 1]
        d = 9.0
        for x in (0.0, 0.05, 0.10, self.b.cal.tip_x):
            for y in (-0.05, 0.0, 0.05):
                d = min(d, float(np.linalg.norm((o + x * X + y * Y)[:2] - np.asarray(c, float)[:2])))
        return d - 0.5 * SIDE_DIA

    def _tip_q(self, A, side, tip, a, p, seeds):
        o_ = "right" if side == "left" else "left"
        hd = np.array([math.cos(a), math.sin(a)])
        X = np.array([hd[0] * math.cos(p), hd[1] * math.cos(p), -math.sin(p)])
        Y = np.array([-hd[1], hd[0], 0.0])
        return A.ik(side, np.asarray(tip, float), X, Y, [np.asarray(s_, float) for s_ in seeds], clear=0.0, other=A.spheres(o_, self.b.q(o_)), pos_tol=0.005, fixed_sign=True)

    def _way_in(self, A, side, qc, qp, c, a, p, w, need=0.04):     # 5 cm: the pointed place of a bottle was 1-2.5 cm off three times (2026-11-20)
        """the postures from the carry pose to the pre-grasp pose that keep the open hand `need` clear of the bottle:
        [qp] when the plain joint move does, else a straight line of the fingertip in 4 cm steps, else None.
        MEASURED 2026-11-20: a joint move to a pre-grasp pose far out to the side bulged 6 cm and knocked the bottle over."""
        qc, qp = np.asarray(qc, float), np.asarray(qp, float)
        if min(self._gap_to(A, side, qc + (qp - qc) * f, c) for f in np.linspace(0.0, 1.0, 13)) >= need:
            return [qp]
        t0, t1 = A.tip(side, qc), A.tip(side, qp)
        n = max(2, int(math.ceil(float(np.linalg.norm(t1 - t0)) / 0.04)))
        out, qk = [], qc
        for k in range(1, n):
            f = k / n
            qn, _ = self._tip_q(A, side, t0 + (t1 - t0) * f, w + (a - w) * f, p, [qk])
            if qn is None or min(self._gap_to(A, side, qk + (qn - qk) * g, c) for g in (0.5, 1.0)) < need:
                return None
            out.append(qn); qk = qn
        if min(self._gap_to(A, side, qk + (qp - qk) * g, c) for g in (0.5, 1.0)) < need:
            return None
        return out + [qp]

    def _carry_q(self, side, p):
        """the carry pose for a bottle held by its body: fingertip where INIT has it, hand turned as at the grasp"""
        A0 = mrarm.Arms(self.b.cal, None, None, 0.0)
        I = np.array(mrarm.INIT[side], float)
        t0 = A0.tip(side, I)
        info = ""
        for dx, dzz in ((0.0, 0.0), (0.02, 0.0), (0.0, -0.03), (0.03, -0.03), (0.04, -0.05)):
            q, info = self._side_q(A0, side, t0[:2] + np.array([dx - SIDE_PAST, 0.0]), t0[2] + dzz, 0.0, p, [I])
            if q is not None:
                return q
        raise Fail(f"no carry pose for the {side} hand ({info})")

    def _wrist_pic(self, side, name, pts=()):
        """the raw wrist picture with a green line where the middle of the jaws is (the fingertip of the model) and red
        crosses at the given P points (where the model expects the thing)"""
        b = self.b
        try:
            import cv2
            img, _ = L.sc.snap("wrist_%s_raw" % side)
            q = b.q(side)
            Tc = b.cal.wrist_cam(side, q, b.waist)
            K = b.cal.wrist_K[side]; D = b.cal.wrist_D[side]

            def px(P):
                d = Tc[:3, :3].T @ (np.asarray(P, float) - Tc[:3, 3])
                if d[2] < 0.02:
                    return None
                uv, _ = cv2.projectPoints(d.reshape(1, 1, 3), np.zeros(3), np.zeros(3), K, D)
                return int(round(float(uv[0, 0, 0]))), int(round(float(uv[0, 0, 1])))
            A = self.arms()
            T = A.dex(side, q)
            mid = px(T[:3, 3] + b.cal.tip_x * T[:3, 0])
            txt = []
            if mid:
                cv2.line(img, (mid[0], 0), (mid[0], img.shape[0] - 1), (0, 255, 0), 1)
                txt.append("jaw middle column %d" % mid[0])
            for P in pts:
                uv = px(P)
                if uv:
                    cv2.drawMarker(img, uv, (0, 0, 255), cv2.MARKER_TILTED_CROSS, 22, 2)
                    txt.append("expected at (%d, %d)" % uv)
            for k in range(0, img.shape[1], 100):
                cv2.putText(img, str(k), (k + 2, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
                cv2.line(img, (k, 0), (k, 6), (0, 255, 255), 1)
            b.peek(name, img)
            print("  picture %s: %s | jaws read %.2f (%.0f mm)" % (name, " | ".join(txt), b.grip(side), L.open_mm(side, b.grip(side))), flush=True)
        except Exception as e:  # noqa: BLE001
            print("  wrist picture failed:", str(e)[:120], flush=True)

    def _pick_side(self, i, o, hand, lat=0.0):
        b = self.b
        cw = self.P2W(np.array(o["top"][:2] if o.get("top") else o["xy"], float))
        c = self.W2P(cw)
        if not self.st.get("docked") or not (SIDE_X - 0.03 <= c[0] <= SIDE_X + 0.02):
            print("  dock:", self.dock(keep=[(cw, SIDE_X)]), flush=True)
        self.arms_home()
        self.to_work_lift()
        c = self.W2P(cw)
        tz = b.table_z()
        top_h = float(o.get("top_h") or o["h"])
        dz = float(np.clip(0.46 * top_h, 0.045, 0.085))     # the middle of the body: 8 cm up on a 17.5 cm bottle
        z = tz + dz
        pl = self._side_plan(c, z, hand, lat)
        side = pl["side"]
        b.note(f"拿 {i} 号（水瓶）：从侧面夹瓶身，瓶口朝上", "瓶子在 x %.2f y %+.2f，%s手，夹爪全开，指尖在桌面上方 %.0f cm" % (c[0], c[1], "左" if side == "left" else "右", dz * 100))
        b.gaze(np.r_[c, z])
        yaw0 = self.pose()[1]
        self.turn_waist(pl["w"])
        if abs(pl["w"]) > 0.05:
            print("  odometry heading before / after the waist turned %+.2f rad: %+.3f / %+.3f" % (pl["w"], yaw0, self.pose()[1]), flush=True)
        if abs(pl["w"]) > 0.05:
            b.gaze(np.r_[c, z])                             # the waist turned: face the bottle again
        A = self.arms()
        a, p = pl["a"], pl["p"]
        q, info = self._side_q(A, side, c, z, a, p, [pl["q"]], lat=lat)
        qp, info2 = self._side_q(A, side, c, z, a, p, [pl["qp"]], back=SIDE_BACK, lat=lat)
        qu, info3 = self._side_q(A, side, c, z, a, p, [pl["qu"]], up=0.05, lat=lat)
        if q is None or qp is None or qu is None:
            raise Fail(f"{side} hand cannot take the side hold after the waist turned ({info} / {info2} / {info3})")
        qc = self._carry_q(side, p)
        # how far the fingertip leaves the straight line on the way in (joint-space move): over 3 mm -> go via the middle
        hdv = np.array([math.cos(a), math.sin(a)])
        dev = max(abs(float((A.tip(side, qp + (q - qp) * f)[:2] - A.tip(side, qp)[:2]) @ np.array([-hdv[1], hdv[0]]))) for f in (0.25, 0.5, 0.75))
        qm = None
        if dev > 0.003:
            qm, _ = self._side_q(A, side, c, z, a, p, [0.5 * (q + qp)], back=0.5 * SIDE_BACK, lat=lat)
        tg = A.tip(side, q)
        print("  plan: hand %s | waist %+.2f | lift %.0f | approach %+.0f deg, fingers %.0f deg below level | bottle x %.3f y %+.3f | tip planned x %.3f y %+.3f, %.0f mm above the table | sideways drift on the way in %.1f mm%s" % (
            side, b.waist, b.lift_now, math.degrees(a), math.degrees(p), c[0], c[1], tg[0], tg[1], (tg[2] - tz) * 1000, dev * 1000, " (via the middle)" if qm is not None else ""), flush=True)
        t0 = time.time()
        b.set_grip(side, L.reading_for(side, 66.0), T=0.3)
        print("  jaws: opening took %.2f s, read %.2f (%.0f mm)" % (time.time() - t0, b.grip(side), L.open_mm(side, b.grip(side))), flush=True)
        self.go_arm(side, qc, A, speed=0.75)
        time.sleep(0.35)
        tau0 = np.mean([np.array(b.state()["tau_est"][side], float) for _ in range(5)], axis=0)
        way = self._way_in(A, side, qc, qp, c, a, p, b.waist)
        if way is None:
            b.to_init(sides=[side])
            self.turn_waist(0.0)
            raise Fail("the hand cannot get in front of the bottle without sweeping through it - move the robot so that the bottle stands in front of a shoulder")
        if len(way) > 1:
            print("  way to the pre-grasp pose: fingertip on a straight line in %d steps (the plain joint move would pass the bottle too closely)" % len(way), flush=True)
        for qk in way:
            b.move(T=max(0.5, b.arm_T(side, qk, 0.75, tmin=0.5)), **{side: qk})
        time.sleep(0.4)
        print("  room between the open hand and the bottle at the pre-grasp pose: %.0f mm" % (self._gap_to(A, side, b.q(side), c) * 1000), flush=True)
        # MEASURED 2026-11-20 16:20: the first side grasp arrived 2.5 cm beside the bottle and pushed it over (the jaws
        # leave 5 mm a side). So the hand stops here, 11 cm short, and the wrist camera - which sits in the middle of
        # the jaws - shows where the bottle really is: the agent reads its middle column and sends `pick go U`.
        uexp, depth = self._wrist_px(side, np.r_[c, z])
        self.st["side_pre"] = {"cw": cw.tolist(), "cp": [float(c[0]), float(c[1])], "side": side, "a": a, "p": p, "dz": dz, "top_h": top_h, "tau0": tau0.tolist(), "qc": qc.tolist(),
                               "i": str(i), "oid": o["id"], "uexp": uexp, "depth": depth, "lat": lat, "t": time.time()}
        if not b.dry:
            self._wrist_pic(side, "wrist_pre", [np.r_[c, z], np.r_[c, tz]])
        tp = A.tip(side, b.q(side))
        return ("WAITING at the pre-grasp pose (hand %s, tip %.0f mm above the table, jaws %.0f mm) | picture wrist_pre: red cross = where the model expects the bottle's middle (column %s), "
                "green line = middle of the jaws | read the columns of the bottle's LEFT and RIGHT edge in the row of the upper red cross, then: pick go L R (it re-centres, shows a new picture and waits again) | centred -> pick go | give up -> pick back") % (
                    side, (tp[2] - tz) * 1000, L.open_mm(side, b.grip(side)), "?" if uexp is None else "%d" % uexp[0])

    def _wrist_px(self, side, P):
        """pixel of the P point in the raw wrist picture and its depth along the camera axis: ((u, v), depth) or (None, depth)"""
        import cv2
        b = self.b
        Tc = b.cal.wrist_cam(side, b.q(side), b.waist)
        d = Tc[:3, :3].T @ (np.asarray(P, float) - Tc[:3, 3])
        if d[2] < 0.02:
            return None, float(d[2])
        uv, _ = cv2.projectPoints(d.reshape(1, 1, 3), np.zeros(3), np.zeros(3), b.cal.wrist_K[side], b.cal.wrist_D[side])
        return [float(uv[0, 0, 0]), float(uv[0, 0, 1])], float(d[2])

    def _pick_side_go(self, nums=()):
        """pick go L R : the bottle's left and right edge columns in the last wrist picture (at the height of the
        fingers). Its width gives the distance, its middle the sideways error; the hand moves to stand SIDE_BACK in
        front of where the bottle really is, takes the picture again and WAITS again. pick go (no numbers): go in."""
        b = self.b
        sp = self.st.get("side_pre")
        if not sp:
            raise Fail("no side grasp is waiting at its pre-grasp pose - pick p first")
        side, a, p, dz, top_h = sp["side"], sp["a"], sp["p"], sp["dz"], sp["top_h"]
        frm = sp.get("from")                                # hand-over: the bottle hangs from the other hand (no table here)
        A = self._free_arms() if frm else self.arms()
        A.torso_gap = 0.0
        tz = b.table_z()
        z = float(sp["z"]) if frm else tz + dz
        c = np.array(sp["cp"], float)
        b.gaze(np.r_[c, z])                                 # the head faces the bottle while the hand goes in
        lat = sp.get("lat", 0.0)
        q0 = b.q(side)
        sg = 1.0 if side == "left" else -1.0
        seeds = [q0, q0 + np.array([0, 0.25 * sg, 0, 0, 0, 0, 0]), q0 + np.array([0, 0.5 * sg, 0, 0, 0, 0, 0])]
        if len(nums) == 1:
            raise Fail("pick go takes the TWO edge columns L R (or no number = go in now); one number is the old form and would go in uncentred")
        if len(nums) >= 2:
            import cv2
            uL, uR = sorted(float(v) for v in nums[:2])
            K = b.cal.wrist_K[side]; D = b.cal.wrist_D[side]
            Tc = b.cal.wrist_cam(side, q0, b.waist)
            # JAW_COL: the real jaws sit that many columns from where the model has them - read the picture as the model would
            und = cv2.undistortPoints(np.array([[[uL - JAW_COL[side], K[1, 2]]], [[uR - JAW_COL[side], K[1, 2]]]], float), K, D).reshape(2, 2)
            wid = float(und[1, 0] - und[0, 0])
            if wid < 0.05:
                raise Fail("columns %.0f / %.0f are too close together for a bottle 11 cm away" % (uL, uR))
            depth = SIDE_DIA / wid                           # along the camera axis to the bottle's axis
            xn = 0.5 * float(und[0, 0] + und[1, 0])
            R = Tc[:3, :3]
            yn = (z - Tc[2, 3] - depth * (R[2, 0] * xn + R[2, 2])) / (depth * R[2, 1])      # the point of the axis at the height of the grasp
            P = Tc[:3, 3] + R @ (depth * np.array([xn, yn, 1.0]))
            cn = P[:2]
            Yh = np.array([-math.sin(a), math.cos(a)]); Xh = np.array([math.cos(a), math.sin(a)])
            dlat, dfwd = float((cn - c) @ Yh), float((cn - c) @ Xh)
            if abs(dlat) > 0.08 or abs(dfwd) > 0.12:
                raise Fail("columns %.0f / %.0f put the bottle %+.0f mm sideways and %+.0f mm along the approach from where it was thought to be - too much: pick back, view, point again" % (uL, uR, dlat * 1000, dfwd * 1000))
            if frm:
                # hand-over: the bottle hangs from the other hand - THAT hand brings it onto the taking hand's centre line.
                # MEASURED 2026-11-24: the left hand stood 24 mm left of the bottle and had no room to shift (torso).
                mv = -(dlat * Yh + 0.6 * dfwd * Xh)       # MEASURED 2026-11-24: the full step along the approach overshot three times (25 mm asked: 234 -> 167 columns; 56 mm: 167 -> 265)
                qf = b.q(frm)
                Td = A.dex(frm, qf)
                qn, i1 = A.ik(frm, A.tip(frm, qf) + np.r_[mv, 0.0], Td[:3, 0], Td[:3, 1], [qf], clear=0.0, other=A.spheres(side, q0)[:9], pos_tol=0.004, fixed_sign=True)
                if qn is None:
                    raise Fail(f"{frm} hand cannot bring the bottle {mv[0] * 1000:+.0f} mm ahead / {mv[1] * 1000:+.0f} mm left onto the {side} hand's line ({i1}) - pick back, handover again")
                b.note("腕部相机对中（换手）", "瓶子偏 %+.0f mm（横向）、%+.0f mm（前后）：拿瓶子的手把它挪到另一只手的中线上，再看一次" % (dlat * 1000, dfwd * 1000))
                b.move(T=max(1.2, float(np.linalg.norm(mv)) / 0.02), **{frm: qn})
                self.st["hold"][frm]["carry_q"] = [float(v) for v in qn]
                time.sleep(1.3)                                 # the bottle hangs and swings
                sp["n"] = int(sp.get("n", 0)) + 1
                sp["off"] = [float(sp.get("off", [0.0, 0.0])[0] + mv[0]), float(sp.get("off", [0.0, 0.0])[1] + mv[1])]
                if not b.dry:
                    self._wrist_pic(side, "wrist_pre", [np.r_[c, z]])
                mid, _ = self._wrist_px(side, np.r_[c, z])
                return ("WAITING again: the bottle was %+.0f mm sideways and %+.0f mm along the approach from the %s hand's line; the %s hand moved it %+.0f mm ahead / %+.0f mm left (in all %+.0f / %+.0f) | "
                        "new picture wrist_pre: centred = the bottle's middle at column %s, about 200 columns wide | good -> pick go ; not yet -> pick go L R again") % (
                            dlat * 1000, dfwd * 1000, side, frm, mv[0] * 1000, mv[1] * 1000, sp["off"][0] * 1000, sp["off"][1] * 1000, "?" if mid is None else "%.0f" % (mid[0] + JAW_COL[side]))
            else:
                qp, i1 = self._side_q(A, side, cn, z, a, p, seeds, back=SIDE_BACK, lat=lat)
            if qp is None:
                raise Fail(f"{side} hand cannot stand in front of the bottle where the wrist camera sees it ({dlat * 1000:+.0f} mm sideways, {dfwd * 1000:+.0f} mm along: {i1}) - pick back, then move the robot")
            b.note("腕部相机对中", "瓶子实际偏 %+.0f mm（横向）、%+.0f mm（前后），手挪到它正前方 11 cm 再看一次" % (dlat * 1000, dfwd * 1000))
            b.move(T=max(0.8, (abs(dlat) + abs(dfwd)) / 0.04), **{side: qp})
            time.sleep(0.4)
            sp["cp"] = [float(cn[0]), float(cn[1])]
            sp["n"] = int(sp.get("n", 0)) + 1
            if not b.dry:
                self._wrist_pic(side, "wrist_pre", [np.r_[cn, z], np.r_[cn, tz]])
            mid, _ = self._wrist_px(side, np.r_[cn, z])
            return ("WAITING again: the bottle was %+.0f mm sideways and %+.0f mm along the approach from the plan (seen %.0f mm from the camera); the hand now stands 11 cm in front of it | "
                    "new picture wrist_pre: centred = the bottle's middle at column %s and about %.0f columns wide | good -> pick go ; not yet -> pick go L R again") % (
                        dlat * 1000, dfwd * 1000, depth * 1000, "?" if mid is None else "%.0f" % (mid[0] + JAW_COL[side]), SIDE_DIA / (SIDE_BACK - SIDE_PAST + 0.081) * K[0, 0])
        dy = 0.0
        qp = q0
        if frm:                                             # nothing to lift off: the other hand leaves upward instead
            q, i2 = self._side_q2(A, side, c, z, a, p, [qp], other=A.spheres(frm, b.q(frm))[HO_KEEP])
            qu, i3 = q, ""
        else:
            q, i2 = self._side_q(A, side, c, z, a, p, [qp], lat=lat)
            qu, i3 = (None, "") if q is None else self._side_q(A, side, c, z, a, p, [q], up=0.05, lat=lat)
        if q is None or qu is None:
            raise Fail(f"{side} hand cannot go in from here ({i2} {i3}) - pick back, then move the robot")
        qm = None
        if not frm:
            qm, _ = self._side_q(A, side, c, z, a, p, [0.5 * (q + qp)], back=0.5 * SIDE_BACK, lat=lat)
        qc = np.array(sp["qc"], float)
        tau0 = np.array(sp["tau0"], float)
        tg = A.tip(side, q)
        b.note("夹瓶身", "已对中（腕部相机看了 %d 次），往前送、合爪、提起" % int(sp.get("n", 0)))
        if qm is not None:
            b.move(T=0.9, **{side: qm})
        b.move(T=1.2 if qm is None else 0.9, **{side: q})
        g0 = b.grip(side)
        if not b.dry:
            time.sleep(0.2)
            tp = self.arms().tip(side, b.q(side))
            print("  at the grasp: corrected %+.0f mm sideways | tip by the joint readings x %.3f y %+.3f, %.0f mm above the table (asked x %.3f y %+.3f, %.0f mm) | jaws read %.2f (%.0f mm) | joint error max %.3f rad" % (
                dy * 1000, tp[0], tp[1], (tp[2] - b.table_z()) * 1000, tg[0], tg[1], (tg[2] - tz) * 1000, g0, L.open_mm(side, g0), float(np.abs(b.q(side) - q).max())), flush=True)
            self._wrist_pic(side, "wrist_grasp", [np.r_[c, z]])
        held, wmm, rd = b.close_on(side)
        self.st.pop("side_pre", None)
        if not held:
            b.set_grip(side, L.reading_for(side, 66.0), T=0.3)
            b.move(T=1.2, **{side: qp})
            b.to_init(sides=[side])
            self.turn_waist(0.0)
            raise Fail(f"jaws closed on nothing at the bottle (reading {rd:.2f}; they were {L.open_mm(side, g0):.0f} mm open) - look at wrist_pre2 / wrist_grasp" + (" | the %s hand still holds the bottle: handover again" % frm if frm else ""))
        if frm:
            # the taking hand has it: the holding hand opens, goes straight up clear of the cap, and back to INIT
            b.note("左手夹住了，右手松开收回", "左手合爪宽度 %.0f mm；右手张开 → 直着抬高 → 回初始姿态" % wmm)
            self._jaws_to(frm, 60.0)
            time.sleep(0.3)
            if not b.dry and not b.still_held(side):
                raise Fail("the bottle left the %s jaws when the %s hand let go - look at the picture" % (side, frm))
            self.st["hold"][frm] = None
            b.move(T=1.3, **{frm: np.array(sp["qru"], float)})
            self.go_arm(frm, np.array(mrarm.INIT[frm], float), A, speed=0.6)
            b.set_grip(frm, 0.5, T=0.5)
        else:
            b.move(T=1.0, **{side: qu})
        time.sleep(0.3)
        if not b.dry and not b.still_held(side):
            b.to_init(sides=[side])
            self.turn_waist(0.0)
            raise Fail("the bottle slipped out while it was lifted - view again")
        self.go_arm(side, qc, A, speed=0.6)
        time.sleep(0.4)
        tau1 = np.mean([np.array(b.state()["tau_est"][side], float) for _ in range(5)], axis=0)
        grams = self._grams(A, side, qc, tau1 - tau0)
        self.st["hold"][side] = {"id": sp.get("oid", 0), "what": "bottle", "kind": "side", "h": top_h, "top_h": top_h, "size": [0.06, 0.06], "dz": dz,
                                 "across": "any", "width_mm": wmm, "grams": grams, "t": time.time(), "long": 0.0, "long_sign": 0.0,
                                 "close_yaw_rel": 0.0, "carry_q": qc.tolist(), "p": p}
        if not frm:
            self.gone(sp.get("i", "p"))
        self.turn_waist(0.0)
        return f"held True | hand {side} | by the body from the side (corrected {dy * 1000:+.0f} mm by the wrist camera) | width {wmm:.0f} mm | weight about {grams:.0f} g | bottle upright in the carry pose"

    # ---- hand-over: the bottle hanging from the right hand's cap pinch is taken by its body with the left hand
    def _ho_plan(self, A, rs, ls, T, dzls=None):
        """the first hand-over point with postures for everything: the holding hand at it with its fingers leaning T as at
        the pinch (turned about the vertical by one of HO_PHI), the taking hand's side hold `dzl` below the holding
        fingertips with its 11 cm back pose, and the holding hand's way straight up afterwards.
        The holding hand's FINGERTIP spheres are left out of the taking hand's collision test, and the taking hand's
        fingertip + camera spheres out of the holding hand's: the model has the fingertips as 1.8 cm spheres on the
        bottle's axis and the wrist camera as a 3.5 cm sphere 4.3 cm from it - they overlap by 1 cm for every hold 6 cm
        below the fingertips, while the real parts are about 1-1.5 cm apart (the same camera sphere stands nearer to a
        bottle's shoulder in every table side grasp, and those held, 2026-11-20). COMPUTED, not yet seen on the robot."""
        b = self.b
        I = {s: np.array(mrarm.INIT[s], float) for s in (rs, ls)}
        qr0 = b.q(rs)
        why = "no posture"
        for (x, y, z) in HO_PTS:
            p3 = np.array([x, y, z], float)
            for phi in HO_PHI:
                ld = np.array([math.cos(phi), math.sin(phi), 0.0])
                down = np.array([0.0, 0.0, -1.0]) * math.cos(T) + ld * math.sin(T)
                cd = np.array([-math.sin(phi), math.cos(phi), 0.0])
                qr, info = A.ik(rs, p3, down, cd, [qr0, I[rs]] + [np.array(v, float) for v in HO_RSEEDS], clear=0.0, other=A.spheres(ls, I[ls]), pos_tol=0.004, ang_tol=3.0, zdir=ld)
                if qr is None:
                    why = "holding hand at x %.2f y %+.2f z %+.2f turned %.0f deg: %s" % (x, y, z, math.degrees(phi), info)
                    continue
                oth = A.spheres(rs, qr)[HO_KEEP]
                c = A.tip(rs, qr)[:2]
                for dzl in (HO_DZL if dzls is None else dzls):
                    for a in HO_APPROACH:
                        for p in HO_PITCH:
                            q, info = self._side_q2(A, ls, c, z - dzl, a, p, [I[ls]] + [np.array(v, float) for v in HO_LSEEDS], other=oth)
                            if q is None:
                                why = "taking hand at x %.2f y %+.2f z %+.2f (approach %+.0f deg, %.0f deg down): %s" % (x, y, z - dzl, math.degrees(a), math.degrees(p), info)
                                continue
                            qp, info = self._side_q2(A, ls, c, z - dzl, a, p, [q], back=SIDE_BACK, other=oth)
                            if qp is None:
                                why = "taking hand's pre-grasp pose: " + info
                                continue
                            Td = A.dex(rs, qr)
                            qru = None
                            for dv in (np.array([0, 0, HO_UP]), -HO_UP * Td[:3, 0], np.array([0, 0, 0.055])):      # straight up; back along its own fingers; a little up
                                qru, info = A.ik(rs, A.tip(rs, qr) + dv, Td[:3, 0], Td[:3, 1], [qr], clear=0.0, other=A.spheres(ls, q)[:9], pos_tol=0.006, fixed_sign=True)
                                if qru is not None and float(np.abs(qru - qr).max()) < 0.6:
                                    break
                                qru = None
                            if qru is None:
                                why = "holding hand cannot leave straight up: " + info
                                continue
                            return {"pt": [x, y, z], "qr": qr, "phi": phi, "dzl": dzl, "p": p, "a": a, "q": q, "qp": qp, "qru": qru}
        raise Fail("no hand-over posture (%s)" % why)

    def _side_q2(self, A, side, c, z, a, p, seeds, back=0.0, up=0.0, other=None):
        """_side_q with the other arm given (planned, not where it is now) and seeds from the posture table"""
        hd = np.array([math.cos(a), math.sin(a)])
        X = np.array([hd[0] * math.cos(p), hd[1] * math.cos(p), -math.sin(p)])
        Y = np.array([-hd[1], hd[0], 0.0])
        tip = np.r_[np.asarray(c, float)[:2] + (SIDE_PAST - back) * hd, z + up]
        sd = [np.asarray(s_, float) for s_ in seeds]
        return A.ik(side, tip, X, Y, sd, clear=0.0, other=other, pos_tol=0.005, fixed_sign=True)

    def handover(self, *a):
        """handover [go] [low MM]: the bottle the right hand holds by the neck is brought in front of the body; the left hand, jaws
        open, comes to stand 11 cm from its body. Result WAITING with the left wrist picture wrist_pre, then `pick go`
        (take it: left closes, right lets go and leaves upward, left to the carry pose) or `pick go L R` (re-centre first).
        handover go = no wait. low MM = the left hand takes the body MM below the right fingertips (default 75)."""
        b = self.b
        b.need_rec()
        a = [str(v) for v in a]
        rs, ls = "right", "left"
        if a and a[0] == "away":
            # 2026-11-24: the right wrist faulted on its way up after letting go and froze 4.5 cm above the cap. The left
            # hand takes the bottle sideways out from under it (same height, same hand direction), then to the carry pose.
            hl = self.st["hold"].get(ls)
            if not hl:
                raise Fail("the left hand holds nothing")
            A = self._free_arms()
            q0 = b.q(ls)
            T0 = A.dex(ls, q0)
            t0 = A.tip(ls, q0)
            qn, info = None, ""
            for dy in (0.14, 0.11, 0.08):
                qn, info = A.ik(ls, t0 + np.array([-0.03, dy, 0.0]), T0[:3, 0], T0[:3, 1], [q0], clear=0.0, pos_tol=0.006, fixed_sign=True)
                if qn is not None:
                    break
            if qn is None:
                raise Fail("left hand cannot move the bottle sideways out from under the right hand (%s)" % info)
            print("  left hand: %.0f mm to the left at the same height (joints %s), then to the carry pose %s" % (dy * 1000, np.round(qn, 2).tolist(), np.round(self._carry(ls), 2).tolist()), flush=True)
            b.note("左手把瓶子从右手下面横着拿出来", "先平移 %.0f cm，再回携带位" % (dy * 100))
            b.move(T=2.0, **{ls: qn})
            b.move(T=max(1.5, b.arm_T(ls, self._carry(ls), 0.5)), **{ls: self._carry(ls)})
            return "left hand at the carry pose with the bottle | right arm stays where it is"
        hd = self.st["hold"].get(rs)
        if not hd or hd.get("kind") != "neck":
            raise Fail("the right hand does not hold a bottle by its neck - pick p right neck first")
        if self.st["hold"].get(ls):
            raise Fail("the left hand is not free")
        dzls = None
        if "low" in a and a.index("low") + 1 < len(a):
            dzls = [float(a[a.index("low") + 1]) / 1000.0]
        if abs(b.waist) > 0.03:
            self.turn_waist(0.0)
        A = self._free_arms()
        T = float(hd.get("lean", CAP_TILTS[0]))
        pl = self._ho_plan(A, rs, ls, T, dzls=dzls)
        x, y, z = pl["pt"]
        floor = L.PELVIS_Z0 + b.lift_now / 1000.0
        print("  plan: hand-over point x %.2f y %+.2f, right fingertips z %+.2f (P) = %.2f m above the floor (bottle bottom %.2f m) | right fingers lean %.0f deg as at the pinch, turned %.0f deg | left takes the body %.0f mm below, approach %+.0f deg, fingers %.0f deg below level | lift %.0f" % (
            x, y, z, floor + z, floor + z + CAP_GRIP - hd["h"], math.degrees(T), math.degrees(pl["phi"]), pl["dzl"] * 1000, math.degrees(pl["a"]), math.degrees(pl["p"]), b.lift_now), flush=True)
        print("  plan: right joints %s | left pre %s | left grasp %s" % (np.round(pl["qr"], 2).tolist(), np.round(pl["qp"], 2).tolist(), np.round(pl["q"], 2).tolist()), flush=True)
        b.note("换手：右手把瓶子举到身前，左手从侧面夹瓶身", "换手点 x %.2f y %+.2f；左手夹在右手指尖下面 %.0f cm" % (x, y, pl["dzl"] * 100))
        b.gaze(np.array([x, y, z - pl["dzl"]]))
        b.move(T=max(2.5, b.arm_T(rs, pl["qr"], 0.35)), **{rs: pl["qr"]})        # slowly: the bottle hangs from the pinch
        self.st["hold"][rs]["carry_q"] = [float(v) for v in pl["qr"]]
        time.sleep(1.2)                                     # let it stop swinging
        tr = A.tip(rs, b.q(rs)) if not b.dry else A.tip(rs, pl["qr"])
        c = tr[:2]                                          # the bottle hangs under where the fingertips really are
        zl = float(tr[2] - pl["dzl"])
        oth = A.spheres(rs, b.q(rs))[HO_KEEP]
        q, i1 = self._side_q2(A, ls, c, zl, pl["a"], pl["p"], [pl["q"]], other=oth)
        qp, i2 = (None, "") if q is None else self._side_q2(A, ls, c, zl, pl["a"], pl["p"], [q, pl["qp"]], back=SIDE_BACK, other=oth)
        if q is None or qp is None:
            raise Fail("left hand has no side hold where the right hand really stands (%s %s) - the right hand keeps the bottle" % (i1, i2))
        mm = self._jaws_to(ls, 66.0)
        qc = self._carry_q(ls, pl["p"])
        way = self._way_in(A, ls, b.q(ls), qp, c, pl["a"], pl["p"], b.waist)
        if way is None:
            print("  note: no way to the pre-grasp pose that keeps 4 cm from the bottle - going over the carry pose", flush=True)
            way = [qc, qp]
        for qk in way:
            b.move(T=max(0.6, b.arm_T(ls, qk, 0.6, tmin=0.6)), **{ls: qk})
        time.sleep(1.8)                                     # MEASURED 2026-11-24: 0.5 s after the move the left hand was still creeping (the picture shifted 30 columns afterwards)
        print("  right fingertips by the joint readings x %.3f y %+.3f z %+.3f (asked %.3f %+.3f %+.3f) | room between the open left hand and the bottle: %.0f mm | left jaws %.0f mm" % (
            tr[0], tr[1], tr[2], x, y, z, self._gap_to(A, ls, b.q(ls), c) * 1000, mm), flush=True)
        uexp, depth = self._wrist_px(ls, np.r_[c, zl])
        self.st["side_pre"] = {"cw": self.P2W(c).tolist(), "cp": [float(c[0]), float(c[1])], "side": ls, "a": pl["a"], "p": pl["p"], "dz": float(hd["h"] - CAP_GRIP - pl["dzl"]),
                               "z": zl, "from": rs, "qru": [float(v) for v in pl["qru"]], "top_h": hd["h"], "tau0": [0.0] * 7, "qc": [float(v) for v in qc],
                               "i": "p", "oid": 0, "uexp": uexp, "depth": depth, "lat": 0.0, "t": time.time()}
        if not b.dry:
            self._wrist_pic(ls, "wrist_pre", [np.r_[c, zl]])
        if "go" in a:
            return self._pick_side_go([])
        return ("WAITING: the right hand holds the bottle at the hand-over point, the open left hand stands 11 cm from its body | picture wrist_pre (left wrist): red cross = where the bottle's middle "
                "should be (column %s), green line = middle of the jaws | the bottle is in the middle and about 200 columns wide -> pick go ; else pick go L R (its left and right edge columns in the row of the cross)") % (
                    "?" if uexp is None else "%d" % uexp[0])

    def near(self, what=None, x=None):
        b = self.b
        b.need_rec()
        keep, at = None, None
        if what == "p":
            pt = self.st.get("point")
            if not pt:
                raise Fail("no point measured - view, then point U V")
            if x is not None:                               # near p X: the pointed thing ends X m ahead of the waist axis (nearer or further)
                X = float(x)
                if not 0.25 <= X <= 0.60:
                    raise Fail("near p X: X is metres ahead of the waist axis, 0.25 - 0.60")
                at = (pt["w"], X)
            else:
                keep = [(pt["w"], SIDE_X)]
        self.to_work_lift()
        out = self.dock(keep, at)
        if keep:
            c = self.W2P(keep[0][0])
            out += " | the pointed thing is now at x %.2f y %+.2f - view and point again before the grasp" % (c[0], c[1])
        return out

    def grip(self, hand="left", mm=66, *a):
        """jaw test (2026-11-20: a whole afternoon of grasps went in with the jaws 1-2 cm open and nobody looked)"""
        b = self.b
        b.need_rec()
        if not b.state()["active"]:
            raise Fail("the robot is released - start first")
        g0 = b.grip(hand)
        want = L.reading_for(hand, float(mm))
        t0 = time.time()
        secs = next((float(v) for v in a if v != "keep"), None)       # grip HAND MM SECONDS: spread the command over SECONDS
        b.set_grip(hand, want, T=0.3, rate=secs)
        dt = time.time() - t0
        time.sleep(0.4)
        g1 = b.grip(hand)
        self._wrist_pic(hand, "wrist")
        if "keep" not in a:
            t1 = time.time()
            b.set_grip(hand, 0.5, T=0.3)
            back = "closed again in %.2f s" % (time.time() - t1)
        else:
            back = "left open"
        return "%s jaws asked %.2f (%.0f mm): read %.2f -> %.2f (%.0f mm) after %.2f s | %s | picture wrist" % (
            hand, want, float(mm), g0, g1, L.open_mm(hand, g1), dt, back)

    def _span(self, A, tag):
        """where the arms are sideways and above the floor (for the chair backs on both sides of a station)"""
        b = self.b
        zf = L.PELVIS_Z0 + b.lift_now / 1000.0
        for s_ in ("left", "right"):
            S = A.spheres(s_, b.q(s_))
            el, hd = S[0], S[5:]
            k = int(np.argmax(np.abs(hd[:, 1]) + hd[:, 3]))
            print("  %s | %s arm: elbow x %+.2f y %+.2f, %.2f m above the floor | hand out to y %+.2f (x %.2f), lowest %.2f m above the floor" % (
                tag, s_, el[0], el[1], el[2] + zf, hd[k, 1] + math.copysign(hd[k, 3], hd[k, 1]), hd[k, 0], float((hd[:, 2] - hd[:, 3]).min()) + zf), flush=True)

    def hover(self, *a):
        """reach test without a grasp (operator 2026-11-19/20: standing on the spot and reaching comes before picking)"""
        b = self.b
        b.need_rec()
        hand = next((v for v in a if v in ("left", "right")), None)
        touch = "touch" in a
        a = [v for v in a if v not in ("left", "right", "touch")]
        if a and a[0] == "p":
            pt = self.st.get("point")
            if not pt:
                raise Fail("no point measured - view, then point U V")
            w = list(pt["w"]); a = a[1:]
        elif len(a) >= 2:
            w = self.P2W([float(a[0]), float(a[1])]).tolist(); a = a[2:]
        else:
            raise Fail("hover p | hover X Y [left|right] [UP_MM] [touch]")
        up = float(a[0]) / 1000.0 if a else PRE_UP
        print("  dock:", self.dock(), flush=True)
        self.arms_home()
        self.to_work_lift()
        xy = self.W2P(w)
        tz = b.table_z()
        d = self.facing()[0]
        b.note("伸手验证（不拿东西）", "手到桌面上方 %d mm：x %.2f y %+.2f（桌沿往里 %.0f cm）%s" % (up * 1000, xy[0], xy[1], (xy[0] - d) * 100, "，再轻触桌面量桌高" if touch else ""))
        self._span(self.arms(), "at INIT")
        b.gaze(np.r_[xy, tz])
        side, q, tilt, yaw, wst = self.reach(xy, tz + 0.006, [math.pi / 2, 0.0], hand, clear=-0.02)
        self.turn_waist(wst)
        A = self.arms()
        q, tilt = self._top_at(A, side, xy, tz + 0.006, yaw, -0.02)
        qp, _ = A.ik(side, A.tip(side, q) + np.array([0, 0, up]), A.dex(side, q)[:3, 0], A.dex(side, q)[:3, 1], [q], clear=0.0, pos_tol=0.006)
        if qp is None:
            qp, _ = self._top_at(A, side, xy, tz + 0.006 + up, yaw, 0.0, seeds=[q])
        b.set_grip(side, 0.5, T=0.4)
        self.go_arm(side, qp, A, speed=0.75)
        time.sleep(0.8)
        self._span(A, "over the point")
        tip = A.tip(side, b.q(side)) if not b.dry else A.tip(side, qp)
        out = "hand %s over x %.2f y %+.2f (%.0f cm in from the edge), fingertip %.0f mm above the table top as set (%.3f m) | off the asked point by %.0f mm | waist %+.2f | finger lean %.0f deg" % (
            side, xy[0], xy[1], (xy[0] - d) * 100, (tip[2] - tz) * 1000, self.st["site"]["table_h"], 1000 * float(np.linalg.norm(tip[:2] - xy)), wst, math.degrees(tilt))
        if touch:
            ql, _ = A.ik(side, A.tip(side, q) + np.array([0, 0, -0.04]), A.dex(side, q)[:3, 0], A.dex(side, q)[:3, 1], [q], clear=-0.08, pos_tol=0.006)
            if ql is None:
                out += " | touch: no posture 4 cm below the table top as set - not tried"
            else:
                r = b.move(T=3.0, contact=0.05, **{side: ql})
                time.sleep(0.3)
                zt = float(A.tip(side, b.q(side))[2]) + L.PELVIS_Z0 + b.lift_now / 1000.0
                out += " | touch: %s, fingertip stopped %.3f m above the floor (table top as set %.3f)" % (
                    "felt the table" if r == "contact" else "NO contact down to 4 cm below the set height", zt, self.st["site"]["table_h"])
                b.move(T=1.2, **{side: qp})
        b.to_init(sides=[side])
        self.turn_waist(0.0)
        return out

    def _grams(self, A, side, q, dtau):
        """payload from the change of the holding torques at the same posture (least squares on the fingertip's
        height Jacobian). Rough: friction hides about +-100 g."""
        q = np.asarray(q, float); J = np.zeros(7)
        for k in range(7):
            d = np.zeros(7); d[k] = 1e-4
            J[k] = (A.tip(side, q + d)[2] - A.tip(side, q - d)[2]) / 2e-4
        return float(abs(dtau[:4] @ J[:4]) / max(1e-6, J[:4] @ J[:4]) / 9.81 * 1000.0)

    # ---- a bottle lying on its side
    def stand(self, i, *a):
        b = self.b
        b.need_rec()
        hand = next((v for v in a if v in ("left", "right")), None)
        flip = "flip" in a
        nums = []
        for v in a:
            try:
                nums.append(float(v))
            except ValueError:
                pass
        if not self.st.get("docked"):
            print("  dock:", self.dock(), flush=True)
        if str(i) == "pp":
            pts = self.st.get("points") or []
            if len(pts) < 2:
                raise Fail("stand pp needs two points: first the bottom of the bottle, then its cap (view, point, point)")
            base, cap = self.W2P(pts[-2]["w"]), self.W2P(pts[-1]["w"])
            c, Lg, known = (base + cap) / 2, float(np.linalg.norm(cap - base)) + 0.02, True
        else:
            o = self.obj(i)
            c, Lg = np.array(o["xy"], float), o["size"][0]
            u = np.array([math.cos(o["yaw"]), math.sin(o["yaw"])])
            if o.get("cap") is not None:
                cap, known = np.array(o["cap"], float), True
            else:                                           # the picture did not tell the ends apart: try the nearer one
                e1, e2 = c + u * Lg / 2, c - u * Lg / 2
                cap, known = (e1 if np.linalg.norm(e1) < np.linalg.norm(e2) else e2), False
        if flip:
            cap = 2 * c - cap
        ax = (cap - c) / max(1e-6, float(np.linalg.norm(cap - c)))
        g = cap - ax * 0.025                                # the neck, just under the cap
        yawc = math.atan2(ax[1], ax[0]) + math.pi / 2       # jaws close across the bottle
        want = float(self.st["site"]["work_lift"])
        if abs(b.lift_now - want) > 15:
            self.arms_carry(); b.lift_to(want)
        tz = b.table_z()
        b.note("把倒着的水瓶扶起来", "捏住瓶颈往上提，瓶子自己垂成竖直，再底朝下放稳")
        b.gaze(np.r_[g, tz])
        side, q, tilt, yaw, w = self.reach(g, tz + 0.015, [yawc], hand, clear=-0.02)
        self.turn_waist(w)
        A = self.arms()
        q, tilt = self._top_at(A, side, g, tz + 0.015, yawc, -0.02)
        qp, _ = self._top_at(A, side, g, tz + 0.015 + PRE_UP, yawc, 0.0, seeds=[q])
        b.set_grip(side, L.reading_for(side, 66.0), T=0.6)
        self.go_arm(side, qp, A, speed=0.75)
        time.sleep(0.25)
        tau0 = np.array(b.state()["tau_est"][side], float)
        b.move(T=1.1, contact=0.05, **{side: q})
        held, wmm, rd = b.close_on(side)
        if not held or wmm > 46.0:
            b.set_grip(side, L.reading_for(side, 66.0), T=0.4)
            b.move(T=0.9, **{side: qp})
            b.to_init(sides=[side])
            if not held:
                raise Fail(f"jaws closed on nothing at the neck of {i} (reading {rd:.2f}) - scan again, or view / point / stand pp")
            raise Fail(f"that end is {wmm:.0f} mm thick - it is the bottom, not the neck: stand {i} flip")
        b.move(T=1.8, **{side: qp})                         # slowly up: the bottle swings down and hangs from its neck
        time.sleep(0.5)
        if not b.still_held(side):
            b.to_init(sides=[side])
            raise Fail(f"the bottle slipped out of the jaws while it was lifted - scan again")
        grams = self._grams(A, side, qp, np.array(b.state()["tau_est"][side], float) - tau0)
        self.st["hold"][side] = {"id": 0, "what": "bottle", "kind": "neck", "h": Lg, "top_h": Lg - 0.01, "size": [0.065, 0.065], "dz": 0.0,
                                 "across": "any", "width_mm": wmm, "grams": grams, "t": time.time(), "long": 0.0, "long_sign": 0.0, "close_yaw_rel": 0.0}
        self.gone(i)
        b.lift_to(float(np.clip(want + (Lg - 0.06) * 1000.0, 0, 820)))          # straight up until the bottom is clear of the table
        x, y = (nums[0], nums[1]) if len(nums) >= 2 else (float(g[0]), float(g[1]))
        try:
            out = self.place(side, x, y)
        except Fail as e:
            raise Fail(f"the bottle hangs upright in the {side} hand but could not be set down there ({e}) - place {side} X Y nearer the edge")
        return f"bottle stood up | neck {wmm:.0f} mm | weight about {grams:.0f} g | cap end {'seen' if known else 'GUESSED'} | {out}"

    # ---- this room
    def site(self, key=None, val=None, *more):
        b = self.b
        st = self.st["site"]

        def set_h(h):
            st["table_h"] = round(float(h), 3)
            st["work_lift"] = float(np.clip(530.0 + (st["table_h"] - 0.769) * 1000.0, 0.0, 800.0))       # 0.769 = the table the posture was designed at (0.745 with the old pelvis height)
        if key == "wall_box":
            # 2026-12-18: the wall box (the remote's pocket by the air conditioner) is a setting of the site, not a number
            # in the code: site wall_box X Y RIM = map metres of its opening, rim height above the floor (metres).
            nums = [val] + list(more)
            if len(nums) != 3 or any(v is None for v in nums):
                raise Fail("site wall_box X Y RIM - the opening of the box in map metres, its rim in metres above the floor")
            try:
                st["wall_box"] = {"m": [float(nums[0]), float(nums[1])], "rim": float(nums[2])}
            except ValueError:
                raise Fail("site wall_box X Y RIM - X, Y and RIM are numbers")
        elif key == "auto":
            b.need_rec()
            import mrsee
            self.arms_home()
            b.head_to(0.50, 0.0)
            V = b.view()
            h = st["table_h"]
            for _ in range(3):
                est, n = mrsee.table_height(V, h)
                if est is None or n < 300:
                    raise Fail(f"no table top measurable from here (only {n} stereo points near table height) - face the table, or site table_h M")
                print("  stereo: table top %.3f m above the floor (%d points)" % (est, n), flush=True)
                if abs(est - h) < 0.004:
                    break
                h = est
            set_h(est)
            self.st.pop("scan", None)
        elif key == "table_h" and val is not None:
            set_h(val)
            self.st.pop("scan", None)
        elif (key in st or key == "map_only") and val is not None:
            st[key] = float(val)
        wb = st.get("wall_box")
        return "table_h %.3f m | work_lift %.0f | gap %.2f m%s%s" % (
            st["table_h"], st["work_lift"], st["gap"],
            " | map_only ON (go plans on the saved map alone)" if float(st.get("map_only", 0)) > 0 else "",
            " | wall_box map x %.2f y %+.2f, rim %.2f m" % (float(wb["m"][0]), float(wb["m"][1]), float(wb["rim"])) if wb else " | wall_box not set")

    # ---- what is in the hand: weight and a close look
    def _tau(self, sides, n=6):
        """holding torques of the arms at INIT with the friction averaged out: shoulder pitch, shoulder roll and elbow
        go 0.05 rad one way and back, then the other way and back; the reading after each return is taken and the two
        are averaged (a joint that arrives from opposite sides has its friction pointing opposite ways)."""
        b = self.b
        q0 = {s: np.array(mrarm.INIT[s], float) for s in sides}
        acc = {s: [] for s in sides}
        for d in (-0.05, 0.05):
            q1 = {s: q0[s].copy() for s in sides}
            for s in sides:
                q1[s][[0, 1, 3]] += d
            b.move(T=0.6, tol=0.1, **q1)
            b.move(T=0.6, tol=0.1, **q0)
            if not b.dry:
                time.sleep(0.6)                              # a bottle hanging from its neck swings a little
            v = {s: [] for s in sides}
            for _ in range(n):
                st = b.state()
                for s in sides:
                    v[s].append(st["tau_est"][s])
                if not b.dry:
                    time.sleep(0.04)
            for s in sides:
                acc[s].append(np.mean(np.array(v[s], float), axis=0))
        return {s: np.mean(acc[s], axis=0) for s in sides}

    def check(self, hand=None):
        b = self.b
        b.need_rec()
        import cv2
        side = hand or next((s for s in ("left", "right") if self.st["hold"].get(s)), None)
        if side is None or not self.st["hold"].get(side):
            raise Fail("that hand holds nothing")
        hd = self.st["hold"][side]
        b.note("看一看、掂一掂手里的东西", "举在面前拍一张近照；手臂轻轻上下动一下，用关节力矩估重量")
        A = self.arms()
        qh = self._carry(side)
        if float(np.abs(b.q(side) - qh).max()) > 0.08:
            self.go_arm(side, qh, A, speed=0.7)
        self.turn_waist(0.0)
        if not b.dry and not b.still_held(side):
            self.st["hold"][side] = None
            raise Fail("the hand is empty - the thing was lost on the way")
        A = self.arms()
        tare = (self.st.get("tare") or {}).get(side)
        if hd.get("kind") == "side":                        # held upright in its own carry pose: the weight is the one taken at the pick (same pose, empty then full)
            wtxt = "weight about %.0f g (holding torques before / after the pick, same pose; friction hides about 100 g)" % hd.get("grams", 0.0)
        elif tare is None:
            self._tau([side])
            wtxt = "weight NOT measured (no empty-hand reference: `start` takes it)"
        else:
            tau = self._tau([side])[side]
            g = self._grams(A, side, mrarm.INIT[side], tau - np.array(tare, float))
            hd["grams_check"] = g
            wtxt = "weight about %.0f g (was about %.0f g at the pick)" % (g, hd.get("grams", 0.0))
        # close-up: the part of the left eye where the thing hangs below the fingertips, three times enlarged
        tip = A.tip(side, qh)
        hang = float(hd.get("top_h") or hd.get("h") or 0.1) if hd.get("kind") == "neck" else 0.5 * float(max(hd.get("size", [0.1])))
        above = 0.06
        if hd.get("kind") == "side":                        # the bottle stands in the jaws: dz below the fingertips, the rest above
            hang, above = float(hd["dz"]), float(hd["top_h"] - hd["dz"]) + 0.03
        try:
            p, y = b.aim(tip + np.array([0.0, 0.0, 0.5 * (above - hang)]))
            self.look(p, y)
        except Exception:  # noqa: BLE001
            pass
        V = b.view()
        box = np.array([tip + np.array([dx, dy, dz]) for dx in (-0.07, 0.07) for dy in (-0.07, 0.07) for dz in (above, -(hang + 0.04))])
        uv, ok = V.project(box, "left")
        pic = "no picture (the hand is outside the camera's view)"
        if ok.sum() >= 4:
            u0, v0 = np.maximum(uv[ok].min(0).astype(int) - 10, 0); u1, v1 = uv[ok].max(0).astype(int) + 10
            crop = V.L[v0:v1, u0:u1]
            if crop.size:
                k = min(3.0, 1000.0 / max(crop.shape[:2]))
                b.peek("check", cv2.resize(crop, None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC))
                pic = "picture check (%d x %d px of the camera, enlarged %.1fx)" % (crop.shape[1], crop.shape[0], k)
        if not b.dry:
            b.c.move(T=0.8, wait=False, head=[0.42, 0.0])
        return f"{hd.get('what')} in the {side} hand | {wtxt} | {pic}"

    # ---- drop
    def drop(self, hand=None):
        b = self.b
        b.need_rec()
        side = hand or next((s for s in ("left", "right") if self.st["hold"].get(s)), None)
        if side is None:
            raise Fail("neither hand holds anything")
        if not self.st.get("bin"):
            raise Fail("the bin position is not known - bin X Y")
        self._bin_now()
        if (self.st["hold"].get(side) or {}).get("kind") == "side":
            return self._drop_side(side)
        bx = self.W2P(self.st["bin"]["w"])
        zrim = self.st["bin"]["h"] - (L.PELVIS_Z0 + b.lift_now / 1000.0)
        b.note("扔进垃圾桶", "垃圾桶在 x %.2f y %+.2f，手移到桶口上方松开" % (bx[0], bx[1]))
        b.gaze(np.r_[bx, zrim])
        best = None
        bear = math.atan2(bx[1], bx[0])
        init_q = np.array(mrarm.INIT[side], float)

        def over(Aw, z, yaws):
            """hand over the bin. First the plain posture: the one nearest the carry pose, fingers pointing forward and down
            with the wrist camera on the far side, wrist inside WRIST_SAFE - the way the hand picked the thing up (operator
            2026-11-24: the wound-up posture the free search gave for the first paper drop looked bizarre). Any posture only
            when that one does not exist."""
            why_ = ""
            for natural in (True, False):
                self.hand_up = np.array([1.0, 0.0, 0.0]) if natural else None
                self.wrist_safe = natural
                A_ = self._ws(mrarm.Arms(b.cal, Aw.table_z, Aw.edge_x, Aw.waist)) if natural else Aw
                for yaw_ in (yaws[::-1] if natural else yaws):
                    try:
                        q_, _t = self._top_at(A_, side, bx, z, yaw_, 0.02, seeds=[init_q] if natural else None)
                        if not natural:
                            print("  note: no plain posture over the bin - taking a wound-up one", flush=True)
                        self.wrist_safe = False
                        return q_
                    except Fail as e_:
                        why_ = str(e_)
            self.wrist_safe = False
            raise Fail(why_)
        for w in sorted({0.0, round(float(np.clip(bear, -0.52, 0.52)), 2), round(float(np.clip(bear, -0.3, 0.3)), 2)}, key=lambda v: abs(v - float(np.clip(bear, -0.52, 0.52)))):
            A = mrarm.Arms(b.cal, b.table_z(), self._edge(), w)
            for dz in (0.15, 0.32):
                try:
                    q = over(A, zrim + dz, (bear, bear + math.pi / 2))
                    best = (w, q, dz); break
                except Fail as e:
                    why = str(e)
            if best:
                break
        walked = None
        if not best:
            # not reachable from here: go to it. Back off, turn so the bin lies ahead of this hand's shoulder, drive up,
            # drop, and come back the same way.
            b.note("垃圾桶够不到，走过去扔", "后退 → 转向垃圾桶 → 靠近 → 松手 → 原路返回")
            self.backoff(TURN_CLEAR)
            bx = self.W2P(self.st["bin"]["w"])
            ys = 0.20 if side == "left" else -0.20
            rr = float(np.linalg.norm(bx + np.array([WAIST_O, 0.0])))
            th = math.atan2(bx[1], bx[0] + WAIST_O) - math.asin(float(np.clip(ys / max(rr, 0.25), -1, 1)))
            th = b.turn(wrap(th))
            bx = self.W2P(self.st["bin"]["w"])
            dd = b.drive(float(bx[0] - 0.46))
            walked = (th, dd)
            bx = self.W2P(self.st["bin"]["w"])
            # operator 2026-11-20 / 11-23: lower the body first, then let go just above the rim ("肯定纸团也是要升降") -
            # the lift goes down until a hand 15 cm above the rim is at about the height the hands carry at. NOT YET RUN.
            lift0 = b.lift_now
            # a light thing (paper ball) is let go right at the rim - operator 2026-11-23: "纸团可能需要降到更低才能准确扔进去";
            # a bottle hanging from its neck keeps 15 cm (it reaches down into the bin by itself)
            dzs = (0.15, 0.32) if (self.st["hold"].get(side) or {}).get("kind") == "neck" else (0.04, 0.10, 0.15, 0.32)
            # a thing held from above: the body stops where the hand over the rim is 15 cm below the pelvis - there the plain
            # posture of the grasp (fingers forward and down, 43 deg) exists; with the lift at 20 only wound-up ones do
            # (offline probe dev/drop_pose_probe.py, 2026-11-24; operator: the first paper drop looked bizarre)
            neck_ = (self.st["hold"].get(side) or {}).get("kind") == "neck"
            low = float(np.clip((self.st["bin"]["h"] + dzs[0] - L.PELVIS_Z0 + (0.0 if neck_ else 0.15)) * 1000.0, 20.0, lift0))
            if lift0 - low > 15:
                b.note("降低身体再扔", "升降从 %.0f 降到 %.0f，手降到桶口上方约 %.0f cm 再松开" % (lift0, low, dzs[0] * 100))
                b.lift_to(low)
            zrim = self.st["bin"]["h"] - (L.PELVIS_Z0 + b.lift_now / 1000.0)
            A = mrarm.Arms(b.cal, None, None, 0.0)
            for dz in dzs:
                try:
                    q = over(A, zrim + dz, (0.0, math.pi / 2))
                    best = (0.0, q, dz); break
                except Fail as e:
                    why = str(e)
            if not best:
                b.lift_to(lift0)
                b.drive(-walked[1]); b.turn(-walked[0])
                raise Fail(f"{side} hand cannot get above the bin even next to it ({why})")
        w, q, dz = best
        A = mrarm.Arms(b.cal, b.table_z(), None if walked else self._edge(), w)
        carry = np.array(mrarm.INIT[side])
        if abs(b.waist - w) > 0.02:
            self.go_arm(side, carry, self.arms())
            self.turn_waist(w)
        self.go_arm(side, q, A, speed=0.8, via_up=carry)
        b.set_grip(side, L.GRIP_MAX * 0.9, T=0.35, wait=0.35)
        what = self.st["hold"][side] and self.st["hold"][side].get("what")
        self.st["hold"][side] = None
        self.go_arm(side, carry, A, speed=0.8)
        b.set_grip(side, 0.5, T=0.5)
        self.turn_waist(0.0)
        if walked:
            b.lift_to(lift0)
            b.drive(-walked[1]); b.turn(-walked[0])
            self.st["docked"] = False
            return f"released {what} {dz * 100:.0f} cm above the bin rim (body lowered first) | hand {side} | walked to the bin and back - scan again before the next pick"
        return f"released {what} above the bin ({dz * 100:.0f} cm over the rim) | hand {side}"

    def _drop_side(self, side):
        """a bottle held by its body goes to the bin mouth up: the hand keeps its turn, reaches out over the bin at the
        height it carries at, and opens"""
        b = self.b
        hd = self.st["hold"][side]
        p = float(hd.get("p", SIDE_PITCH[0]))
        sg = 1.0 if side == "left" else -1.0
        self.arms_home()

        def solve():
            bx = self.W2P(self.st["bin"]["w"])
            A = mrarm.Arms(b.cal, None, None, b.waist)
            zt = float(A.tip(side, b.q(side))[2])
            info = ""
            for a in (0.0, -0.2 * sg, 0.2 * sg):
                q, info = self._side_q(A, side, bx, zt, a, p, [b.q(side)])
                if q is not None:
                    return A, q, bx, info
            return A, None, bx, info
        A, q, bx, info = solve()
        b.note("扔进垃圾桶（瓶口朝上）", "垃圾桶在 x %.2f y %+.2f，手平伸到桶口上方松开" % (bx[0], bx[1]))
        walked = None
        if q is None:
            b.note("垃圾桶够不到，走过去扔", "转向垃圾桶 → 靠近 → 松手 → 原路返回")
            self.backoff(TURN_CLEAR)
            bx = self.W2P(self.st["bin"]["w"])
            ys = 0.22 * sg
            rr = float(np.linalg.norm(bx + np.array([WAIST_O, 0.0])))
            th = math.atan2(bx[1], bx[0] + WAIST_O) - math.asin(float(np.clip(ys / max(rr, 0.25), -1, 1)))
            th = b.turn(wrap(th))
            bx = self.W2P(self.st["bin"]["w"])
            dd = b.drive(float(bx[0] - SIDE_X))
            walked = (th, dd)
            A, q, bx, info = solve()
            if q is None:
                b.drive(-walked[1]); b.turn(-walked[0])
                raise Fail(f"{side} hand cannot reach out over the bin even next to it (bin at x {bx[0]:.2f} y {bx[1]:+.2f}: {info})")
        # operator 2026-11-20 (the first drop let go 50 cm above the rim and the bottle landed beside the bin): "先降低一点
        # 高度然后再往里丢". The lift goes down until the bottle's bottom is about 10 cm above the rim. NOT YET RUN on the robot.
        lift0 = b.lift_now
        bottom = L.PELVIS_Z0 + lift0 / 1000.0 + float(A.tip(side, b.q(side))[2]) - float(hd.get("dz", 0.08))
        low = float(np.clip(lift0 - (bottom - self.st["bin"]["h"] - 0.10) * 1000.0, 20.0, lift0))
        if lift0 - low > 15:
            b.lift_to(low)
        b.gaze(np.r_[bx, self.st["bin"]["h"] - (L.PELVIS_Z0 + b.lift_now / 1000.0)])
        self.go_arm(side, q, A, speed=0.7)
        time.sleep(0.3)
        b.set_grip(side, L.reading_for(side, 66.0), T=0.3, wait=0.4)
        self.st["hold"][side] = None
        self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.8)
        b.set_grip(side, 0.5, T=0.4)
        if lift0 - low > 15:
            b.lift_to(lift0)
        if walked:
            b.drive(-walked[1]); b.turn(-walked[0])
            self.st["docked"] = False
            return f"released the bottle mouth up over the bin | hand {side} | walked to the bin and back"
        return f"released the bottle mouth up over the bin | hand {side}"

    def _place_side(self, side, xy, hd):
        """set a bottle held by its body down upright at xy: in from the front 5 cm up, down, open, straight back"""
        b = self.b
        cw = self.P2W(xy)
        if not self.st.get("docked") or not (SIDE_X - 0.07 <= xy[0] <= SIDE_X + 0.05):
            print("  dock:", self.dock(keep=[(cw, SIDE_X)]), flush=True)
        self.to_work_lift()
        c = self.W2P(cw)
        tz = b.table_z()
        z = tz + hd["dz"] + 0.004
        # the bottle stands upright only with the fingers as far below level as they were when they took it
        pl = self._side_plan(c, z, side, pitches=[float(hd["p"])] if hd.get("p") is not None else None)
        b.note("把水瓶放到 x %.2f y %+.2f（瓶口朝上）" % (c[0], c[1]), "手平着送过去，放下，松开，手直着退回来")
        b.gaze(np.r_[c, z])
        self.turn_waist(pl["w"])
        A = self.arms()
        a, p = pl["a"], pl["p"]
        q, info = self._side_q(A, side, c, z, a, p, [pl["q"]])
        qu, _ = self._side_q(A, side, c, z, a, p, [pl["qu"]], up=0.05)
        qp, _ = self._side_q(A, side, c, z, a, p, [pl["qp"]], back=SIDE_BACK)
        if q is None or qu is None or qp is None:
            raise Fail(f"{side} hand cannot set it down there ({info})")
        self.go_arm(side, qu, A, speed=0.6)
        b.move(T=1.0, **{side: q})
        time.sleep(0.2)
        b.set_grip(side, L.reading_for(side, 66.0), T=0.3, wait=0.3)
        self.st["hold"][side] = None
        b.move(T=1.2, **{side: qp})
        self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.8)
        b.set_grip(side, 0.5, T=0.4)
        self.turn_waist(0.0)
        return f"set down {hd['what']} upright at x {c[0]:.2f} y {c[1]:+.2f} | hand {side}"

    # ---- place
    def place(self, hand, x, y=None, deg=None):
        b = self.b
        b.need_rec()
        side = hand
        hd = self.st["hold"].get(side)
        if not hd:
            raise Fail(f"{side} hand holds nothing")
        if str(x) == "p":                                   # place HAND p: at the last `point`
            if not self.st.get("point"):
                raise Fail("no point measured - view, then point U V 0")
            x, y = self.W2P(self.st["point"]["w"])
        xy = np.array([float(x), float(y)])
        if hd["kind"] == "side":
            return self._place_side(side, xy, hd)
        tz = b.table_z()
        d, yerr = self.facing()[:2]
        edge_dir = math.pi / 2 + yerr                      # direction of the faced edge in P
        if hd["kind"] == "neck":
            z, yaws = tz + hd["top_h"] - 0.035 + 0.004, [0.0, math.pi / 2, math.pi / 4, -math.pi / 4]
        else:
            yobj = edge_dir + math.radians(float(deg) if deg is not None else 0.0)
            yaws = [yobj + hd["close_yaw_rel"]]
            u = np.array([math.cos(yobj), math.sin(yobj)])
            xy = xy - u * hd.get("long", 0.0)              # the hand is not at the object's middle
            z = tz + hd["dz"] + 0.003
        b.note("放到 x %.2f y %+.2f" % (float(x), float(y)), "摆放方向相对桌沿 %s°" % ("0" if deg is None else deg))
        b.gaze(np.r_[xy, z])
        s2, q, tilt, yaw, w = self.reach(xy, z, yaws, side, clear=-0.02)
        carry = np.array(mrarm.INIT[side])
        if abs(b.waist - w) > 0.02:
            self.go_arm(side, carry, self.arms()); self.turn_waist(w)
        A = self.arms()
        q, tilt = self._top_at(A, side, xy, z, yaw, -0.02)
        qp, _ = A.ik(side, A.tip(side, q) + np.array([0, 0, PRE_UP]), A.dex(side, q)[:3, 0], A.dex(side, q)[:3, 1], [q], clear=0.0, pos_tol=0.006)
        if qp is None:
            qp, _ = self._top_at(A, side, xy, z + PRE_UP, yaw, 0.0, seeds=[q])
        self.go_arm(side, qp, A, speed=0.7, via_up=carry)
        r = b.move(T=1.2, contact=0.05, **{side: q})
        b.set_grip(side, L.reading_for(side, min(66.0, hd["width_mm"] + 22.0)), T=0.4, wait=0.3)
        b.move(T=0.8, **{side: qp})
        self.st["hold"][side] = None
        self.go_arm(side, carry, A, speed=0.8)
        b.set_grip(side, 0.5, T=0.5)
        self.turn_waist(0.0)
        return f"set down {hd['what']} at x {float(x):.2f} y {float(y):+.2f} | touched {r == 'contact'} | hand {side}"

    def stow(self, hand, depth=None):
        """Seat a face-up remote in a wall pocket using its measured grasp and the two inner lips."""
        b = self.b
        b.need_rec()
        held = self.st["hold"].get(hand) or {}
        grasp = held.get("remote_grasp")
        if not grasp or not b.still_held(hand):
            raise Fail("need the remote held with pick ID screen")
        pts = self.st.get("points", [])
        pose = np.array(b.state()["odom"][:3])
        if len(pts) != 2 or any(not p.get("stereo") or p.get("t", 0) < held["t"] or
                                np.linalg.norm(np.array(p["odom"][:2]) - pose[:2]) > 0.01 or
                                abs(wrap(p["odom"][2] - pose[2])) > 0.02 for p in pts):
            raise Fail("from the current station, stereo-point at the front and rear inner lips")
        front, rear = [np.r_[self.W2P(p["w"]), p["z_floor"]] for p in pts]
        gap = rear[:2] - front[:2]
        width = np.linalg.norm(gap)
        if not (held["h"] + 0.005 < width < held["size"][0] and gap[0] > 0.8 * width
                and abs(front[2] - rear[2]) < 0.012):
            raise Fail("lip measurements do not describe a clear slot facing the robot")
        inward = np.r_[gap / width, 0.]
        up = np.array([0., 0., 1.])
        # Map the directions measured in the hand at pick time to display-up, buttons toward the room.
        u, f = np.array(grasp["up"]), np.array(grasp["face"])
        rotation = np.column_stack((up, -inward, np.cross(up, -inward))) @ np.vstack((u, f, np.cross(u, f)))
        bottom = rotation @ grasp["bottom"]
        max_depth = -bottom[2] - 0.03
        if depth is None:
            min_depth = max(0.03, held["size"][0] * 0.30)
        else:
            requested = float(depth)
            if not 0.025 < requested <= max_depth:
                raise Fail("seating depth must leave the fingers above the rim")
            min_depth, max_depth = requested - 0.008, requested + 0.005
        if min_depth >= max_depth:
            raise Fail("seating depth must leave the fingers above the rim")
        rim = (front + rear) / 2
        if not b.at_init(hand):
            raise Fail("carry the remote to the wall at INIT before stow; inspect any interrupted insertion first")
        want = np.clip((rim[2] - bottom[2] - L.PELVIS_Z0 - 0.06) * 1000, 0, 820)
        b.lift_to(float(want))
        rim[2] -= L.PELVIS_Z0 + b.lift_now / 1000
        above = rim - bottom + 0.035 * up
        A = mrarm.Arms(b.cal, waist=b.waist)
        other = "right" if hand == "left" else "left"
        spheres = A.spheres(other, b.q(other))
        start = b.q(hand)
        path = []

        def clear_path(q0, q1, carrying=True):
            ok, why = A.path(hand, q0, q1, other=spheres)
            if not ok:
                raise Fail(f"wall-pocket path blocked ({why})")
            # The arm planner knows the robot, but not this wall. The rear inside lip
            # gives a conservative wall plane. Sweep the hand and the carried remote.
            count = max(2, int(np.ceil(np.max(np.abs(q1 - q0)) / 0.025)) + 1)
            for qtest in np.linspace(q0, q1, count):
                links = A.spheres(hand, qtest)
                extent = np.max(links[:, :3] @ inward + links[:, 3])
                if carrying:
                    rot = A.dex(hand, qtest)[:3, :3]
                    base = A.tip(hand, qtest) + rot @ grasp["bottom"]
                    length_dir, face_dir = rot @ u, rot @ f
                    extent = max(extent, base @ inward + max(0., length_dir @ inward) * held["size"][0]
                                 + abs(face_dir @ inward) * held["h"] / 2
                                 + abs(np.cross(length_dir, face_dir) @ inward) * held["size"][1] / 2)
                if extent > rear[:2] @ inward[:2]:
                    raise Fail("wall-pocket path crosses the back of the holder")

        def waypoint(target, carrying=True):
            prev = path[-1] if path else start
            seeds = [prev] if path else [prev] + A.seeds(hand, target, rotation[:, 0], rotation[:, 1], n=6)
            q, why = A.ik(hand, target, rotation[:, 0], rotation[:, 1], seeds, other=spheres,
                          pos_tol=0.003, ang_tol=3., fixed_sign=True, ref=prev, near=0.6 if path else None)
            if q is None:
                raise Fail(f"wall-pocket pose unreachable ({why}); change station and remeasure")
            clear_path(prev, q, carrying)
            path.append(q)

        waypoint(above - 0.075 * inward)
        waypoint(above)
        # Short vertical increments bound the travel after a premature rim contact.
        for distance in np.linspace(0, max_depth, int(math.ceil(max_depth / 0.012)) + 2):
            waypoint(rim - bottom - distance * up)
        last_insert = len(path) - 1

        b.note("把空调遥控器插入墙盒", "显示屏向上，按钮朝外，沿盒口下降并检查入盒深度")
        for index, q in enumerate(path[:last_insert + 1]):
            if not b.still_held(hand):
                raise Fail("remote slipped; inspect holder and hand")
            contact = b.move(T=b.arm_T(hand, q, speed=0.45), tol=0.02, contact=0.05, **{hand: q})
            if contact == "contact" or (b.dry and index == last_insert):
                measured = A.tip(hand, b.q(hand)) + A.dex(hand, b.q(hand))[:3, :3] @ grasp["bottom"]
                if (index < 2 or not min_depth <= rim[2] - measured[2] <= max_depth + 0.004 or
                        np.linalg.norm(measured[:2] - rim[:2]) > 0.006):
                    raise Fail("early or off-centre contact; remote retained, inspect before recovery")
                break
        else:
            raise Fail("no seating contact at expected depth; remote retained")
        if not b.still_held(hand):
            raise Fail("remote slipped before release; inspect holder")
        # Plan from the actual contact pose (the pocket may be shallower than the last waypoint).
        path = [b.q(hand)]
        waypoint(A.tip(hand, path[0]) - 0.075 * inward, carrying=False)
        clear_path(path[-1], start, carrying=False)
        b.set_grip(hand, L.GRIP_MAX, T=0.5, wait=0.25)
        if L.open_mm(hand, b.grip(hand)) < held["width_mm"] + 3:
            raise Fail("jaws did not open clear of remote; inspect before withdrawing")
        self.st["hold"][hand] = None
        b.save()
        if b.move(T=b.arm_T(hand, path[-1], speed=0.45), contact=0.05, **{hand: path[-1]}) == "contact":
            raise Fail("remote released; hand contacted holder while withdrawing")
        b.move(T=b.arm_T(hand, start), **{hand: start})
        b.gaze(rim)
        if b.dry:
            return "dry plan completed with simulated seating contact"
        return "remote released in wall pocket | verify display above rim in head.jpg"

    # ---- the wall ahead, by the lidar
    def _wall_ahead(self, yc, zc, sec=1.5, show=False):
        """-> (a, k, rms, n): the wall ahead is x = a + k * (y - yc) in P (waist at 0). Fitted to the lidar points 1.0-2.0 m
        above the floor, 0.4 m to either side of yc, leaving out a window round (yc, zc) where the box hangs.
        show: print how far things stick out of the wall round (yc, zc)."""
        import mrmap
        if abs(self.b.waist) > 0.03:
            raise Fail("the waist must be at 0 to measure the wall")
        p = mrmap._scan(sec).copy()
        p[:, 0] -= WAIST_O
        # MEASURED 2026-11-23: standing 0.5 m from the wall the lidar has no point on it above 0.5 m (too near, the body is in
        # the way) - the wall is read off its lowest part (0.08-0.32 m, under the row of sockets) and taken as plumb
        q = p[(p[:, 0] > 0.20) & (p[:, 0] < 1.3) & (p[:, 1] - yc > -0.20) & (p[:, 1] - yc < 0.25) & (p[:, 2] > 0.08) & (p[:, 2] < 0.32)]
        w = q
        if len(w) < 300:
            raise Fail("the lidar has only %d points on the wall ahead" % len(w))
        a, k = float(np.median(w[:, 0])), 0.0
        for tol in (0.10, 0.06, 0.04, 0.03, 0.02, 0.02):
            m = np.abs(w[:, 0] - (a + k * (w[:, 1] - yc))) < tol
            if m.sum() < 200:
                raise Fail("no flat wall ahead in the lidar points (%d of %d fit)" % (m.sum(), len(w)))
            k, a = [float(v) for v in np.polyfit(w[m, 1] - yc, w[m, 0], 1)]
        r = w[m, 0] - (a + k * (w[m, 1] - yc))
        rms = float(np.sqrt(np.mean(r ** 2)))
        # MEASURED 2026-11-23 at the wall beside the air conditioner: with this fit saying the fingertips were 45 mm off the
        # wall they were within about 5-10 mm of it (wrist picture: the box as large as at the touch of 17:18, the
        # finger shadows at the fingertips). The wall up at 1.5 m is taken 40 mm nearer than the fit low down. Cause not found.
        a -= 0.040
        if show:
            q = p[(p[:, 0] > 0.20) & (p[:, 0] < 1.3)]
            out = a + k * (q[:, 1] - yc) - q[:, 0]             # + = this far in front of the wall
            ys = np.arange(-0.20, 0.4501, 0.05)
            print("  in front of the fitted wall, mm (median | count); columns y - yc = " + " ".join("%+4.0f" % (v * 1000) for v in ys) + " mm", flush=True)
            for z in np.arange(0.60, 0.04, -0.04):
                row = []
                for y in ys:
                    s = (np.abs(q[:, 1] - yc - y) < 0.025) & (np.abs(q[:, 2] - z) < 0.02)
                    row.append("%4.0f|%-4d" % (np.median(out[s]) * 1000, s.sum()) if s.sum() >= 3 else "    .    ")
                print("  z %.2f  " % z + " ".join(row), flush=True)
        return a, k, rms, int(m.sum())

    def wall(self, y=None, z=None):
        """measure only: the wall ahead and what sticks out of it round the last point (or round Y Z_FLOOR in metres)"""
        pt = self.st.get("point")
        if y is None and not pt:
            raise Fail("point at the box first, or give Y Z")
        yc = float(y) if y is not None else float(self.W2P(pt["w"])[1])
        zc = float(z) if z is not None else float(pt["z_floor"])
        a, k, rms, n = self._wall_ahead(yc, zc, sec=3.0, show=True)
        return "wall %.3f m ahead of the waist axis at y %+.3f | turned %+.1f deg | rms %.0f mm, %d points | window round z %.2f m" % (
            a, yc, math.degrees(math.atan(k)), rms * 1000, n, zc)

    # ---- pen into holder
    def into(self, hand, i, *a):
        b = self.b
        b.need_rec()
        side = hand
        a = list(a)
        if str(i) in ("nudge", "drop", "back", "step", "wall"):
            return self._into_jog(hand, str(i), [float(v) for v in a])
        if str(i) == "cup":
            return self._into_cup(side, a)
        opt = {"gap": 20.0, "dy": 0.0, "dz": 0.0, "tilt": None}           # gap MM: fingertips stay this far off the wall; dy / dz MM: shift left / up
        for key in opt:
            if key in a:
                k = a.index(key); opt[key] = float(a[k + 1]); del a[k:k + 2]
        flip = "flip" in a                                  # flip: the hand upside down (wrist camera underneath). Default = the right way up, camera on top (operator 2026-11-23)
        if flip:
            a.remove("flip")
        if "look" in a:                                     # look: go over the opening, take the pictures, come back - still holding
            a.remove("look"); opt["look"] = 1.0
        if "hold" in a:                                     # hold: like look, but the hand stays over the opening
            a.remove("hold"); opt["look"] = 1.0; opt["hold"] = 1.0
        test = bool(a) and a[0] == "test"                  # into HAND p test [HANG_MM]: empty-handed reach check, no gripper action
        hd = self.st["hold"].get(side)
        if test:
            hg = float(a[1]) / 1000.0 if len(a) > 1 else 0.09
            hd = {"what": "test", "long": 0.0, "size": [2 * hg, 0.05], "long_sign": 1.0}
        elif not hd:
            raise Fail(f"{side} hand holds nothing")
        hang = hd["size"][0] / 2 + (-1.0 if flip else 1.0) * abs(hd.get("long", 0.0))   # length below the fingers once the thing points down
        wall = str(i) in ("p", "box")
        if str(i) == "box":
            # 2026-11-27: the remote box on the wall is a FIXED thing (operator 2026-11-26: fixed things keep their
            # numbers). With the lift at the top the head is level with it and `point U V 735` cannot be solved.
            # 2026-12-18: its place is a setting of the site (`site wall_box X Y RIM`), not a number in the code.
            wb = self.st["site"].get("wall_box")
            if not wb or len(wb.get("m") or []) != 2 or wb.get("rim") is None:
                raise Fail("no wall box stored for this site - set it with: site wall_box X Y RIM (map metres of the box opening, rim height above the floor) | "
                           "or use `into HAND p` with the opening at the last `point`")
            if not self.st.get("map"):
                raise Fail("no map yet - survey first")
            import mrmap
            self.st["point"] = {"w": [float(v) for v in mrmap.map2odom(self.st["map"]["T"], list(wb["m"]))], "z_floor": float(wb["rim"]),
                                "stereo": False, "odom": list(b.state()["odom"][:3]), "t": time.time()}
        if wall:
            return self._into_wall(side, hd, hang, flip, test, opt)
        o = self.obj(i)
        if not self.st.get("docked"):
            self.dock(); o = self.obj(i)
        tz = b.table_z()
        A = self.arms()
        c = np.array(o["top"][:2] if o.get("top") else o["xy"], float)
        ztop = tz + o.get("top_h", o["h"])
        b.note(f"把笔插进 {i} 号笔筒", "笔转成竖直，笔尖对准筒口上方再往下送")
        past = 0.0
        b.gaze(np.r_[c, ztop])
        # which way the long part of the pen points in the gripper frame (it lay along the gripper's z axis)
        T0 = A.dex(side, b.q(side))
        sgn = 1.0 if hd.get("long_sign", 0.0) >= 0 else -1.0
        best = None
        for ang in (math.atan2(c[1], c[0]), 0.0, 0.5 if side == "left" else -0.5, -0.5 if side == "left" else 0.5):
            X = np.array([math.cos(ang), math.sin(ang), 0.0])
            Z = sgn * np.array([0.0, 0.0, -1.0])
            Y = np.cross(Z, X)
            # on a wall the fingers point at the wall: keep the fingertips over the middle of the opening, not past it
            tip = np.r_[c, ztop + 0.025 + hang] + (past if wall else 0.015) * X
            q, info = A.ik(side, tip, X, Y, A.seeds(side, tip, X, Y, n=3) + [b.q(side), mrarm.INIT[side]], clear=0.0, pos_tol=0.006, ang_tol=8.0, fixed_sign=True)
            print("  try fingers yaw %+.0f deg: tip x %.3f y %+.3f, %.3f m above the floor (lift %.0f): %s" % (
                math.degrees(ang), tip[0], tip[1], tip[2] + L.PELVIS_Z0 + b.lift_now / 1000.0, b.lift_now, "ok" if q is not None else info), flush=True)
            if q is not None:
                best = (q, X, Y, tip); break
        if best is None:
            raise Fail(f"{side} hand cannot hold it upright over the opening ({info}) - opening too high: hold the thing nearer its middle (pick without end), or stand nearer")
        q, X, Y, tip = best
        self.go_arm(side, q, A, speed=0.6, via_up=np.array(mrarm.INIT[side]))
        down = min(0.07, hang - 0.02)
        q2, _ = A.ik(side, tip - np.array([0, 0, down]), X, Y, [q], clear=0.0, pos_tol=0.006, ang_tol=8.0, fixed_sign=True)
        if q2 is not None:
            b.move(T=1.0, **{side: q2})
        if not b.dry:
            time.sleep(0.3)
            tp = A.tip(side, b.q(side))
            zfl = float(tp[2]) + L.PELVIS_Z0 + b.lift_now / 1000.0
            print("  at the release: tip x %.3f y %+.3f, %.3f m above the floor (asked x %.3f y %+.3f, %.3f m) | lift %.0f | hang %.0f mm | joint error max %.3f rad" % (
                tp[0], tp[1], zfl, (tip - np.array([0, 0, down]))[0], (tip - np.array([0, 0, down]))[1], (tip - np.array([0, 0, down]))[2] + L.PELVIS_Z0 + b.lift_now / 1000.0,
                b.lift_now, hang * 1000, float(np.abs(b.q(side) - (q2 if q2 is not None else q)).max())), flush=True)
            try:
                import mrsee
                V = b.view(); img = mrsee.ticks(V.rectify()["rl"])
                self._mark_tips(V, img, target=np.r_[c, ztop], tag="into")
                b.peek("into", img)
            except Exception as e:  # noqa: BLE001
                print("  into picture failed:", e, flush=True)
            self._wrist_pic(side, "wrist_into", [np.r_[c, ztop]])
        if test:
            q3, _ = A.ik(side, (tip - np.array([0, 0, down])) - 0.06 * X + np.array([0, 0, 0.04]), X, Y, [q2 if q2 is not None else q], clear=0.0, pos_tol=0.01, ang_tol=10.0, fixed_sign=True)
            if q3 is not None:
                b.move(T=0.8, **{side: q3})
            self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.8)
            return f"test reach over the opening OK | hand {side} | lowered {down * 1000:.0f} mm | pictures into / wrist_into"
        b.set_grip(side, L.reading_for(side, 45.0), T=0.35, wait=0.35)
        self.st["hold"][side] = None
        q3, _ = A.ik(side, (tip - np.array([0, 0, down])) - 0.06 * X + np.array([0, 0, 0.04]), X, Y, [q2 if q2 is not None else q], clear=0.0, pos_tol=0.01, ang_tol=10.0, fixed_sign=True)
        if q3 is not None:
            b.move(T=0.8, **{side: q3})
        self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.8)
        b.set_grip(side, 0.5, T=0.5)
        return f"{hd.get('what')} released into {'the holder at the point' if wall else 'container ' + str(i)} | hand {side}"

    def _into_cup(self, side, a):
        """a held pen into the pen holder standing on the table: into HAND cup [hold|test [HANG_MM]] [dx MM] [dy MM] [dz MM]
        [above MM] [down MM] [hang MM] [lift MM].
        The opening is the point stored by `point U V H cup` (its middle, H = the rim's height above the table).
        The pen's long part is turned straight down (from the direction it had in the hand at the grasp, so the lean of the
        fingers at the grasp is taken out), its lower end comes to `above` (25) mm over the middle of the opening - reached
        from 8 cm higher, straight down. Then: plain = lower `down` mm, let go, straight up, INIT. `hold` = wait there with
        pictures; go on with `into HAND nudge DX DY DZ`, `into HAND drop`, `into HAND back`. `test` = empty hand, as hold."""
        b = self.b
        a = list(a)
        opt = {"dx": 0.0, "dy": 0.0, "dz": 0.0, "above": 25.0, "down": None, "hang": None, "lift": None, "lean": None, "cx": None, "cy": None}
        for key in opt:
            if key in a:
                k = a.index(key); opt[key] = float(a[k + 1]); del a[k:k + 2]
        hold = "hold" in a
        test = "test" in a
        cup = self.st.get("cup")
        if not cup:
            raise Fail("no pen holder stored - view, then point U V 110 cup on the middle of its opening")
        hd = self.st["hold"].get(side)
        if test:
            if hd:
                raise Fail(f"{side} hand holds something - test is for the empty hand")
            nums = [v for v in a if v.replace(".", "").isdigit()]
            hang = float(nums[0]) / 1000.0 if nums else 0.11
            hd = {"what": "test", "long_dir": [0.0, 0.0, -1.0]}
        elif not hd:
            raise Fail(f"{side} hand holds nothing")
        else:
            hang = hd["size"][0] / 2 + abs(hd.get("long", 0.0))
        if opt["hang"] is not None:
            hang = opt["hang"] / 1000.0
        self.wrist_safe = True
        if opt["lift"] is not None and abs(b.lift_now - opt["lift"]) > 8:
            self.arms_carry(); b.lift_to(float(np.clip(opt["lift"], 20.0, 820.0)))
        A = self._ws(mrarm.Arms(b.cal, b.table_z(), self._edge(), b.waist))
        c = self.W2P(cup["w"]) + np.array([opt["dx"], opt["dy"]]) / 1000.0
        if opt["cx"] is not None and b.dry:                 # dry only: as if the opening were at cx cy (m, P) - to find the stance
            c = np.array([opt["cx"], opt["cy"] if opt["cy"] is not None else c[1]])
        ztop = float(cup["z_floor"]) + opt["dz"] / 1000.0 - (L.PELVIS_Z0 + b.lift_now / 1000.0)
        zfl = lambda z: z + L.PELVIS_Z0 + b.lift_now / 1000.0    # noqa: E731
        d = np.asarray(hd.get("long_dir") or [0.0, 0.0, -1.0 if hd.get("long_sign", 1.0) < 0 else 1.0], float)
        d[1] = 0.0
        d = d / max(1e-9, float(np.linalg.norm(d)))
        if opt["lean"] is not None:                         # test: as if the grasp had been made with the fingers leaning this much
            a_ = math.radians(opt["lean"]); d = np.array([-math.sin(a_), 0.0, -math.cos(a_)])
        if d[2] > 0:
            # the long part is on the wrist-camera side: putting IT down would turn the hand over (camera underneath). The
            # hand stays the right way up and the SHORT end goes in first (operator 2026-11-24: camera never toward the body)
            d = -d
            if opt["hang"] is None and not test:
                hang = hd["size"][0] / 2 - abs(hd.get("long", 0.0))
            print("  the long part is on the camera side: the hand stays the right way up, the short end (%.0f mm) goes down" % (hang * 1000), flush=True)
        kap = 1.0
        phi = math.atan2(-d[0], abs(d[2]))                  # fingers this far above level so that the long part hangs plumb
        b.note("把笔放进笔筒", "笔转成竖直（长的那段朝下），笔尖到筒口正中上方 %d mm，再直着往下送；筒口离地 %.2f m" % (opt["above"], zfl(ztop)))
        print("  opening at x %.3f y %+.3f, %.3f m above the floor (%.0f mm above the table as set) | the pen hangs %.0f mm below the fingertips | fingers %+.0f deg above level" % (
            c[0], c[1], zfl(ztop), (ztop - b.table_z()) * 1000, hang * 1000, math.degrees(phi)), flush=True)
        b.gaze(np.r_[c, ztop])
        up = np.array([0.0, 0.0, 1.0])
        tip = np.r_[c, ztop + opt["above"] / 1000.0 + hang]
        best, info = None, ""
        base = math.atan2(c[1], c[0])
        sgn = 1.0 if side == "left" else -1.0
        for ang in (0.0, base, -0.4 * sgn, -0.8 * sgn, 0.4 * sgn, -1.2 * sgn):
            H = np.array([math.cos(ang), math.sin(ang), 0.0])
            X = math.cos(phi) * H + math.sin(phi) * up
            Y = kap * np.cross(up, H)
            q, info = A.ik(side, tip, X, Y, A.seeds(side, tip, X, Y, n=3) + [b.q(side), mrarm.INIT[side]], clear=0.0, pos_tol=0.005, ang_tol=4.0, fixed_sign=True)
            print("  try fingers heading %+.0f deg: tip x %.3f y %+.3f, %.3f m above the floor (lift %.0f): %s" % (
                math.degrees(ang), tip[0], tip[1], zfl(tip[2]), b.lift_now, ("ok, wrist %+.2f %+.2f %+.2f" % tuple(np.asarray(q, float)[4:7])) if q is not None else info), flush=True)
            if q is None:
                continue
            qh, why = A.ik(side, tip + 0.08 * up, X, Y, [q], clear=0.0, pos_tol=0.006, ang_tol=4.0, fixed_sign=True)
            if qh is None:
                qh, why = A.ik(side, tip + 0.05 * up - 0.06 * H, X, Y, [q], clear=0.0, pos_tol=0.006, ang_tol=4.0, fixed_sign=True)
            if qh is None:
                print("    no pose 8 cm above it / 5 cm up and 6 cm back (%s)" % why, flush=True)
                if best is None:
                    best = (q, None, X, Y)
                continue
            best = (q, qh, X, Y)
            break
        if best is None:
            raise Fail(f"{side} hand cannot hold it upright over the opening ({info}) - opening too high: another lift (lift MM), hold the pen nearer its middle, or stand nearer")
        q, qh, X, Y = best
        print("  over the opening: joints %s%s" % (np.round(q, 2).tolist(), "" if qh is None else " | from above: %s" % np.round(qh, 2).tolist()), flush=True)
        if qh is not None:
            self.go_arm(side, qh, A, speed=0.6, via_up=np.array(mrarm.INIT[side]))
            b.move(T=1.2, **{side: q})
        else:
            print("  note: no way in from above - going straight to the pose over the opening", flush=True)
            self.go_arm(side, q, A, speed=0.5, via_up=np.array(mrarm.INIT[side]))
        self.st["into_wait"] = {"side": side, "q": np.asarray(q, float).tolist(), "cup": True}
        b.save()
        if not b.dry:
            time.sleep(0.4)
            tp = A.tip(side, b.q(side))
            print("  over the opening: tip x %.3f y %+.3f, %.3f m above the floor (asked x %.3f y %+.3f, %.3f m) | joint error max %.3f rad" % (
                tp[0], tp[1], zfl(float(tp[2])), tip[0], tip[1], zfl(tip[2]), float(np.abs(b.q(side) - q).max())), flush=True)
            try:
                import mrsee
                V = b.view(); img = mrsee.ticks(V.rectify()["rl"])
                self._mark_tips(V, img, target=np.r_[c, ztop], tag="into")
                b.peek("into", img)
            except Exception as e:  # noqa: BLE001
                print("  into picture failed:", e, flush=True)
            self._wrist_pic(side, "wrist_into", [np.r_[c, ztop]])
        if hold or test:
            return f"WAITING over the opening | hand {side} | pictures into / wrist_into | next: into {side} nudge DX DY DZ (mm), into {side} drop, into {side} back"
        down = 0.0                                          # 2026-11-26 night: the holder is light and not fixed - never fed downward (`down` is ignored)
        if down > 0.001:
            try:
                self._into_jog(side, "nudge", [0.0, 0.0, -min(60.0, down * 1000.0)])
            except Fail as e:                               # 2026-11-26 (operator): over the opening is enough - let go, no fiddling
                print("  not lowered further (%s) - letting go from here" % str(e)[:120], flush=True)
        self._into_jog(side, "drop", [])
        return f"pen let go {min(60.0, down * 1000):.0f} mm lower over the opening | hand {side} | look at the holder to confirm"

    def _into_pic(self, side, A):
        b = self.b
        if b.dry:
            return
        time.sleep(0.3)
        tp = A.tip(side, b.q(side))
        print("  now: tip x %.3f y %+.3f, %.3f m above the floor (by the joint readings)" % (tp[0], tp[1], float(tp[2]) + L.PELVIS_Z0 + b.lift_now / 1000.0), flush=True)
        try:
            import mrsee
            V = b.view(); img = mrsee.ticks(V.rectify()["rl"])
            self._mark_tips(V, img, tag="into")
            b.peek("into", img)
        except Exception as e:  # noqa: BLE001
            print("  into picture failed:", e, flush=True)
        self._wrist_pic(side, "wrist_into", [])

    def _into_jog(self, side, what, nums):
        """after `into HAND p hold`: the hand waits over the opening with the thing. Small straight steps, a picture after each
        (operator 2026-11-23: line up above first, then go down a little at a time; let go only when it is partly in).
          nudge DX DY DZ   mm in P: x toward the wall, y left, z up; the hand keeps its orientation
          drop             open the jaws, straight up 6 cm, straight back 8 cm, INIT
          back             the same way out without letting go"""
        b = self.b
        w = self.st.get("into_wait")
        if not w or w.get("side") != side:
            raise Fail(f"{side} hand is not waiting over an opening - into {side} p hold first")
        A = mrarm.Arms(b.cal, None, None, b.waist)
        # 2026-11-26: both tries at the pen holder stood over the opening and every nudge (15 mm sideways, 40 mm down) was
        # refused "blocked: torso" after 0 mm - the hold pose sits on the edge of the torso box, whose forearm spheres are
        # padded to 5 cm. These are 1 cm steps with a contact stop: 3 cm of that padding is given up here (operator
        # 2026-11-25: no limits of our own for one-handed work). NOT YET RUN ON THE ROBOT.
        A.torso_gap = -0.03
        q = np.array(w["q"], float)
        T = A.dex(side, q)
        X, Y = T[:3, 0], T[:3, 1]
        Xh = mrarm.unit(np.r_[X[:2], 0.0])

        def go(d, step=0.01, T1=0.6):
            nonlocal q
            p0 = A.tip(side, q)
            n = max(1, int(math.ceil(float(np.linalg.norm(d)) / step)))
            for j in range(1, n + 1):
                q2, why = A.ik(side, p0 + d * j / n, X, Y, [q], clear=0.0, pos_tol=0.004, ang_tol=8.0, fixed_sign=True)
                if q2 is None:
                    w["q"] = q.tolist(); b.save()
                    raise Fail("%s hand cannot go further that way: stopped after %.0f of %.0f mm (%s)" % (side, float(np.linalg.norm(d)) * (j - 1) / n * 1000, float(np.linalg.norm(d)) * 1000, why))
                if b.move(T=T1, contact=0.08, **{side: q2}) == "contact":      # it met something: stay there, say so
                    time.sleep(0.4)
                    q = np.asarray(b.q(side), float)
                    w["q"] = q.tolist(); b.save()
                    self._into_pic(side, A)
                    raise Fail("%s hand TOUCHED something after about %.0f of %.0f mm - stopped there, still holding; pictures into / wrist_into" % (side, float(np.linalg.norm(d)) * j / n * 1000, float(np.linalg.norm(d)) * 1000))
                q = np.asarray(q2, float)
            w["q"] = q.tolist(); b.save()

        if what == "wall":
            # 2026-11-27 (operator: "要先高一点确定贴到墙再往下"; the lidar wall is 2-3 cm off and the head picture cannot show
            # the gap): feel for the wall. 5 mm steps along the fingers' horizontal direction, each settled, the tracking
            # error compared with free air (as _feel_down does for the table). Stops AT the first step that is held back
            # (a light press of a few mm stays on) - no further, 20 mm too far wedged the hand on 2026-11-27.
            mx = (nums[0] if nums else 80.0) / 1000.0
            if not 0.005 <= mx <= 0.12:
                raise Fail("into HAND wall [MM]: at most 120 mm")
            b.note("对盒口：往墙小步送，贴上就停", "每步 5 mm，停稳后读手臂的力矩；手臂伸到头就由底盘接着走；最多 %.0f mm" % (mx * 1000))

            def tau():
                time.sleep(0.35)
                return np.mean([np.array(b.state()["tau_est"][side], float) for _ in range(4)], axis=0)
            t_prev = tau() if not b.dry else np.zeros(7)
            t_first = t_prev.copy()
            ds, dcs, felt, done, by_base = [], [0.0], False, 0.0, 0.0
            yaw0 = float(b.state()["odom"][2]) if not b.dry else 0.0
            p0 = A.tip(side, q)
            arm_j = 0
            for j in range(1, int(round(mx / 0.005)) + 1):
                q2 = None
                if not by_base:
                    q2, why = A.ik(side, p0 + Xh * 0.005 * (arm_j + 1), X, Y, [q], clear=0.0, pos_tol=0.004, ang_tol=8.0, fixed_sign=True)
                if q2 is not None:
                    arm_j += 1
                    b.move(T=0.5, **{side: q2})
                    q = np.asarray(q2, float)
                else:                                       # the arm is at the end of its reach: the base goes on, the arm keeps its pose
                    by_base += float(b.drive(0.005, v=0.03)) if not b.dry else 0.005
                done = 5.0 * j
                t = tau() if not b.dry else np.zeros(7)
                d, dc = float(np.linalg.norm(t - t_prev)), float(np.linalg.norm(t - t_first))
                med = float(np.median(ds)) if len(ds) >= 3 else None
                print("  %s hand %+.0f mm toward the wall (%s): torque step %.2f, since the start %.2f%s" % (
                    side, done, "base" if q2 is None else "arm", d, dc, "" if med is None else " (free steps so far: median %.2f)" % med), flush=True)
                # MEASURED 2026-11-27 (two presses): at the wall the torques do not jump, they CREEP up step after step
                # (since the start 4.5 -> 9.8 over 10 steps), and the base is pushed round (6-8 deg after 4-5 cm of pressing).
                dcs.append(dc)
                creep = len(dcs) >= 5 and dcs[-1] > dcs[-2] > dcs[-3] > dcs[-4] and dcs[-1] - dcs[-4] >= 2.0
                turned = abs(math.degrees(wrap(float(b.state()["odom"][2]) - yaw0, math.pi))) > 1.0 if not b.dry else False
                if creep or turned or (med is not None and d > max(3.0 * med, med + 1.5)):
                    felt = True
                    print("  contact: %s" % ("torques creeping up 3 steps running" if creep else "the base was pushed round" if turned else "torque jump"), flush=True)
                    break
                ds.append(d); t_prev = t
            w["q"] = q.tolist(); b.save()
            self._into_pic(side, A)
            if felt:
                return f"AT THE WALL after {done:.0f} mm ({by_base * 1000:.0f} mm of it by the base): the arm is pushed back | hand {side} | still holding | check the picture, then nudge 0 DY DZ, drop or back"
            tp = A.tip(side, q)
            gap_left = (float(w["wall_n"]) - float(tp[:2] @ np.asarray(w["nrm"], float))) * 1000.0
            raise Fail("%s hand went %.0f mm toward the wall (%.0f mm of it by the base) and the torques show NO CONTACT - NOT at the wall, still holding (the model has the fingertips %.0f mm off the wall; that number can be 2-3 cm optimistic). Push again as the skill says: `into %s wall 30` (or `into %s step 20` when the base is held); never go down before a contact" % (side, done, by_base * 1000, gap_left, side, side))
        if what == "step":
            # 2026-11-27 (operator: "为什么手往里就无解了，明明往里伸一点就行了"): with the lift at the top the arm is nearly
            # straight over the box and a nudge toward the wall has no solution after 2-3 cm. The BASE takes the hand to the
            # wall instead: the arm keeps its pose, the base creeps MM forward (- = back). `drive` would bring the arms home first.
            if len(nums) != 1 or abs(nums[0]) > 60.0:
                raise Fail("into HAND step MM (base forward by MM with the hand held over the opening, at most 60)")
            b.note("对盒口：底盘小步往墙走", "手举着不动，底盘往前 %+.0f mm；走完拍图" % nums[0])
            r = b.drive(nums[0] / 1000.0, v=0.03)
            b.gaze(A.tip(side, b.q(side)))
            self._into_pic(side, A)
            return f"WAITING over the opening | hand {side} | base moved {r * 1000:+.0f} mm (asked {nums[0]:+.0f}) | pictures into / wrist_into | next: step, nudge, drop or back"
        if what == "nudge":
            if len(nums) != 3:
                raise Fail("into HAND nudge DX DY DZ (mm)")
            d = np.array(nums, float) / 1000.0
            if float(np.linalg.norm(d)) > 0.06:
                raise Fail("one nudge is at most 60 mm")
            if w.get("cup") and d[2] < -0.0005:
                raise Fail("the pen holder is light and not fixed: no step downward over it (it was pressed over on 2026-11-26) - nudge DX DY 0 only, then into %s drop" % side)
            b.note("对盒口：小步挪手", "往墙 %+.0f mm，往左 %+.0f mm，往上 %+.0f mm；挪完拍图" % (nums[0], nums[1], nums[2]))
            go(d)
            self._into_pic(side, A)
            return f"WAITING over the opening | hand {side} | moved {nums[0]:+.0f} {nums[1]:+.0f} {nums[2]:+.0f} mm | pictures into / wrist_into | next: nudge, drop or back"
        hd = self.st["hold"].get(side)
        if what == "drop" and w.get("cup"):
            # 2026-11-26 evening (third-person video, 19:03:42): after letting go over the pen holder the wrist turned within
            # 0.1 s with the pen still between the fingers and threw the holder off the table. The old way out was arm steps
            # by IK (6 cm up, 8 cm back) and, when one failed, straight to INIT from the opening. Operator: "竖直放到差不多
            # 直接张开夹爪把手从上面拿走". So: jaws fully open, wait, then the BODY LIFT carries the whole arm straight up
            # (no joint of the arm moves) until the fingers are clear of the pen, and only then INIT. NOT YET RUN ON THE ROBOT.
            b.note("松手", "夹爪全开，手臂不动，升降把手直着往上带走，离开笔之后再收手")
            b.set_grip(side, L.reading_for(side, 66.0), T=1.0, wait=0.8)
            self.st["hold"][side] = None
            b.save()
            self._into_pic(side, A)
            z0 = b.lift_now
            z1 = b.lift_to(min(820.0, z0 + 150.0))
            rose = float(z1 - z0)
            print("  jaws read %.0f mm | body lift %.0f -> %.0f (hand straight up %.0f mm)" % (L.open_mm(side, b.grip(side)), z0, z1, rose), flush=True)
            if not b.dry and rose < 100.0:                  # lift near its top: the hand is not clear of the pen - do not swing the wrist here
                raise Fail("%s hand let go but rose only %.0f mm (lift at %.0f): the fingers may still be around the pen - hand left where it is, jaws open; look at the picture" % (side, rose, z1))
            self.st.pop("into_wait", None)
            self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.5)
            b.set_grip(side, 0.5, T=0.8)
            return f"let go over the opening, hand lifted straight up {rose:.0f} mm | hand {side} | look at the holder to confirm"
        if what == "drop":
            b.note("松手", "张爪全开，手直着往上抬够再后退")
            b.set_grip(side, L.reading_for(side, min(66.0, float((hd or {}).get("width_mm") or 50.0) + 16.0)), T=0.8, wait=0.6)
            self.st["hold"][side] = None
            b.save()
            self._into_pic(side, A)
            # 2026-12-04: the jaws are OPEN by now. A TOUCHED on the way out therefore means the EMPTY hand is
            # caught at the opening - not that the thing is still held. The old generic line said "still holding",
            # the pen agent lifted an empty hand 40 mm and drove the right elbow past its soft limit (25 = 32).
            try:
                go(np.array([0.0, 0.0, 0.10]), T1=0.45)
            except Fail as e:
                if "TOUCHED" not in str(e):
                    raise
                print("  jaws are OPEN - already let go; the empty hand is caught at the opening: backing out, not lifting", flush=True)
                try:
                    go(-0.08 * Xh, step=0.02, T1=0.45)
                except Fail as e2:
                    if "TOUCHED" in str(e2):
                        self.st.pop("into_wait", None)
                        raise Fail(f"{side} hand let go (jaws OPEN) but is caught at the opening - it could go neither up nor back. Do NOT lift again: `down` (it retreats first) or tell the operator, and look at the pictures")
                    print("  way out cut short:", e2, flush=True)
                self.st.pop("into_wait", None)
                self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.6)
                b.set_grip(side, 0.5, T=0.8)
                return f"let go over the opening (already released - the empty hand was caught: backed out instead of lifting) | hand {side} | look at the box to confirm"
            try:
                go(-0.08 * Xh, step=0.02, T1=0.45)
            except Fail as e:
                if "TOUCHED" in str(e):
                    self.st.pop("into_wait", None)
                    raise Fail(f"{side} hand let go (jaws OPEN) but was caught going back - do NOT lift; `down` (it retreats first) or tell the operator")
                print("  way out cut short:", e, flush=True)
            self.st.pop("into_wait", None)
            self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.6)
            b.set_grip(side, 0.5, T=0.8)
            return f"let go over the opening | hand {side} | look at the box to confirm"
        try:
            go(np.array([0.0, 0.0, 0.10]), T1=0.45)
            go(-0.08 * Xh, step=0.02, T1=0.45)
        except Fail as e:                                   # as far up / back as the arm goes, then INIT (2026-11-24: "blocked: torso" left the hand over the cup)
            if "TOUCHED" in str(e):
                raise
            print("  way out cut short:", e, flush=True)
        self.st.pop("into_wait", None)
        self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.6)
        return f"came back out, still holding | hand {side}"

    def _into_wall(self, side, hd, hang, flip, test, opt):
        """a held long thing into a box on a wall (opening up) at the last point. The wall is measured by the lidar and the
        fingertips never come nearer to it than `gap`. The hand reaches its height 8 cm back from the release place, goes
        straight in, straight down, lets go, straight up and straight back out: no move along the wall or the box
        (2026-11-23: the first test reach had its target in the wall and scraped down the wall and the box)."""
        b = self.b
        pt = self.st.get("point")
        if not pt:
            raise Fail("point at the holder's opening first: view, point U V H_MM")
        ls0 = 1.0 if hd.get("long_sign", 0.0) >= 0 else -1.0
        hang = hd["size"][0] / 2 + (1.0 if flip else -1.0) * ls0 * abs(hd.get("long", 0.0))   # below the fingers; hand the right way up = gripper z up
        zf = float(pt["z_floor"]) + opt["dz"] / 1000.0
        # the fingertips end up `hang` above the opening: bring that height to about 15 cm above the pelvis
        want = float(np.clip((zf + hang + 0.025 - 0.15 - L.PELVIS_Z0) * 1000.0, 20.0, 820.0))
        if abs(b.lift_now - want) > 15:
            self.arms_carry(); b.lift_to(want)
        c = self.W2P(pt["w"]) + np.array([0.0, opt["dy"] / 1000.0])
        ztop = zf - (L.PELVIS_Z0 + b.lift_now / 1000.0)
        A = mrarm.Arms(b.cal, None, None, b.waist)
        b.note("把遥控器放回墙上的盒子", "先量墙面，手在离墙 8 cm 处到高度，直着进、直着下送、松手、原路退出；盒口离地 %.2f m" % zf)
        wa, wk, rms, n = self._wall_ahead(float(c[1]), zf)
        if wa > 0.495:
            print("  NOTE: the waist axis is %.3f m off the wall - only 0.47-0.49 has worked: drive -%.0f mm closer first (skill step 3), then `wall -0.29 1.47` again" % (
                wa, max(10.0, (wa - 0.48) * 1000.0)), flush=True)
        ang = math.atan2(-wk, 1.0)                           # into the wall, square to it
        X = np.array([math.cos(ang), math.sin(ang), 0.0])
        gap = opt["gap"] / 1000.0
        rel = np.array([wa, c[1]]) - gap * X[:2]            # the fingertips at the release, seen from above
        print("  wall by the lidar: %.3f m ahead of the waist axis at y %+.3f, turned %+.1f deg (rms %.0f mm, %d points) | the point was at x %.3f = %.0f mm in front of the wall" % (
            wa, c[1], math.degrees(ang), rms * 1000, n, c[0], (wa - c[0]) * 1000), flush=True)
        b.gaze(np.r_[c, ztop])
        # the hand the right way up: gripper z axis up, the wrist camera on top, away from the box
        ls = 1.0 if hd.get("long_sign", 0.0) >= 0 else -1.0
        # tilt DEG: the fingers point up at the wall by this much, so the lower end of the hanging thing leads toward the wall
        # and the gripper stays further off it. `gap` is then the distance of that lower end (its wall side) from the wall.
        # MEASURED 2026-11-23 (operator photos): a remote picked from above with the fingers leaning 29 deg hangs TILTED OUTWARD
        # (top at the wall, lower end away from it) when the fingers are level, and cannot go in. With the fingers tilted up
        # by the lean of the grasp it hangs plumb, flat against the wall. So the tilt defaults to that lean, and `gap` is the
        # distance of the fingertips (= the back of the remote) from the wall: a few mm - the box is only ~3 cm deep.
        # 2026-11-27 (operator): the angle cannot be guaranteed - rather too much: then the LOWER end meets the wall first,
        # which still goes in; the upper end first (lean 43 -> tilt 43, twice) leaves the lower end outside the box.
        tl = math.radians(opt["tilt"] if opt.get("tilt") is not None else min(62.0, float(hd.get("lean_deg", 0.0)) + 15.0))
        print("  fingers tilted up %.0f deg so that the thing hangs plumb" % math.degrees(tl), flush=True)
        up = np.array([0.0, 0.0, 1.0])
        Xf = math.cos(tl) * X + math.sin(tl) * up
        Z = (-1.0 if flip else 1.0) * (-math.sin(tl) * X + math.cos(tl) * up)
        Y = np.cross(Z, Xf)
        ztp = ztop + 0.040 + hang                           # its lower end 40 mm above the opening (25 until 2026-11-27: operator "至少高出 3-4 cm"; lower, it catches on the box when moved sideways)
        zlo = max(ztop + 0.045, ztp - min(0.07, hang - 0.02))
        BACK = 0.12                                         # reach the height 12 cm back from the release place (8 was too near for the swing check when standing close)
        zfl = lambda z: z + L.PELVIS_Z0 + b.lift_now / 1000.0    # noqa: E731
        print("  plan: fingertips %.0f mm off the wall at x %.3f y %+.3f | in at %.3f m above the floor, down to %.3f m | hangs %.0f mm below the fingers | hand %s%s" % (
            gap * 1000, rel[0], rel[1], zfl(ztp), zfl(zlo), hang * 1000, side, " flipped" if flip else ""), flush=True)
        q1, info = A.ik(side, np.r_[rel, ztp], Xf, Y, A.seeds(side, np.r_[rel, ztp], Xf, Y, n=3) + [b.q(side), mrarm.INIT[side]], clear=0.0, pos_tol=0.006, ang_tol=8.0, fixed_sign=True)
        if q1 is None:
            raise Fail(f"{side} hand cannot hold it upright over the opening ({info}) - stand nearer, hold the thing nearer its middle, or try flip / the other hand")

        def line(p0, p1, q0):
            qs, q = [], q0
            nst = max(1, int(round(float(np.linalg.norm(p1 - p0)) / 0.02)))
            for j in range(1, nst + 1):
                p = p0 + (p1 - p0) * j / nst
                q, why = A.ik(side, p, Xf, Y, [q], clear=0.0, pos_tol=0.006, ang_tol=8.0, fixed_sign=True)
                if q is None:
                    raise Fail("%s hand cannot follow the straight line at x %.3f y %+.3f, %.3f m above the floor (%s)" % (side, p[0], p[1], zfl(p[2]), why))
                qs.append(q)
            return qs

        p_in, p_lo = np.r_[rel, ztp], np.r_[rel, zlo]
        p_bk = np.r_[rel - BACK * X[:2], ztp]
        out = line(p_in, p_bk, q1)                          # computed from the release place outward ...
        q_bk = out[-1]
        go_in = out[-2::-1] + [q1]                          # ... and driven the other way
        go_dn = line(p_in, p_lo, q1)
        go_up = go_dn[-2::-1] + [q1]
        # the swing from where the arm is to the backed-off pose must itself stay off the wall
        nrm, far = X[:2], -1e9
        q0 = np.asarray(b.q(side), float)
        for s in np.linspace(0.0, 1.0, 25):
            qq = q0 + (np.array(q_bk) - q0) * s
            S = np.asarray(A.spheres(side, qq), float)
            far = max(far, float(np.max(S[:, :2] @ nrm + S[:, 3])), float(A.tip(side, qq)[:2] @ nrm))
        wall_n = float(np.array([wa, c[1]]) @ nrm)
        print("  the swing to the backed-off pose comes within %.0f mm of the wall" % ((wall_n - far) * 1000), flush=True)
        S0 = np.asarray(A.spheres(side, q0), float)
        near0 = wall_n - max(float(np.max(S0[:, :2] @ nrm + S0[:, 3])), float(A.tip(side, q0)[:2] @ nrm))    # where the arm is now
        if wall_n - far < min(0.04, near0 - 0.003):        # the swing must not come nearer than 40 mm, or than the arm already is
            raise Fail("the arm would swing within %.0f mm of the wall on the way to the backed-off pose - stand further back or start from INIT" % ((wall_n - far) * 1000))
        self.go_arm(side, q_bk, A, speed=0.6, via_up=np.array(mrarm.INIT[side]))
        for q in go_in:
            b.move(T=0.45, **{side: q})
        if opt.get("look") and not b.dry:                  # look: stop over the opening (nothing lowered, nothing let go), pictures, straight back out
            time.sleep(0.4)
            tp = A.tip(side, b.q(side))
            print("  over the opening: tip x %.3f y %+.3f, %.3f m above the floor = %.0f mm off the wall (model) | thing hangs %.0f mm" % (tp[0], tp[1], zfl(float(tp[2])), (wall_n - float(tp[:2] @ nrm)) * 1000, hang * 1000), flush=True)
            try:
                import mrsee
                V = b.view(); img = mrsee.ticks(V.rectify()["rl"])
                self._mark_tips(V, img, target=np.r_[c, ztop], tag="into")
                b.peek("into", img)
            except Exception as e:  # noqa: BLE001
                print("  into picture failed:", e, flush=True)
            self._wrist_pic(side, "wrist_into", [np.r_[c, ztop]])
        if opt.get("hold"):                                 # hold: wait over the opening with the thing; then `into HAND nudge DX DY DZ`, `drop`, `back`
            self.st["into_wait"] = {"side": side, "q": np.asarray(q1, float).tolist(), "wall_n": wall_n, "nrm": [float(v) for v in nrm], "odom": list(b.state()["odom"][:3])}
            if not self.st["hold"].get("left" if side == "right" else "right") and not b.dry:
                o_ = "left" if side == "right" else "right"   # operator 2026-11-27: only the working hand is up; the other one hangs
                rest = (b.state().get("rest") or {}).get(o_) or REST[o_]
                b.move(T=3.0, tol=0.15, **{o_: rest})
            b.save()
            return f"WAITING over the opening | hand {side} | pictures into / wrist_into | next: into {side} nudge DX DY DZ (mm), into {side} drop, into {side} back"
        if opt.get("look"):
            for q in out:
                b.move(T=0.45, **{side: q})
            self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.6)
            return f"looked over the opening, still holding | hand {side} | pictures into / wrist_into"
        for q in go_dn:
            b.move(T=0.45, **{side: q})
        if not b.dry:
            time.sleep(0.3)
            tp = A.tip(side, b.q(side))
            print("  at the release: tip x %.3f y %+.3f, %.3f m above the floor (asked x %.3f y %+.3f, %.3f m) = %.0f mm off the wall | lift %.0f | joint error max %.3f rad" % (
                tp[0], tp[1], zfl(float(tp[2])), p_lo[0], p_lo[1], zfl(p_lo[2]), (wall_n - float(tp[:2] @ nrm)) * 1000, b.lift_now, float(np.abs(b.q(side) - go_dn[-1]).max())), flush=True)
            try:
                import mrsee
                V = b.view(); img = mrsee.ticks(V.rectify()["rl"])
                self._mark_tips(V, img, target=np.r_[c, ztop], tag="into")
                b.peek("into", img)
            except Exception as e:  # noqa: BLE001
                print("  into picture failed:", e, flush=True)
            self._wrist_pic(side, "wrist_into", [np.r_[c, ztop]])
        if not test:
            b.set_grip(side, L.reading_for(side, min(66.0, float(hd.get("width_mm") or 50.0) + 14.0)), T=0.8, wait=0.5)
            self.st["hold"][side] = None
            b.save()
        for q in go_up:
            b.move(T=0.45, **{side: q})
        for q in out:
            b.move(T=0.45, **{side: q})
        self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.8)
        if test:
            return f"test reach over the opening OK | hand {side} | {gap * 1000:.0f} mm off the wall | lowered {(ztp - zlo) * 1000:.0f} mm | pictures into / wrist_into"
        b.set_grip(side, 0.5, T=0.8)
        return f"{hd.get('what')} released into the holder at the point | hand {side} | {gap * 1000:.0f} mm off the wall"

    # ---- straighten without lifting
    def align(self, i, deg=None):
        b = self.b
        b.need_rec()
        o = self.obj(i)
        if not self.st.get("docked"):
            print("  dock:", self.dock(), flush=True)
            o = self.obj(i)
        self.arms_home()
        self.to_work_lift()
        tz = b.table_z()
        d, yerr = self.facing()[:2]
        edge_dir = math.pi / 2 + yerr
        rel = wrap(o["yaw"] - edge_dir, math.pi)
        tgt = math.radians(float(deg)) if deg is not None else (0.0 if abs(rel) < math.pi / 4 else math.copysign(math.pi / 2, rel))
        dth = wrap(tgt - rel, math.pi)
        name = NAME_CN.get(o["guess"], "物体")
        if abs(dth) < math.radians(2.5):
            return f"object {i} is already straight (off by {math.degrees(dth):+.1f} deg)"
        self.ang_tol = 11.0                                 # a push or a press does not need the fingers exactly vertical
        c = np.array(o["xy"], float); u = np.array([math.cos(o["yaw"]), math.sin(o["yaw"])]); n = np.array([-u[1], u[0]])
        Lg, Wd, h = o["size"][0], o["size"][1], o["h"]
        b.gaze(np.r_[c, tz])
        if h < 0.03:
            # flat: two fingertips press on it and the hand turns about the vertical
            b.note(f"摆正 {i} 号（{name}）", "两个指尖按住，手腕绕竖直轴转 %+.0f°" % math.degrees(dth))
            cands = sorted([c + u * s for s in (0.0, 0.25 * Lg, -0.25 * Lg)] + [c + n * s for s in (0.25 * Wd, -0.25 * Wd)], key=lambda p: np.linalg.norm(p))
            got = None
            for p in cands:
                for y0 in (o["yaw"], o["yaw"] + math.pi / 2):
                    try:
                        side, q, tilt, yaw, w = self.reach(p, tz + 0.0, [y0], None, clear=-0.03)
                        self._top_at(mrarm.Arms(b.cal, tz, self._edge(), w), side, p, tz, y0 + dth, -0.03, seeds=[q])
                        got = (side, p, y0, w); break
                    except Fail as e:
                        why = str(e)
                if got:
                    break
            if not got:
                raise Fail(f"cannot press and turn object {i} ({why})")
            side, p, y0, w = got
            self.turn_waist(w)
            A = self.arms()
            q, tilt = self._top_at(A, side, p, tz - 0.004, y0, -0.04)
            qp, _ = self._top_at(A, side, p, tz + 0.07, y0, 0.0, seeds=[q])
            b.set_grip(side, L.reading_for(side, min(60.0, 1000 * min(Lg, Wd) * 0.8)), T=0.5)
            self.go_arm(side, qp, A, speed=0.75)
            r = b.move(T=1.2, contact=0.045, **{side: q})
            zc = float(A.tip(side, b.q(side))[2]) - 0.002
            # turn about the point between the fingertips; the object centre swings with it
            steps = max(1, int(math.ceil(abs(dth) / math.radians(9))))
            qk = b.q(side)
            for k in range(1, steps + 1):
                qk, _ = self._top_at(A, side, p, zc, y0 + dth * k / steps, -0.05, seeds=[qk])
                b.move(T=0.45, tol=0.08, **{side: qk})
            qu, _ = self._top_at(A, side, p, zc + 0.07, y0 + dth, 0.0, seeds=[qk])
            b.move(T=0.8, **{side: qu})
            how = f"turned {math.degrees(dth):+.0f} deg under two fingertips (touched {r == 'contact'})"
        else:
            # a box: push one end round the other with a closed fingertip
            b.note(f"摆正 {i} 号（{name}）", "合拢的指尖推一端，绕另一端转 %+.0f°" % math.degrees(dth))
            sg = 1.0 if dth > 0 else -1.0
            zt = tz + min(h * 0.5, 0.035)
            got = None
            for e in (1.0, -1.0):                           # which end to push: try the one nearer the robot first
                ends = sorted((1.0, -1.0), key=lambda s: np.linalg.norm(c + s * 0.4 * Lg * u))
                s = ends[0] if e > 0 else ends[1]
                piv = c - s * 0.4 * Lg * u; E = c + s * 0.4 * Lg * u
                side_n = sg * s * n                          # the end moves along +side_n when turning by dth
                p0 = E - side_n * (Wd / 2 + 0.045)
                E1 = piv + R2(dth * 1.06) @ (E - piv)
                p1 = E1 - (R2(dth) @ side_n) * (Wd / 2 + 0.008)
                try:
                    yawc = math.atan2(side_n[1], side_n[0])
                    side, q0, tilt, yaw, w = self.reach(p0, zt, [yawc], None, clear=-0.01)
                    A2 = mrarm.Arms(b.cal, tz, self._edge(), w)
                    q1, _ = self._top_at(A2, side, p1, zt, yawc + dth, -0.01, seeds=[q0])
                    got = (side, p0, p1, yawc, w); break
                except Fail as er:
                    why = str(er)
            if not got:
                raise Fail(f"cannot push object {i} straight ({why})")
            side, p0, p1, yawc, w = got
            self.turn_waist(w)
            A = self.arms()
            q0, _ = self._top_at(A, side, p0, zt, yawc, -0.01)
            qp, _ = self._top_at(A, side, p0, zt + 0.10, yawc, 0.0, seeds=[q0])
            b.set_grip(side, 0.5, T=0.3)
            self.go_arm(side, qp, A, speed=0.75)
            b.move(T=1.0, **{side: q0})
            steps = max(2, int(math.ceil(np.linalg.norm(p1 - p0) / 0.03)))
            qk = q0
            for k in range(1, steps + 1):
                f = k / steps
                qk, _ = self._top_at(A, side, p0 + (p1 - p0) * f, zt, yawc + dth * f, -0.01, seeds=[qk])
                b.move(T=0.5, tol=0.08, **{side: qk})
            qu, _ = self._top_at(A, side, p1, zt + 0.10, yawc + dth, 0.0, seeds=[qk])
            b.move(T=0.8, **{side: qu})
            how = f"pushed one end {np.linalg.norm(p1 - p0) * 100:.0f} cm for {math.degrees(dth):+.0f} deg"
        self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.8)
        b.set_grip(side, 0.5, T=0.4)
        self.turn_waist(0.0)
        for ob in (self.st.get("scan") or {}).get("objects", []):
            if str(ob["id"]) == str(i):
                ob["yaw_w"] = float(ob["yaw_w"] + dth)
        return f"object {i} {how} | hand {side} | scan to check"

    # ---- a spread pile of brochures pushed into one stack by both open hands (operator 2026-11-24)
    def _g_edge(self):
        try:
            return float(self.facing()[0])
        except Fail:
            if not self.b.dry:
                raise
            d = L.BASE_FRONT_P + float(self.st["site"]["gap"])
            print("  dry: no table edge in the last scan - taking the docked distance %.3f m" % d, flush=True)
            return d

    def _g_line(self, A, side, p0, p1, q0, dn, Y, clear, step=0.02):
        """joint poses along the straight fingertip line p0 -> p1 (one every `step`), the hand's attitude kept"""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        qs, q = [], np.asarray(q0, float)
        n = max(1, int(round(float(np.linalg.norm(p1 - p0)) / step)))
        for j in range(1, n + 1):
            p = p0 + (p1 - p0) * j / n
            qn, why = A.ik(side, p, dn, Y, [q], clear=clear, pos_tol=0.005, ang_tol=6.0, fixed_sign=True)
            if qn is None:
                raise Fail("%s hand cannot follow the straight line at x %.3f y %+.3f, %.0f mm above the table (%s)" % (side, p[0], p[1], (p[2] - A.table_z) * 1000, why))
            if float(np.abs(qn - q).max()) > 0.5:
                raise Fail("%s hand: the straight line at x %.3f y %+.3f needs a jump of %.2f rad in one joint" % (side, p[0], p[1], float(np.abs(qn - q).max())))
            qs.append(qn); q = qn
        return qs

    def _g_show(self, tag, side, q, ref):
        q = np.asarray(q, float)
        print("  %-8s %-5s %s | largest step from the pose before %.2f rad" % (tag, side, np.round(q, 2).tolist(), float(np.abs(q - np.asarray(ref, float)).max())), flush=True)

    def _g_pic(self, pt):
        b = self.b
        if b.dry:
            return
        try:
            import mrsee
            b.gaze(pt); time.sleep(0.3)
            b.peek("gather", mrsee.ticks(b.view().rectify()["rl"]))
        except Exception as e:  # noqa: BLE001
            print("  gather picture failed:", e, flush=True)

    def _g_open(self, side):
        """jaws fully open, and looked at: MEASURED 2026-11-24 twice - the first jaw command after the arms came up from
        hanging left the left jaws at 26-28 mm (the same command alone opens them to 66 mm every time)"""
        b = self.b
        if b.dry:
            return
        for k in range(3):
            b.set_grip(side, L.reading_for(side, 66.0), T=0.6 + 0.6 * k, wait=0.2)
            mm = L.open_mm(side, b.grip(side))
            if mm > 58.0:
                return
            print("  %s jaws opened to %.0f mm only - again" % (side, mm), flush=True)
        b.to_init()
        raise Fail("%s jaws do not open (%.0f mm after three commands) - nothing pushed" % (side, mm))

    def gather(self, *a):
        b = self.b
        b.need_rec()
        a = [str(v) for v in a]
        usage = "gather pp | gather LEFT_Y RIGHT_Y X  [one left|right] [width MM] [out MM] [z MM] [con RAD] [tilt DEG] [test]  |  gather near ..."
        if a and a[0] == "near2":
            return self._gather_near2(a[1:])
        if a and a[0] == "near":
            return self._gather_near(a[1:])
        opt = {"width": 235.0, "out": 40.0, "z": -4.0, "con": 0.06, "tilt": None, "lift": None, "rl": 0.0, "rr": 0.0, "xl": 0.0, "xr": 0.0, "zl": 0.0, "zr": 0.0,
               "top": 14.0,                                 # top MM: after the push each hand may be sent up to this much further to really arrive (0 = off)
               "rel": 10.0}                                 # rel MM: after the push each hand lets go sideways by this much before it lifts (0 = lift from where it pressed, as until 2026-12-02)
        one, test, pp, nums, i = None, False, False, [], 0
        while i < len(a):
            k = a[i]
            if k in opt and i + 1 < len(a):
                opt[k] = float(a[i + 1]); i += 2
            elif k == "one" and i + 1 < len(a) and a[i + 1] in ("left", "right"):
                one = a[i + 1]; i += 2
            elif k in ("test", "pp"):
                test, pp = test or k == "test", pp or k == "pp"; i += 1
            else:
                try:
                    nums.append(float(k))
                except ValueError:
                    raise Fail(usage)
                i += 1
        if pp:
            pts = self.st.get("points") or []
            if len(pts) < 2:
                raise Fail("gather pp needs two points: the pile's left outer edge and its right outer edge (view, point U V 0, point U V 0)")
            W = [list(pts[-2]["w"]), list(pts[-1]["w"])]
        elif len(nums) == 3:
            W = [self.P2W([nums[2], nums[0]]).tolist(), self.P2W([nums[2], nums[1]]).tolist()]
        else:
            raise Fail(usage)
        if not self.st.get("docked"):
            try:
                print("  dock:", self.dock(), flush=True)
            except Fail as e:
                if not b.dry:
                    raise
                print("  dry: not docked (%s)" % e, flush=True)
        self.arms_home()
        if opt["lift"] is not None:                        # a higher body gives the fingers-down hands room above the table (2026-11-24: at lift 530 no posture 9 cm above a place 0.43 m ahead)
            if abs(b.lift_now - opt["lift"]) > 8:
                self.arms_carry(); b.lift_to(float(np.clip(opt["lift"], 0.0, 800.0)))
        else:
            self.to_work_lift()
        tz, d = b.table_z(), self._g_edge()
        A = mrarm.Arms(b.cal, tz, d, b.waist)
        P = [self.W2P(w) for w in W]
        yl, yr = max(P[0][1], P[1][1]), min(P[0][1], P[1][1])
        x = float(P[0][0] + P[1][0]) / 2
        XH = {"left": x + opt["xl"] / 1000.0, "right": x + opt["xr"] / 1000.0}       # xl / xr MM: that hand further ahead (operator 2026-11-24: the two hands were not on one line)
        Wd, out, c = opt["width"] / 1000.0, opt["out"] / 1000.0, (yl + yr) / 2
        y0 = {"left": yl + out, "right": yr - out}
        if one == "left":
            y1 = {"left": y0["right"] + Wd, "right": y0["right"]}
        elif one == "right":
            y1 = {"left": y0["left"], "right": y0["left"] - Wd}
        else:
            y1 = {"left": c + Wd / 2, "right": c - Wd / 2}
        if y0["left"] - y0["right"] < Wd + 0.01:
            raise Fail("the two outer edges are %.0f mm apart: with the hands %.0f mm outside there is nothing to push to %.0f mm" % ((yl - yr) * 1000, out * 1000, Wd * 1000))
        print("  pile: outer edges y %+.3f / %+.3f (%.0f mm wide), middle y %+.3f | hands land at x %.3f = %.0f mm in from the table edge (%.3f)" % (
            yl, yr, (yl - yr) * 1000, c, x, (x - d) * 1000, d), flush=True)
        print("  hands: left y %+.3f -> %+.3f, right y %+.3f -> %+.3f | fingertip centres end %.0f mm apart | %s" % (
            y0["left"], y1["left"], y0["right"], y1["right"], Wd * 1000, "only the %s hand pushes" % one if one else "both push"), flush=True)
        CL = -0.045                                          # the fingertips touch the table and are sent on 25 mm below it to feel it
        SG = {"left": 1.0, "right": -1.0}

        def plan(t, cam):
            R = {}
            for s in ("left", "right"):
                rz = math.sin(math.radians(opt["rl" if s == "left" else "rr"]))         # rl / rr DEG: that hand pitched so that its FAR fingertip is lower (MEASURED 2026-11-24: the right hand far fingertip rode over the brochures, the model said level)
                dn = mrarm.unit(np.array([-math.cos(t) * rz, -SG[s] * math.sin(t), -math.cos(t)]))       # fingers down, tips leaning toward the pile: the tip's inner edge is the lowest point
                cd = np.array([1.0, 0.0, 0.0])                                # the two fingertips in a line along the pile's side edge
                p0 = np.array([XH[s], y0[s], tz])
                q0, why = A.ik(s, p0, dn, cd, [np.array(mrarm.INIT[s], float)] + A.seeds(s, p0, dn, cd, n=4), clear=CL, pos_tol=0.004, ang_tol=5.0,
                               zdir=np.array([0.0, -SG[s] * cam, 0.0]))
                if q0 is None:
                    raise Fail("%s hand cannot stand on the table at x %.2f y %+.2f with the fingers down and the jaws along the pile's edge (%s)" % (s, x, y0[s], why))
                sg_ = 1.0 if A.dex(s, q0)[0, 1] >= 0 else -1.0
                Y = mrarm.unit(np.array([sg_, 0.0, -sg_ * rz]))
                R[s] = {"dn": dn, "Y": Y, "q0": q0,
                        "up": self._g_line(A, s, p0, p0 + np.array([0, 0, PRE_UP]), q0, dn, Y, CL),
                        "low": self._g_line(A, s, p0, p0 - np.array([0, 0, 0.025]), q0, dn, Y, CL),
                        "push": self._g_line(A, s, p0, np.array([XH[s], y1[s], tz]), q0, dn, Y, CL) if abs(y1[s] - y0[s]) > 0.004 else []}
                # the straight lift at the END of the push must exist too (2026-11-24 round 2: it did not, found only after the push)
                pe = np.array([XH[s], y1[s], tz + 0.008])
                self._g_line(A, s, pe, pe + np.array([0, 0, PRE_UP + 0.004]), (R[s]["push"] or [q0])[-1], dn, Y, CL, step=0.03)
            return R

        # of the finger leans that have a posture, the one with the two fingertips most LEVEL: the wrist roll joint sits on its
        # limit here and the attitude is only met within the IK tolerance. MEASURED 2026-11-24 (round 3, operator): one fingertip
        # rode over the top of a brochure and the other alone pushed it round. 6 deg off level = 7 mm between the two fingertips.
        def level(Rp):
            return max(abs(float(A.dex(s, q)[2, 1] - Rp[s]["Y"][2])) * 66.0 for s in Rp for q in Rp[s]["up"] + Rp[s]["push"])

        R, why, best = None, "", None
        for cam in (1.0, -1.0):                             # the wrist camera on the pile's side and up (hand the right way up); else outside
            for t in ([math.radians(opt["tilt"])] if opt["tilt"] is not None else [0.25, 0.15, 0.35, 0.05, 0.45]):
                try:
                    Rp = plan(t, cam)
                    lv = level(Rp)
                    print("  lean %.0f deg: the two fingertips of a hand differ by up to %.1f mm in height" % (math.degrees(t), lv), flush=True)
                    if best is None or lv < best[0]:
                        best = (lv, t, cam, Rp)
                    if lv < 1.2:
                        break
                except Fail as e:
                    why = str(e)
            if best:
                break
        if not best:
            raise Fail(why)
        lv, t, cam, R = best
        if lv > 2.5:
            raise Fail("no posture with the two fingertips level (best %.1f mm apart in height at %.0f deg lean) - one would ride over the brochures" % (lv, math.degrees(t)))
        print("  plan: fingers lean %.0f deg toward the pile | wrist camera %s" % (math.degrees(t), "on the pile's side, up" if cam > 0 else "ON THE OUTSIDE (the other way has no posture)"), flush=True)
        gap = 9.0
        for s in ("left", "right"):
            r, o = R[s], ("right" if s == "left" else "left")
            self._g_show("above", s, r["up"][-1], mrarm.INIT[s])
            self._g_show("table", s, r["q0"], r["up"][-1])
            if r["push"]:
                self._g_show("pushed", s, r["push"][-1], r["q0"])
            ok, wy = A.path(s, mrarm.INIT[s], r["up"][-1], clear=0.0, other=A.spheres(o, mrarm.INIT[o]))
            print("  %s arm from INIT to above its place: joint path %s" % (s, "free" if ok else "TIGHT (%s)" % wy), flush=True)
        seqs = {s: [R[s]["q0"]] + R[s]["push"] for s in R}
        for j in range(max(len(v) for v in seqs.values())):
            Sl, Sr = (A.spheres(s, seqs[s][min(j, len(seqs[s]) - 1)]) for s in ("left", "right"))
            gap = min(gap, float((np.linalg.norm(Sl[:, None, :3] - Sr[None, :, :3], axis=2) - Sl[:, None, 3] - Sr[None, :, 3]).min()))
        print("  the two hands come within %.0f mm of each other (model spheres)" % (gap * 1000), flush=True)
        if gap < 0.0:
            raise Fail("the two hands would touch each other at %.0f mm apart - a larger width" % (Wd * 1000))
        # the way from INIT to above the landing place and back goes HIGH: straight up 12 cm at INIT, turned fingers-down up
        # there, then straight down to 9 cm. MEASURED 2026-11-24 (round 1, operator): one joint move from INIT to the pose 9 cm
        # above swept the right fingertips low across the pile and dragged the top brochure away.
        INITQ = {s: np.array(mrarm.INIT[s], float) for s in R}

        def lowest(s, qa, qb):
            lo = 9.0
            for f in np.linspace(0.0, 1.0, 25):
                q = np.asarray(qa, float) + (np.asarray(qb, float) - np.asarray(qa, float)) * f
                S = A.spheres(s, q)
                m = S[:, 0] + S[:, 3] > d
                if m.any():
                    lo = min(lo, float((S[m, 2] - S[m, 3]).min()) - tz)
                tq = A.tip(s, q)
                if tq[0] > d:
                    lo = min(lo, float(tq[2]) - tz)
            return lo

        def high(s, q9):
            """the poses straight above q9 (fingertip 9 cm up) as far as 20 cm above the table"""
            p9 = A.tip(s, q9)
            for h in (0.20, 0.17, 0.14, 0.115):
                try:
                    return self._g_line(A, s, p9, p9 + np.array([0, 0, h - PRE_UP]), q9, R[s]["dn"], R[s]["Y"], 0.0)
                except Fail:
                    pass
            return [np.asarray(q9, float)]                      # no higher posture: stay at 9 cm (the sweep check below decides)

        QI, HI = {}, {}
        for s in R:
            Ti = A.dex(s, INITQ[s])
            QI[s], wy = A.ik(s, A.tip(s, INITQ[s]) + np.array([0, 0, 0.12]), Ti[:3, 0], Ti[:3, 1], [INITQ[s]], clear=0.0, pos_tol=0.006, fixed_sign=True)
            if QI[s] is None:
                raise Fail("%s hand cannot rise 12 cm straight up from INIT (%s)" % (s, wy))
            HI[s] = high(s, R[s]["up"][-1])
            self._g_show("INIT up", s, QI[s], INITQ[s])
            self._g_show("high", s, HI[s][-1], QI[s])
            print("  %s hand over the table: INIT %.0f mm | lowest on the way INIT -> up %.0f mm, -> turned fingers-down %.0f mm (fingertip there %.0f mm) | the direct swing would have been %.0f mm" % (
                s, lowest(s, INITQ[s], INITQ[s]) * 1000, lowest(s, INITQ[s], QI[s]) * 1000, lowest(s, QI[s], HI[s][-1]) * 1000,
                (A.tip(s, HI[s][-1])[2] - tz) * 1000, lowest(s, INITQ[s], R[s]["up"][-1]) * 1000), flush=True)
            if lowest(s, QI[s], HI[s][-1]) < 0.05:
                raise Fail("%s hand would pass %.0f mm above the table while turning fingers-down - the pile would be swept" % (s, lowest(s, QI[s], HI[s][-1]) * 1000))

        # 2026-12-02 19:23 (motor 21 = left wrist yaw, fault 512, whole run lost): the high pose asked wrist pitch 0.70 with
        # wrist yaw -1.50. The controller log shows the two joints jam each other there: pitch stopped at 0.653, yaw at -1.44,
        # both pressed for 14 s, then the yaw motor tripped (the moment it went limp the pitch sprang to 0.724). Of the 10 real
        # pushes before, the yaw was at 1.50 every time and the pitch 0.39-0.65. The pitch grows as that hand's landing place
        # nears the body's middle (0.14 m: 0.45; 0.12: 0.57; 0.09: 0.65; 0.08: 0.70). Nothing has moved yet here.
        for s in R:
            poses = list(HI[s]) + list(R[s]["up"]) + [R[s]["q0"]] + list(R[s]["push"])
            worst = max((abs(float(q_[5])) for q_ in poses if abs(float(q_[6])) > 1.35), default=0.0)
            if worst > 0.62:
                cm = float(np.clip((0.115 - abs(float(y0[s]))) * 100.0, 2.0, 8.0))
                raise Fail("%s wrist would be sent to pitch %.2f with yaw at its end (the pair jams above 0.62: motor fault 2026-12-02) - nothing moved. "
                           "The %s hand lands only %.0f cm from the body's middle: move about %.0f cm to your %s along the table edge (go X Y HEADING, one move), "
                           "so that the pile's middle stands straight ahead (now y %+.3f), dock and measure again" % (
                               s, worst, s, abs(float(y0[s])) * 100, cm, "right" if s == "left" else "left", c))

        def go_home():
            """from wherever the hands are above the table: straight up to the high pose, to INIT-up, to INIT"""
            hs = {s: high(s, b.q(s)) for s in R}
            for j in range(max(len(v) for v in hs.values())):
                b.move(T=0.4, tol=0.08, **{s: v[min(j, len(v) - 1)] for s, v in hs.items()})
            for s in R:
                print("  back: %s hand lowest %.0f mm over the table" % (s, lowest(s, b.q(s), QI[s]) * 1000), flush=True)
            b.move(T=max(b.arm_T(s, QI[s], speed=0.6, tmin=1.5) for s in R), left=QI["left"], right=QI["right"])
            b.to_init()

        b.note("把错开的宣传册推成一摞" if not test else "空手试推（桌面上没有东西）",
               "两只夹爪全开、指尖朝下，落在这堆册子左右外沿外 %d mm，碰到桌面后%s，推到两手相距 %d mm" % (out * 1000, "只推%s手" % ("左" if one == "left" else "右") if one else "一起往中间推", Wd * 1000))
        b.gaze(np.r_[x, c, tz])
        b.move(T=1.2, left=QI["left"], right=QI["right"])
        b.move(T=max(b.arm_T(s, HI[s][-1], speed=0.6, tmin=1.5) for s in R), left=HI["left"][-1], right=HI["right"][-1])
        dn_ = {s: HI[s][-2::-1] + [R[s]["up"][-1]] for s in R}
        for j in range(max(len(v) for v in dn_.values())):
            b.move(T=0.4, tol=0.08, **{s: v[min(j, len(v) - 1)] for s, v in dn_.items()})
        for s in ("left", "right"):
            self._g_open(s)
        self._span(A, "over the pile")
        zc, felt, hit, peak, topped = {}, {}, False, {"down": 0.0, "push": 0.0}, {}
        try:
            for j in (2, 1):                                # both down to 45 mm above the table as set
                b.move(T=0.45, left=R["left"]["up"][j], right=R["right"]["up"][j])
            b.err_peak = 0.0
            for s in ("left", "right"):                     # then one hand at a time until it feels the table
                # 8 mm steps, each one settled before the error is read and compared with the error in free air.
                # MEASURED 2026-11-24: reading the error DURING the descent tripped at 0.054-0.056 rad (threshold 0.05) with
                # the hand still in the air - tracking lag; in round 4 the right hand went 25 mm "into" the table without it.
                r, e0, qk = None, None, np.asarray(R[s]["up"][1], float)
                pk = np.array([XH[s], y0[s], tz + 0.045])
                for k in range(1, 12):                      # +37 ... -43 mm against the table as set
                    pn = pk - np.array([0, 0, 0.008])
                    qn, wy = A.ik(s, pn, R[s]["dn"], R[s]["Y"], [qk], clear=-0.07, pos_tol=0.005, ang_tol=6.0, fixed_sign=True)
                    if qn is None:
                        print("  %s hand: no posture %.0f mm against the table (%s)" % (s, (pn[2] - tz) * 1000, wy), flush=True)
                        break
                    if b.move(T=0.35, contact=0.12, tol=0.12, **{s: qn}) == "contact":
                        r = "contact"
                        break
                    pk, qk = pn, qn
                    if b.dry:
                        if pn[2] <= tz + 1e-6:
                            break
                        continue
                    time.sleep(0.3)
                    e = float(np.abs(b.q(s) - qn).max())
                    e0 = e if e0 is None else min(e0, e)
                    print("  %s hand at %+.0f mm: settled error %.3f rad (free air %.3f)" % (s, (pn[2] - tz) * 1000, e, e0), flush=True)
                    if e > e0 + 0.012:
                        r = "contact"
                        break
                time.sleep(0.2)
                felt[s] = r == "contact" or b.dry
                zc[s] = float(A.tip(s, b.q(s))[2]) if not b.dry else tz
                print("  %s hand: %s, fingertip by the joints %.0f mm above the table as set" % (s, "felt the table" if felt[s] else "NO CONTACT down to 43 mm below the set height", (zc[s] - tz) * 1000), flush=True)
            peak["down"] = float(getattr(b, "err_peak", 0.0))
            if not all(felt.values()):
                raise Fail("the table was not felt by %s - nothing pushed" % [s for s in felt if not felt[s]])
            # 2026-11-26 (operator: "两个夹爪...都竖直的摁在桌子上然后再推不要推空"): that day the left hand "felt the table" 7 mm
            # above it, the right at 0 - the left fingertips slid over the lower brochure and the top one was turned 20 deg.
            # The table is flat: the hand that stopped higher goes down in 3 mm steps to the level of the lower one; a hand
            # still more than 3 mm higher after that = nothing pushed. NOT YET RUN ON THE ROBOT.
            zlow = min(zc.values())
            for s in ("left", "right"):
                if b.dry or zc[s] - zlow <= 0.003:
                    continue
                qk, hard = np.asarray(b.q(s), float), False
                for k in range(8):
                    tp_ = A.tip(s, b.q(s))
                    if float(tp_[2]) - zlow <= 0.002:
                        break
                    qn, wy = A.ik(s, np.array([XH[s], y0[s], float(tp_[2]) - 0.003]), R[s]["dn"], R[s]["Y"], [qk], clear=-0.07, pos_tol=0.005, ang_tol=6.0, fixed_sign=True)
                    if qn is None:
                        print("  %s hand: no posture lower (%s)" % (s, wy), flush=True)
                        break
                    b.move(T=0.35, tol=0.12, **{s: qn})
                    time.sleep(0.25)
                    qk = qn
                    if float(np.abs(b.q(s) - qn).max()) > 0.06:       # the arm no longer follows: it is pressing on the table
                        hard = True
                        break
                zc[s] = float(A.tip(s, b.q(s))[2])
                print("  %s hand pressed down to %+.0f mm (the other hand felt the table at %+.0f mm)" % (s, (zc[s] - tz) * 1000, (zlow - tz) * 1000), flush=True)
                if zc[s] - zlow > 0.003 and not hard:
                    raise Fail("%s hand is still %.0f mm above the level where the other hand felt the table - it would push in the air: nothing pushed" % (s, (zc[s] - zlow) * 1000))
            lines, ZP = {}, {}
            for s in ("left", "right"):
                if R[s]["push"]:
                    zp = zc[s] + (opt["z"] + opt["zl" if s == "left" else "zr"]) / 1000.0
                    ZP[s] = zp
                    lines[s] = self._g_line(A, s, np.array([XH[s], y0[s], zp]), np.array([XH[s], y1[s], zp]), b.q(s), R[s]["dn"], R[s]["Y"], CL)
            b.err_peak = 0.0
            for j in range(max(len(v) for v in lines.values())):
                r = b.move(T=0.5, tol=0.08, contact=9.0 if test else opt["con"], **{s: v[j] for s, v in lines.items() if j < len(v)})
                if r == "contact":
                    hit = True
                    break
            peak["push"] = float(getattr(b, "err_peak", 0.0))
            # 2026-11-30: TOP-UP. MEASURED on all 12 pushes from 11-26 night to 11-30: the fingertips ended 8-20 mm further
            # apart than asked (asked 216: 224-236; asked 198: 218) - the arm is soft and the fingertips drag on the table
            # (4-10 mm per hand). With 8-11 mm too wide the piles came out square; with 13-20 mm (11-30 evening, twice) the
            # lower brochure was not carried along and showed its edge (operator: "这次推的完全不行"). So: read where each
            # fingertip really stopped and send that hand on by 0.8 of what is missing, at most three times and `top` mm per
            # hand in all (so the command never goes more than `top` past the place asked), the contact threshold of the push
            # still on. `top 0` = the push as it was until 11-30. NOT YET RUN ON THE ROBOT.
            if not b.dry and not hit and not test and opt["top"] > 0.5:
                ycmd = {s: float(y1[s]) for s in lines}
                qcmd = {s: lines[s][-1] for s in lines}
                for k in range(3):
                    time.sleep(0.35)
                    nxt = {}
                    for s in lines:
                        short = SG[s] * (float(A.tip(s, b.q(s))[1]) - float(y1[s]))        # + = this hand has not arrived yet
                        room = opt["top"] / 1000.0 - abs(ycmd[s] - float(y1[s]))
                        if short > 0.003 and room > 0.002:
                            yn = ycmd[s] - SG[s] * min(0.8 * short, room)
                            try:
                                qn = self._g_line(A, s, np.array([XH[s], ycmd[s], ZP[s]]), np.array([XH[s], yn, ZP[s]]), qcmd[s], R[s]["dn"], R[s]["Y"], CL)[-1]
                            except Fail as e:
                                print("  top-up: %s hand has no posture further in (%s)" % (s, str(e)[:90]), flush=True)
                                continue
                            nxt[s] = (yn, qn, short)
                    if not nxt:
                        break
                    print("  top-up %d: %s" % (k + 1, ", ".join("%s hand stopped %.0f mm short, sent %.0f mm on" % (s, v[2] * 1000, abs(v[0] - ycmd[s]) * 1000) for s, v in nxt.items())), flush=True)
                    try:
                        r = b.move(T=0.6, tol=0.12, contact=opt["con"], **{s: v[1] for s, v in nxt.items()})
                    except Fail as e:
                        if "MOTOR FAULT" in str(e):
                            raise
                        print("  top-up: the hands did not follow (%s) - left as they are" % str(e)[:80], flush=True)
                        break
                    for s, v in nxt.items():
                        topped[s] = topped.get(s, 0.0) + abs(v[0] - ycmd[s])
                        ycmd[s], qcmd[s] = v[0], v[1]
                    if r == "contact":
                        hit = "top"
                        print("  top-up: stopped by contact (the hands met the pile) - look at the picture", flush=True)
                        break
            time.sleep(0.3)
            tp = {s: A.tip(s, b.q(s)) for s in ("left", "right")}
            # 2026-12-02 (operator: "第一步推的太紧了导致第一下本来很齐结果夹爪起来的时候带起来歪了"; head video 19:13, frame by frame:
            # the pile stood square through the whole push and the top brochure turned 20 deg in the 3 s the hands rose - the
            # left fingertips took its corner along). Until 11-30 the hands ended 8-20 mm wider than asked, which was the slack;
            # the top-up took it away. So: each pushing hand first goes `rel` mm back out along the table, then up.
            if not b.dry and not test and opt["rel"] > 0.5:
                back = {}
                for s in lines:
                    try:
                        back[s] = self._g_line(A, s, tp[s], tp[s] + np.array([0.0, SG[s] * opt["rel"] / 1000.0, 0.0]), b.q(s), R[s]["dn"], R[s]["Y"], CL)[-1]
                    except Fail as e:
                        print("  let go: %s hand has no posture %.0f mm further out (%s) - lifts from where it is" % (s, opt["rel"], str(e)[:80]), flush=True)
                if back:
                    try:
                        b.move(T=0.5, tol=0.12, **back)
                        time.sleep(0.2)
                        print("  let go: %s back out by %.0f mm before lifting" % (" and ".join(back), opt["rel"]), flush=True)
                    except Fail as e:
                        if "MOTOR FAULT" in str(e):
                            raise
                        print("  let go: the hands did not follow (%s) - lifting from where they are" % str(e)[:80], flush=True)
            tp_end = tp
            tp = {s: A.tip(s, b.q(s)) for s in ("left", "right")}
            ups = {s: self._g_line(A, s, tp[s], tp[s] + np.array([0, 0, PRE_UP]), b.q(s), R[s]["dn"], R[s]["Y"], CL, step=0.03) for s in tp}
            tp = tp_end                                       # the result line reports where the push ended, not where the hands let go
            for j in range(max(len(v) for v in ups.values())):
                b.move(T=0.4, tol=0.08, **{s: v[min(j, len(v) - 1)] for s, v in ups.items()})
        except Fail:
            try:                                            # never leave the hands on the table: up to the pose above, INIT
                b.move(T=1.5, tol=0.1, left=R["left"]["up"][-1], right=R["right"]["up"][-1])
                go_home()
            except Exception:  # noqa: BLE001
                pass
            raise
        go_home()
        cf = float(tp["left"][1] + tp["right"][1]) / 2
        print("  at the end of the push: left tip x %.3f (asked %.3f), right tip x %.3f (asked %.3f) - the two hands are %+.0f mm apart front to back (model, + = left ahead)" % (tp["left"][0], XH["left"], tp["right"][0], XH["right"], (tp["left"][0] - tp["right"][0]) * 1000), flush=True)
        self.st["gather"] = {"w": self.P2W([x, cf]).tolist(), "t": time.time()}
        self._g_pic(np.r_[x, cf, tz])
        return "%s | left tip stopped at y %+.3f, right at y %+.3f = %.0f mm apart (asked %.0f) | table felt at %+.0f / %+.0f mm | push %s | peak tracking error: down %.3f, push %.3f rad | picture gather" % (
            "EMPTY-HAND TEST" if test else "pile pushed together", tp["left"][1], tp["right"][1], (tp["left"][1] - tp["right"][1]) * 1000, Wd * 1000,
            (zc["left"] - tz) * 1000, (zc["right"] - tz) * 1000,
            ("STOPPED BY CONTACT" if hit is True else "ran to its end") + ((" | topped up: left +%.0f, right +%.0f mm%s" % (
                topped.get("left", 0.0) * 1000, topped.get("right", 0.0) * 1000, " (ended on contact)" if hit == "top" else "")) if topped else ""),
            peak["down"], peak["push"])

    def _gather_near(self, a):
        b = self.b
        opt = {"in": 25.0, "thick": 7.0, "z": 1.0, "con": 0.06, "y": None, "d": 450.0}
        hand, i = None, 0
        while i < len(a):
            k = a[i]
            if k in opt and i + 1 < len(a):
                opt[k] = float(a[i + 1]); i += 2
            elif k in ("left", "right"):
                hand = k; i += 1
            else:
                raise Fail("gather near [left|right] [in MM] [thick MM] [z MM] [con RAD] [y MM] [d MM]")
        g = self.st.get("gather")
        if opt["y"] is None and not g:
            raise Fail("gather near: run gather first (it remembers where the stack is), or give y MM")
        w = self.P2W([0.4, opt["y"] / 1000.0]).tolist() if opt["y"] is not None else g["w"]
        self.arms_home()
        self.to_work_lift()
        d = self._g_edge()
        if abs(d - opt["d"] / 1000.0) > 0.012:                        # the hand comes down in front of the table edge: room for it between the edge and the body
            b.drive(d - opt["d"] / 1000.0)
            self.st["docked"] = False
            d = self._g_edge() if not b.dry else opt["d"] / 1000.0
        tz = b.table_z()
        A = mrarm.Arms(b.cal, tz, d, b.waist)
        cy = float(self.W2P(w)[1])
        th, CL = opt["thick"] / 1000.0, -0.045
        x_top, x0, x1 = d + 0.04, d - 0.045, d + opt["in"] / 1000.0
        cd, R, why = np.array([0.0, 1.0, 0.0]), None, ""
        for s in ([hand] if hand else ["right", "left"]):
            o = "right" if s == "left" else "left"
            for t in (0.25, 0.35, 0.5, 0.62, 0.75):
                dn = np.array([math.sin(t), 0.0, -math.cos(t)])             # fingers down, tips leading away from the robot; wrist camera on the far side
                p_top = np.array([x_top, cy, tz + th])
                try:
                    q0, wy = A.ik(s, p_top, dn, cd, [np.array(mrarm.INIT[s], float)] + A.seeds(s, p_top, dn, cd, n=4), clear=CL, pos_tol=0.004, ang_tol=5.0,
                                  zdir=np.array([1.0, 0.0, 0.0]), other=A.spheres(o, mrarm.INIT[o]))
                    if q0 is None:
                        raise Fail("%s hand cannot stand on the stack at x %.2f y %+.2f (%s)" % (s, x_top, cy, wy))
                    Y = A.dex(s, q0)[:3, 1]
                    up = self._g_line(A, s, p_top, p_top + np.array([0, 0, PRE_UP]), q0, dn, Y, CL)
                    low = self._g_line(A, s, p_top, p_top - np.array([0, 0, 0.03]), q0, dn, Y, CL)
                    hop = self._g_line(A, s, p_top, p_top + np.array([0, 0, 0.015]), q0, dn, Y, CL)      # the rest only to know it can be done
                    bk = self._g_line(A, s, p_top + np.array([0, 0, 0.015]), np.array([x0, cy, tz + th + 0.015]), hop[-1], dn, Y, CL)
                    dl = self._g_line(A, s, np.array([x0, cy, tz + th + 0.015]), np.array([x0, cy, tz + 0.001]), bk[-1], dn, Y, CL, step=0.01)
                    ps = self._g_line(A, s, np.array([x0, cy, tz + 0.001]), np.array([x1, cy, tz + 0.001]), dl[-1], dn, Y, CL)
                    R = (s, dn, Y, q0, up, low, bk[-1], ps[-1]); break
                except Fail as e:
                    why = str(e)
            if R:
                break
        if not R:
            raise Fail(why)
        s, dn, Y, q0, up, low, qb, qe = R
        print("  near push: hand %s | fingers lean %.0f deg forward | table edge %.3f m ahead | on the stack at x %.3f y %+.3f, back to x %.3f, push to x %.3f" % (s, math.degrees(t), d, x_top, cy, x0, x1), flush=True)
        self._g_show("above", s, up[-1], mrarm.INIT[s])
        self._g_show("on stack", s, q0, up[-1])
        self._g_show("back out", s, qb, q0)
        self._g_show("pushed", s, qe, qb)
        b.note("把这摞册子的近端推齐", "一只夹爪全开（两个指尖左右排开），先轻触册子顶面量高度，退到桌沿外、降到桌面高度，再往里推到桌沿里 %d mm" % opt["in"])
        b.gaze(np.r_[x_top, cy, tz])
        self.go_arm(s, up[-1], A, speed=0.6)
        self._g_open(s)
        hit, r = False, None
        try:
            b.err_peak = 0.0
            for q in up[-2::-1] + [q0] + low:
                r = b.move(T=0.5, contact=0.05, tol=0.08, **{s: q})
                if r == "contact":
                    break
            time.sleep(0.35)
            if r != "contact" and not b.dry:
                raise Fail("the top of the stack was not felt down to 30 mm below where it should be - nothing pushed")
            tp = A.tip(s, b.q(s)) if not b.dry else np.array([x_top, cy, tz + th])
            zs = float(tp[2])
            zp = zs - th + opt["z"] / 1000.0
            print("  top of the stack felt %.0f mm above the table as set | pushing at %.0f mm" % ((zs - tz) * 1000, (zp - tz) * 1000), flush=True)
            pA, pB, pC, pD = np.array([x_top, cy, zs + 0.015]), np.array([x0, cy, zs + 0.015]), np.array([x0, cy, zp]), np.array([x1, cy, zp])
            l1 = self._g_line(A, s, tp, pA, b.q(s), dn, Y, CL)
            l2 = self._g_line(A, s, pA, pB, l1[-1], dn, Y, CL)
            l3 = self._g_line(A, s, pB, pC, l2[-1], dn, Y, CL, step=0.01)
            l4 = self._g_line(A, s, pC, pD, l3[-1], dn, Y, CL)
            for q in l1 + l2 + l3:
                b.move(T=0.45, tol=0.08, **{s: q})
            b.err_peak = 0.0
            for q in l4:
                if b.move(T=0.5, tol=0.08, contact=opt["con"], **{s: q}) == "contact":
                    hit = True
                    break
            pk = float(getattr(b, "err_peak", 0.0))
            time.sleep(0.3)
            te = A.tip(s, b.q(s))
            for q in self._g_line(A, s, te, te + np.array([0, 0, PRE_UP]), b.q(s), dn, Y, CL, step=0.03):
                b.move(T=0.4, tol=0.08, **{s: q})
        except Fail:
            try:
                b.move(T=1.5, tol=0.1, **{s: up[-1]})
                b.to_init(sides=[s])
            except Exception:  # noqa: BLE001
                pass
            raise
        b.to_init(sides=[s])
        self._g_pic(np.r_[x_top + 0.1, cy, tz])
        return "near ends pushed by the %s hand to x %.3f = %.0f mm in from the table edge (asked %.0f) | push %s | peak tracking error %.3f rad | picture gather" % (
            s, te[0], (te[0] - d) * 1000, opt["in"], "STOPPED BY CONTACT" if hit else "ran to its end", pk)

    def _gather_near2(self, a):
        """gather near2 p | gather near2 over MM [y MM]   [left|right] [low MM] [past MM] [in MM] [z MM] [tilt DEG] [d MM]
                                                          [lift MM] [con RAD] [closed] [test]
             p         the last `point U V 0` = the middle of the near end as it lies now (may be beyond the table edge)
             over MM   instead of p: how far the near end sticks out past the table edge, read from the picture; the centre
                       line is the one `gather` remembered, or y MM (P frame, + left)
             low MM    fingertips this far below the table top (10)
             past MM   push commanded this far past the edge; the contact with the edge stops it (15)
             in MM     afterwards: up to z MM above the table and this far in from the edge (0 = not done)
             out MM    the fingertips come down this far outside the near end as it lies now (30)
             back|palm which side of the open fingers meets the brochures (see NEAR2): back = wrist camera toward the body
                       (default: the only shape with a free wrist), palm = camera outward
             d MM      table edge this far ahead of the waist axis while the hand works (back 400, palm 450)
             lift MM   default: the site's work lift + 100 (the walking height)
             waist RAD default: 0, and -/+0.40 tried when the centre line is too near the middle for the hand
             closed    jaws shut, one finger behind the other (narrow front) instead of open and side by side (offline: almost no posture)
             test      no contact stop on the way in (empty-hand run with nothing on the edge: do NOT use at a real table edge)"""
        b = self.b
        # ---- arguments (NEW; the pattern is _gather_near's, mr.py 4732-4741)
        opt = {"over": None, "y": None, "low": 10.0, "past": 15.0, "in": 0.0, "z": 2.0, "tilt": None, "d": None, "lift": None, "con": 0.08, "out": 30.0, "waist": None}
        hand, use_p, mode, test, shape, feel_err, i = None, False, "spread", False, "back", False, 0
        usage = "gather near2 p | gather near2 over MM [y MM]  [left|right] [back|palm] [low MM] [past MM] [in MM] [z MM] [tilt DEG] [d MM] [lift MM] [waist RAD] [con RAD] [out MM] [closed] [test]"
        while i < len(a):
            k = a[i]
            if k in opt and i + 1 < len(a):
                opt[k] = float(a[i + 1]); i += 2
            elif k in ("left", "right"):
                hand = k; i += 1
            elif k == "p":
                use_p = True; i += 1
            elif k in ("back", "palm"):
                shape = k; i += 1
            elif k == "closed":
                mode = "inline"; i += 1
            elif k == "err":
                feel_err = True; i += 1
            elif k == "test":
                test = True; i += 1
            else:
                raise Fail(usage)
        # where the near end is: from the picture, never a stored number (operator 2026-11-26)
        if use_p:
            pt = self.st.get("point")
            if not pt:
                raise Fail("gather near2 p: no point measured - view, then point U V 0 on the middle of the near end")
            w = list(pt["w"])
        elif opt["over"] is not None:
            g = self.st.get("gather")
            if opt["y"] is None and not g:
                raise Fail("gather near2 over MM: run gather first (it remembers the stack's centre line), or give y MM, or use p")
            w = self.P2W([0.4, opt["y"] / 1000.0]).tolist() if opt["y"] is not None else g["w"]
        else:
            raise Fail(usage)
        # ---- body: arms at INIT, lift, table edge at opt d ahead (COPIED from _gather_near 4746-4754, except: the reverse goes
        #      through self.backoff - it is the existing "reverse until the edge is DIST ahead")
        self.arms_home()
        if opt["lift"] is not None:
            if abs(b.lift_now - opt["lift"]) > 8:
                self.arms_carry(); b.lift_to(float(np.clip(opt["lift"], 0.0, 800.0)))
        else:
            want = float(np.clip(self.st["site"]["work_lift"] + NEAR2_LIFT_UP, 0.0, 800.0))     # NEW: not to_work_lift (offline: at the work lift no posture with a free wrist)
            if abs(b.lift_now - want) > 15:
                self.arms_carry(); b.lift_to(want)
        d = self._g_edge()
        D = (opt["d"] / 1000.0) if opt["d"] is not None else NEAR2[shape]["d"]
        if d < D - 0.012:
            self.backoff(D)
            self.st["docked"] = False
            d = self._g_edge() if not b.dry else D
        elif d > D + 0.012:
            b.drive(d - D)
            self.st["docked"] = False
            d = self._g_edge() if not b.dry else D
        tz = b.table_z()
        P = self.W2P(w)
        cy = float(P[1])
        over = (d - float(P[0])) if use_p else opt["over"] / 1000.0          # + = the near end is outside the edge
        x_from = d - max(over, 0.0) - opt["out"] / 1000.0                    # the fingertips come down `out` outside the near end ...
        x_from = min(x_from, d - 0.05)                                       # ... and never nearer the edge than 5 cm (room for the hand to come down)
        print("  near end: centre line y %+.3f | sticks out %.0f mm past the table edge (%.3f m ahead) | fingertips come down at x %.3f = %.0f mm outside the edge, %.0f mm below the table top" % (
            cy, over * 1000, d, x_from, (d - x_from) * 1000, opt["low"]), flush=True)
        # ---- posture (NEW): the smallest wrist share first; in it the hand on the stack's side, waist straight before turned
        o_ = {"left": "right", "right": "left"}
        R, why, frac, wst, A = None, "", None, 0.0, None
        hands = [hand] if hand else (["left", "right"] if cy >= 0 else ["right", "left"])
        for frac in NEAR2_FRAC:
            for s in hands:
                sg = 1.0 if s == "left" else -1.0
                for wst in ([opt["waist"]] if opt["waist"] is not None else [0.0, -sg * NEAR2_WAIST]):      # left hand: waist to the right brings its shoulder to the middle
                    A = near2_arms(b.cal, wst, frac)
                    for t in ([opt["tilt"]] if opt["tilt"] is not None else NEAR2[shape]["tilts"]):
                        try:
                            R = near2_plan(A, s, d, tz, cy, x_from, math.radians(t), mode=mode, cam=NEAR2[shape]["cam"], low=opt["low"] / 1000.0,
                                           past=opt["past"] / 1000.0, inn=opt["in"] / 1000.0, z_in=opt["z"] / 1000.0, other=A.spheres(o_[s], mrarm.INIT[o_[s]]))
                            if R["table_gap"] < 0.0:
                                why, R = "%s hand: the gripper body would be %.0f mm inside the table" % (s, -R["table_gap"] * 1000), None
                                continue
                            if R["step"] > 0.5:                              # as _g_line: no jump of a joint between neighbouring poses
                                why, R = "%s hand: a joint would jump %.2f rad between two neighbouring poses" % (s, R["step"]), None
                                continue
                            break
                        except Fail as e:
                            why = str(e)
                    if R:
                        break
                if R:
                    break
            if R:
                break
        if not R:
            raise Fail(why + " | offline the hand had a posture with the centre line 10-25 cm to its own side of the middle (waist straight) and the fingertips coming down at most ~10 cm outside the edge - stand so, or give d MM / waist RAD")
        s, dn, Y = R["side"], R["dn"], R["Y"]
        print("  near2: hand %s | %s | %s | fingers lean %.0f deg toward the table | waist %+.2f | wrist kept inside %.0f %% of WRIST_SAFE | shoulder / elbow joints come within %.2f rad of the end of their range (joint %d)" % (
            s, "jaws open, fingers side by side" if mode == "spread" else "jaws shut, one finger behind the other",
            "BACK of the fingers to the table, wrist camera toward the body" if shape == "back" else "camera side of the fingers to the table",
            math.degrees(R["tilt"]), wst, frac * 100, R["lim4"], R["lim4_j"]), flush=True)
        print("  wrist roll / pitch / yaw over the whole action: %s rad = %.0f / %.0f / %.0f %% of WRIST_SAFE | largest joint step %.2f rad (push steps %.3f)" % (
            np.round(R["wrist"], 2).tolist(), R["wrist_pct"][0], R["wrist_pct"][1], R["wrist_pct"][2], R["step"], R["step_push"]), flush=True)
        print("  gripper body / forearm stay %.0f mm from the table, %.0f mm from the torso box | elbow out to y %+.2f, %.2f m above the floor | the two fingertips differ %.1f mm in height" % (
            R["table_gap"] * 1000, R["torso_gap"] * 1000, R["elbow"][1], R["elbow"][2] + L.PELVIS_Z0 + b.lift_now / 1000.0,
            abs(math.sin(math.radians(R["face_off"]))) * 66.0), flush=True)
        self._g_show("above", s, R["rise"][-1], mrarm.INIT[s])               # COPIED: _g_show
        self._g_show("low", s, R["q0"], R["rise"][-1])
        self._g_show("at edge", s, R["push"][-1], R["q0"])
        At = mrarm.Arms(b.cal, tz, d, wst)                                   # with the table, for the swing from INIT only
        ok, wy = At.path(s, mrarm.INIT[s], R["rise"][-1], clear=0.0, other=At.spheres(o_[s], mrarm.INIT[o_[s]]))
        print("  %s arm from INIT to above its place: joint path %s" % (s, "free" if ok else "TIGHT (%s)" % wy), flush=True)
        # ---- motion
        b.note("把探出桌沿的册子推回桌上" if not test else "空手试推（桌沿上没有东西）",
               "一只夹爪%s，从桌沿外、比桌面低 %d mm 的地方，对着册子近端中线往里推，指面顶到桌沿就停" % ("全开、两指左右排开" if mode == "spread" else "并拢", opt["low"]))
        self.turn_waist(wst)                                                 # COPIED verb (mr.py turn_waist, clips to +-0.55); NEW use: before the arm goes down
        b.gaze(np.r_[d, cy, tz])                                             # COPIED: head on the work (project rule)
        self.go_arm(s, R["rise"][-1], At, speed=0.6)                         # COPIED from _gather_near 4791
        if mode == "spread":
            self._g_open(s)                                                  # COPIED: jaws to 66 mm and looked at
        hit, done, pk, e0, te = False, 0.0, 0.0, None, None
        try:
            for q in R["down"]:                                              # straight down in front of the edge (NEW path, COPIED move call)
                if b.move(T=0.45, tol=0.08, contact=0.12, **{s: q}) == "contact":
                    raise Fail("%s hand met something on its way down in front of the table edge (%.0f mm above the table top by the joints) - nothing pushed" % (
                        s, (float(A.tip(s, b.q(s))[2]) - tz) * 1000))
            time.sleep(0.3)
            e0 = float(np.abs(b.q(s) - R["q0"]).max()) if not b.dry else 0.0
            # the push (NEW): 5 mm steps, each settled, the tracking error compared with free air - the way `into HAND wall`
            # feels the wall (mr.py _into_jog, 2026-11-27, itself not yet run on the robot) and gather feels the table. The
            # brochures weigh ~100 g each: pushing them does not show; the table edge does. Stops AT the first held-back step.
            # 2026-11-27 16:58 (before the first run): the settled-error test alone gave two false stops out of two at the wall
            # this morning (ledger K: free-air error 0.001-0.015 rad); what worked there 2 / 2 was the arm torques CREEPING up
            # step after step. Both are read and printed at every step; the stop is: move's own contact, OR the torques creeping
            # 3 steps running (>= 2.0 in all), OR a torque jump, OR (feel err) the settled error.
            b.err_peak = 0.0

            def tau():
                time.sleep(0.35)
                return np.mean([np.array(b.state()["tau_est"][s], float) for _ in range(4)], axis=0)
            t_prev = tau() if not b.dry else np.zeros(7)
            t_first, ds, dcs = t_prev.copy(), [], [0.0]
            for j, q in enumerate(R["push"]):
                r = b.move(T=0.4, tol=0.12, contact=9.0 if test else max(opt["con"], 0.08), **{s: q})
                done = 5.0 * (j + 1)
                if b.dry:
                    continue
                t = tau()
                e = float(np.abs(b.q(s) - q).max())
                dt_, dc = float(np.linalg.norm(t - t_prev)), float(np.linalg.norm(t - t_first))
                med = float(np.median(ds)) if len(ds) >= 3 else None
                xt = float(A.tip(s, b.q(s))[0])
                print("  push %3.0f mm: fingertip x %.3f (edge %.3f) | settled error %.3f (free %.3f) | torque step %.2f, since the start %.2f" % (
                    done, xt, d, e, e0, dt_, dc), flush=True)
                dcs.append(dc)
                creep = len(dcs) >= 5 and dcs[-1] > dcs[-2] > dcs[-3] > dcs[-4] and dcs[-1] - dcs[-4] >= 2.0
                jump = med is not None and dt_ > max(3.0 * med, med + 1.5)
                if r == "contact" or (not test and (creep or jump or (feel_err and e > e0 + 0.012))):
                    hit = True
                    print("  %s hand held back after %.0f mm (fingertip x %.3f by the joints, edge %.3f): %s" % (
                        s, done, xt, d, "move reported contact" if r == "contact" else "torques creeping up 3 steps running" if creep else "torque jump" if jump else "settled error"), flush=True)
                    break
                e0 = min(e0, e); ds.append(dt_); t_prev = t
            pk = float(getattr(b, "err_peak", 0.0))
            time.sleep(0.3)
            te = A.tip(s, b.q(s)) if not b.dry else R["pC"]
            # straight back out, then up (NEW; re-solved from where the hand really is, as _gather_near does at 4821)
            pO = te - np.array([0.03, 0, 0])
            for q in _near2_line(A, s, te, pO, b.q(s), dn, Y, None, 0.01):
                b.move(T=0.35, tol=0.08, **{s: q})
            if opt["in"] > 0.0:
                # OPTIONAL second pass (NEW, the least certain part): over the table edge, fingertips z MM above the table, IN mm in.
                # Whether fingertips 2 mm above the table catch the lower brochure is exactly what failed for gather (ledger E).
                pH = np.array([float(pO[0]), cy, tz + opt["z"] / 1000.0])
                pI = np.array([d + opt["in"] / 1000.0, cy, tz + opt["z"] / 1000.0])
                for q in _near2_line(A, s, pO, pH, b.q(s), dn, Y, None, 0.006):
                    b.move(T=0.35, tol=0.08, **{s: q})
                for q in _near2_line(A, s, pH, pI, b.q(s), dn, Y, None, 0.01):
                    if b.move(T=0.4, tol=0.08, contact=opt["con"], **{s: q}) == "contact":
                        print("  second pass stopped by contact", flush=True)
                        break
                time.sleep(0.3)
                pO = A.tip(s, b.q(s)) if not b.dry else pI
            for q in _near2_line(A, s, pO, np.array([pO[0], pO[1], tz + PRE_UP]), b.q(s), dn, Y, None, 0.03):
                b.move(T=0.4, tol=0.08, **{s: q})
        except Fail:
            try:                                                             # COPIED from _gather_near 4824-4830: never leave the hand down there
                b.move(T=1.5, tol=0.1, **{s: R["rise"][-1]})
                b.to_init(sides=[s])
                self.turn_waist(0.0)
            except Exception:  # noqa: BLE001
                pass
            raise
        b.to_init(sides=[s])                                                 # COPIED
        self.turn_waist(0.0)
        self._g_pic(np.r_[d + 0.1, cy, tz])                                  # COPIED: picture gather.jpg
        return "near end pushed by the %s hand | fingertip stopped at x %.3f = %+.0f mm against the table edge as the lidar has it (%.3f) after %.0f mm of push | %s | settled error at the stop vs free air %s | peak tracking error %.3f rad | picture gather" % (
            s, te[0], (te[0] - d) * 1000, d, done, "STOPPED BY CONTACT" if hit else ("ran to its end (test)" if test else "RAN TO ITS END WITHOUT FEELING THE EDGE - look at the picture"),
            "-" if e0 is None else "%.3f" % e0, pk)

    # ---- 3D point of a pixel / press
    def point(self, u, v, h=None, tag=None):
        b = self.b
        import cv2
        V = b.view()
        r = V.rectify(); disp = V.disparity()
        u, v = int(float(u)), int(float(v))
        w = disp[max(0, v - 5):v + 6, max(0, u - 5):u + 6]
        w = w[w > 4.5]
        how = "stereo"
        if h is not None:
            # a thing of known height on the table (a bottle cap 200 mm up, a flat thing 0 mm): where the line of sight
            # meets that plane. The stereo depth on this table is off by centimetres (glare, clear plastic).
            pa = V.rect_to_P(np.array([float(u)]), np.array([float(v)]), np.array([20.0]))[0]
            pb = V.rect_to_P(np.array([float(u)]), np.array([float(v)]), np.array([60.0]))[0]
            k = (b.table_z() + float(h) / 1000.0 - pa[2]) / (pb[2] - pa[2])
            # 2026-11-27: with the lift at the top the head is nearly level with the wall box (1.47 m): a line of sight that
            # rises or falls only a little gives a large |k| and was refused. What matters is where it lands: 0.25-6 m ahead.
            pk = pa + k * (pb - pa)
            if not (np.isfinite(k) and 0.25 < float(pk[0]) < 6.0 and abs(float(pk[1])) < 4.0):
                raise Fail(f"the line of sight through pixel ({u}, {v}) does not meet the plane {float(h):.0f} mm above the table")
            p, how = pa + k * (pb - pa), "the plane %.0f mm above the table top (no stereo)" % float(h)
        elif len(w) < 8:
            # nothing to match there (clear plastic, bare table): take the spot where the line of sight meets the table top
            pa = V.rect_to_P(np.array([float(u)]), np.array([float(v)]), np.array([20.0]))[0]
            pb = V.rect_to_P(np.array([float(u)]), np.array([float(v)]), np.array([60.0]))[0]
            k = (b.table_z() - pa[2]) / (pb[2] - pa[2])
            if not -10.5 < k < 1.45:
                raise Fail(f"no stereo depth at pixel ({u}, {v}) and the line of sight does not meet the table - choose a spot beside it")
            p, how = pa + k * (pb - pa), "NO STEREO DEPTH THERE - taken where the line of sight meets the table top"
        else:
            p = V.rect_to_P(np.array([float(u)]), np.array([float(v)]), np.array([float(np.median(w))]))[0]
        self.st["point"] = {"w": self.P2W(p[:2]).tolist(), "z_floor": float(p[2] + L.PELVIS_Z0 + b.lift_now / 1000.0),
                            "stereo": how == "stereo", "odom": list(b.state()["odom"][:3]), "t": time.time()}
        if tag == "cup":                                    # point U V H cup: the middle of the pen holder's opening, kept for `into HAND cup`
            self.st["cup"] = dict(self.st["point"])
        else:
            self.st["points"] = (self.st.get("points") or [])[-1:] + [self.st["point"]]
        print("  point by", how, flush=True)
        return "x %.3f y %+.3f z %+.3f (P) | %.2f m away | %.2f m above the floor" % (p[0], p[1], p[2], float(np.linalg.norm(p)), self.st["point"]["z_floor"])

    def view(self, p=None, y=None):
        b = self.b
        import cv2
        import mrsee
        clip = ""
        if p is not None:
            b.need_rec()
            b.head_to(float(p), float(y or 0.0))
            if not -0.09 <= float(p) <= 0.57:                 # head_to clips without a word; agents took `view 0.7 0` for a lower look three times (2026-11-30)
                clip = " | NOTE: the head pitch goes from -0.09 to 0.57 only - asked %.2f, this is the picture of view %.2f" % (float(p), float(np.clip(float(p), -0.09, 0.57)))
        V = b.view()
        r = V.rectify()
        img = mrsee.ticks(r["rl"])
        self._mark_tips(V, img)
        b.peek("view", img)
        return "picture view (pixel coordinates on the border; use point U V)" + clip

    def _mark_tips(self, V, img, target=None, tag="view"):
        """draw where the arm model says the fingertips are (green rings; red cross = an asked target) into a rectified
        left picture, and print the pixels: the eye can then check the arm against the camera (2026-11-20)"""
        import cv2
        b = self.b
        A = self.arms()
        for s_ in ("left", "right"):
            tp = A.tip(s_, b.q(s_))
            (uv,), (dep,) = V.rect_px(tp[None])
            if dep > 0.05 and 0 <= uv[0] < img.shape[1] and 0 <= uv[1] < img.shape[0]:
                cv2.circle(img, (int(uv[0]), int(uv[1])), 9, (0, 255, 0), 1)
                cv2.drawMarker(img, (int(uv[0]), int(uv[1])), (0, 255, 0), cv2.MARKER_CROSS, 5, 1)
                print("  %s: the model puts the %s fingertip at pixel (%d, %d) | P x %.3f y %+.3f, %.0f mm above the table" % (
                    tag, s_, uv[0], uv[1], tp[0], tp[1], (tp[2] - b.table_z()) * 1000), flush=True)
        if target is not None:
            (uv,), _ = V.rect_px(np.asarray(target, float)[None])
            cv2.drawMarker(img, (int(uv[0]), int(uv[1])), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 14, 1)
            print("  %s: the asked point is pixel (%d, %d)" % (tag, uv[0], uv[1]), flush=True)

    def floor(self, h=0.30):
        """top-down picture of the floor area around the front of the robot at height h (the rim of a waste bin)"""
        b = self.b
        import mrsee
        b.need_rec()
        b.head_to(0.55, 0.0)
        V = b.view()
        win = (-0.2, 1.8, -1.4, 1.4)
        img, valid = V.bev(float(h) - (L.PELVIS_Z0 + b.lift_now / 1000.0), win=win, res=0.004)
        for x in np.arange(0.0, 1.8, 0.5):
            for y in np.arange(-1.0, 1.01, 0.5):
                u, v = mrsee.xy_bev(x, y, win, 0.004)
                import cv2
                cv2.drawMarker(img, (int(u), int(v)), (0, 0, 255), cv2.MARKER_CROSS, 10, 1)
        b.peek("floor_top", mrsee.axes(img, win, 0.004))
        return "picture floor_top (plane %.2f m above the floor; things at other heights are displaced) - then bin X Y" % float(h)

    def press(self, *a):
        b = self.b
        b.need_rec()
        down = "down" in a                                  # press down onto something lying on the table (a remote's key)
        a = [float(v) for v in a if v != "down"]
        if len(a) >= 3:
            p = np.array(a[:3])
        elif self.st.get("point"):
            pt = self.st["point"]
            p = np.r_[self.W2P(pt["w"]), pt["z_floor"] - (L.PELVIS_Z0 + b.lift_now / 1000.0)]
        else:
            raise Fail("no point given and no point measured - view, point U V, then press")
        dv = np.array([0.0, 0.0, -1.0]) if down else mrarm.unit(a[3:6]) if len(a) >= 6 else np.array([1.0, 0.0, 0.0])
        zf = p[2] + L.PELVIS_Z0 + b.lift_now / 1000.0
        want = float(np.clip((zf - 0.10 - L.PELVIS_Z0) * 1000.0, 20.0, 820.0))      # the target about 10 cm above the pelvis
        if abs(p[2] - 0.10) > 0.22 and not down:
            b.note("调整升降去够按键", "目标离地 %.2f m" % zf)
            self.arms_home(); b.lift_to(want)
            p[2] = zf - (L.PELVIS_Z0 + b.lift_now / 1000.0)
        b.note("按一下", "指尖合拢，对准 x %.2f y %+.2f 离地 %.2f m，碰到就停" % (p[0], p[1], zf))
        b.gaze(p)
        A = mrarm.Arms(b.cal, None, None, b.waist)
        got = None
        for side in (["left", "right"] if p[1] >= 0 else ["right", "left"]):
            for Y in (np.cross([0, 0, 1.0], dv), np.array([0, 0, 1.0])):
                if np.linalg.norm(Y) < 0.3:
                    continue
                Y = mrarm.unit(Y)
                q0, i0 = A.ik(side, p - 0.07 * dv, dv, Y, A.seeds(side, p - 0.07 * dv, dv, Y, n=3) + [mrarm.INIT[side]], clear=0.0, pos_tol=0.008, ang_tol=10.0)
                if q0 is None:
                    why = i0; continue
                q1, i1 = A.ik(side, p + 0.02 * dv, dv, A.dex(side, q0)[:3, 1], [q0], clear=0.0, pos_tol=0.008, ang_tol=10.0,
                              fixed_sign=True, ref=q0, near=0.8)
                if q1 is None:
                    why = i1; continue
                got = (side, q0, q1); break
            if got:
                break
        if not got:
            raise Fail(f"cannot reach the point ({why}) - drive closer")
        side, q0, q1 = got
        b.set_grip(side, 0.5, T=0.3)
        self.go_arm(side, q0, A, speed=0.7)
        r = b.move(T=1.4, contact=0.05, **{side: q1})
        time.sleep(0.35)
        b.move(T=0.8, tol=0.1, **{side: q0})
        self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.8)
        return f"pressed | contact felt {r == 'contact'} | hand {side} | look at the picture to see whether it switched"

    # ---- the robot's own charger plug (2026-11-30, mrcharge.py)
    def charge(self, op=None, *a):
        self.b.need_rec()
        self.b.engage()
        import mrcharge
        return mrcharge.run(self, op, a)

    # ---- doors (first version, 2026-11-19: written without a door to try it on)
    def door(self, op=None, *a):
        b = self.b
        b.need_rec()
        nums = []
        for v in a:
            try:
                nums.append(float(v))
            except ValueError:
                pass
        if op in ("look", "face", "handle", "ready", "press", "open", "angle", "out", "sw", "swready", "swpress", "in", "leaf", "here", "fix", "rest", "close", "cpre", "cgrip", "cpull", "crel", "latch"):      # 2026-11-25: through the room's door from the corridor (mrdoor.py)
            import mrdoor
            return mrdoor.run(self, op, a)
        if op == "push":
            m = nums[0] if nums else 1.2
            b.note("推门", "双手合拢保持初始姿态，底盘慢速直行 %.1f m，用指尖把门顶过去" % m)
            self.arms_home()
            d = b.drive(m, v=0.08)
            self.leave()
            return "drove %+.2f m against the door | look at the picture" % d
        if op == "grab":
            pt = self.st.get("point")
            if not pt:
                raise Fail("point at the handle first: view, point U V")
            zf = pt["z_floor"]
            if abs((zf - (L.PELVIS_Z0 + b.lift_now / 1000.0)) - 0.10) > 0.22:
                self.arms_home()
                b.lift_to(float(np.clip((zf - 0.10 - L.PELVIS_Z0) * 1000.0, 20.0, 820.0)))
            p = np.r_[self.W2P(pt["w"]), zf - (L.PELVIS_Z0 + b.lift_now / 1000.0)]
            dv, Y = np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])        # fingers forward, jaws closing sideways
            b.note("抓门把手", "把手在 x %.2f y %+.2f 离地 %.2f m" % (p[0], p[1], zf))
            b.gaze(p)
            A = mrarm.Arms(b.cal, None, None, b.waist)
            hand = next((v for v in a if v in ("left", "right")), None)
            got, why = None, ""
            for side in ([hand] if hand else (["left", "right"] if p[1] >= 0 else ["right", "left"])):
                pa = p - 0.09 * dv
                q0, i0 = A.ik(side, pa, dv, Y, A.seeds(side, pa, dv, Y, n=3) + [mrarm.INIT[side]], clear=0.0, pos_tol=0.008, ang_tol=10.0)
                if q0 is None:
                    why = i0; continue
                Ya = A.dex(side, q0)[:3, 1]
                q1, i1 = A.ik(side, p + 0.035 * dv, dv, Ya, [q0], clear=0.0, pos_tol=0.008, ang_tol=10.0, fixed_sign=True, ref=q0, near=0.8)
                if q1 is None:
                    why = i1; continue
                got = (side, q0, q1); break
            if not got:
                raise Fail(f"cannot reach the handle ({why}) - goto closer, or the other hand")
            side, q0, q1 = got
            b.set_grip(side, L.reading_for(side, 60.0), T=0.5)
            self.go_arm(side, q0, A, speed=0.7)
            b.move(T=1.2, contact=0.06, **{side: q1})
            held, wmm, rd = b.close_on(side, squeeze=0.45)
            if not held:
                b.set_grip(side, L.reading_for(side, 60.0), T=0.4)
                b.move(T=0.9, tol=0.1, **{side: q0})
                b.to_init(sides=[side])
                raise Fail(f"jaws closed on nothing at the handle (reading {rd:.2f}) - view, point again")
            self.st["door"] = {"hand": side, "pulled": 0.0}
            return f"handle held | hand {side} | {wmm:.0f} mm thick"
        dr = self.st.get("door")
        if not dr:
            raise Fail("no handle is held - door grab first")
        side = dr["hand"]
        A = mrarm.Arms(b.cal, None, None, b.waist)
        q = b.q(side)
        T0 = A.dex(side, q)
        if op == "pull":
            m = nums[0] if nums else 0.30
            Wd = nums[1] if len(nums) > 1 else 0.75
            hs = 1.0 if "left" in a else -1.0 if "right" in a else 0.0           # hinge side as the robot sees it
            b.note("拉门", "抓着把手后退 %.2f m，手跟着门的弧线走（铰链在%s）" % (m, "左" if hs > 0 else "右" if hs < 0 else "未说明"))
            done, end, why = dr["pulled"], dr["pulled"] + m, ""
            lat = lambda s: Wd * (1.0 - math.sqrt(max(0.0, 1.0 - min(1.0, s / Wd) ** 2)))      # noqa: E731
            while done < end - 1e-6:
                s1 = min(done + 0.03, end)
                dy = hs * (lat(s1) - lat(done))
                if abs(dy) > 0.001:
                    q2, info = A.ik(side, A.tip(side, q) + np.array([0.0, dy, 0.0]), T0[:3, 0], T0[:3, 1], [q], clear=0.0, pos_tol=0.006,
                                    ang_tol=8.0, fixed_sign=True, ref=q, near=0.5)
                    if q2 is None:
                        why = f"the arm cannot follow the door any further ({info})"
                        break
                    b.move(T=0.4, tol=0.12, **{side: q2}); q = q2
                b.drive(-(s1 - done), v=0.04)
                done = s1
                if not b.still_held(side):
                    why = "the handle slipped out of the jaws"
                    break
            dr["pulled"] = done
            self.leave()
            return "pulled %.2f m in all%s" % (done, (" | STOPPED: " + why) if why else "")
        if op == "release":
            b.set_grip(side, L.reading_for(side, 60.0), T=0.4, wait=0.3)
            q2, _ = A.ik(side, A.tip(side, q) - 0.10 * T0[:3, 0], T0[:3, 0], T0[:3, 1], [q], clear=0.0, pos_tol=0.01, ang_tol=10.0,
                         fixed_sign=True, ref=q, near=0.8)
            if q2 is not None:
                b.move(T=0.9, tol=0.1, **{side: q2})
            self.st.pop("door", None)
            self.go_arm(side, np.array(mrarm.INIT[side]), A, speed=0.8)
            b.set_grip(side, 0.5, T=0.4)
            return "handle released"
        raise Fail("door push [M] | door grab | door pull M [left|right] [W] | door release")

    def home(self):
        self.b.need_rec()
        self.arms_home()
        return "arms at INIT"

    def park(self, back=0.25):
        b = self.b
        if not b.state()["active"]:
            return "already released"
        b.need_rec()
        held = [s for s in ("left", "right") if self.st["hold"].get(s) and b.still_held(s)]
        if held:
            raise Fail(f"{held} hand still holds something - drop or place it first")
        b.note("收工：后退，双臂放下", "")
        if not b.arms_hanging():                            # arms already down (after a search): nothing to raise
            self.arms_home()
            if float(back) > 0.01:
                b.drive(-float(back))
        if not b.dry:
            b.head_front()
            b.c.release(); time.sleep(0.5)
        self.st["docked"] = False
        return "released: active %s" % b.state()["active"]


def main():
    if not ARGV or ARGV[0] in ("-h", "help"):
        print(__doc__); return 0
    verb, a = ARGV[0], ARGV[1:]
    t = Task()
    if verb not in VERBS:
        print(f"{verb.upper()} FAILED: unknown verb"); return 2
    fn = getattr(t, verb)

    def go():
        try:
            out = fn(*a)
            if verb in ("pick", "align", "press", "stand", "door") and t.st.get("patrol") and "already straight" not in str(out):
                t.st["patrol"]["acts"] += 1
            return out
        finally:
            if verb not in ("view", "point", "status", "todo", "bin", "mark", "here", "wall", "stops", "nogo") and not (verb in ("pick", "handover") and (t.st.get("side_pre") or t.st.get("cap_pre") or t.st.get("pp_pre"))) and not t.st.get("into_wait"):   # waiting at a pre-grasp pose: the head stays on the bottle
                try:                                        # the head stays turned only between a `view` and its `point`s
                    t.b.head_front()
                except Exception:  # noqa: BLE001
                    pass
            t.b.save()
            if verb not in ("status", "scan", "patrol", "todo", "inspect", "view", "point", "bin", "floor", "site", "search", "survey", "wall", "stops", "nogo") and not t.b.dry:
                t.b.peek("head", src="head")
    return L.run(verb, go, a)


if __name__ == "__main__":
    sys.exit(main())
