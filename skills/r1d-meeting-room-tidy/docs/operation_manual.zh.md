# 操作手册

[English](operation_manual.md) | 中文

## 1. 环境

| 在哪 | 什么 | 说明 |
|---|---|---|
| 机器人电脑（NX，Jetson Orin NX） | 厂商环境 `$R1_NX_ENV_SH`（可选；留空表示 NX 环境已经就绪） | 只在设了的时候每条命令前 source；提供 `unitree_sdk2py`、相机栈、numpy / scipy / cv2 |
| NX | 控制器 `src/r1ctl_ff.py` | 实时控制进程，占有电机，监听 `127.0.0.1:7777`；`mr.sh ctl` 启动（tmux 会话 `ctl`，日志 `$R1_NX_CTL_HOME/log/`）。**只能有一个** |
| NX | 相机快照服务（不在本包；腕部图和录制状态要用） | `$R1_NX_POV_URL`（默认 `http://127.0.0.1:8099`）：抓取用的原图 `/snap/wrist_left_raw.jpg` / `/snap/wrist_right_raw.jpg`（`pick`、`into`、`charge` 每次夹取都取）、`way_ahead` / `way_out` / `way2_ahead` / `way2_out` / `door_down` / `door_push` / `door_pushed` / `door_swept` / `door_grip` / `door_pull` / `door_latch` / `sw_deep` / `head` 这几张图用的头部快照 `/snap/head.jpg`，以及 `/rec/status`。`view` 那张图和 `point` / `scan` 的测量**不**从它取，是从头部原始流算出来的（下一行）。这三条会向这项服务要的是录制状态（`/rec/status`，经 `mrlib.need_rec()`）：`scan` 每次都问，`view` 带角度时问；不带参数的 `view` 和 `point` 从不问。取不到图只报一行（`peek failed …` / `wrist picture failed: …`），动词照常往下走。没在录时会动的动词拒绝（`mr.sh rec-start 名字` / `rec-status` / `rec-stop` 在它上面开录、看、停） |
| NX | 头部相机流和雷达 | 头部双目以 RTP/JPEG 发在 UDP 5004（左）和 5005（右）：`src/cams.py` 用 `gst-launch-1.0`（GStreamer，插件 `rtpjpegdepay`、`jpegparse`、`multifilesink`）读进 `/dev/shm`；Livox Mid-360 的点云和 IMU 在 UDP 56301 / 56401（`src/livox_cap.py`）。`preflight` 不查这几样。**没有头部流**：必须看清桌面或屋子的动词报 `head left: no raw frames on UDP 5004`——`view` `point` `scan` `search` `inspect` `check` `floor` `site auto`，`door` 的 `handle` 和 `sw`，以及最后一步要 `scan` 看桌面的 `patrol` `shift` `around` `back`。**什么时候看**：第一条 `patrol` 只看不动；之后的每一条 `patrol`，以及 `shift` / `around` / `back`，都是先动底盘、**动完之后**才看。看不成**不等于底盘没动**：结果行是 `SHIFT FAILED: …` / `AROUND FAILED: …` / `BACK FAILED: …` / `PATROL FAILED: …`，而机器人已经站在新位置了（读 `status`、拍一张 `view`，不要原样重发）。`pick` `into` `gather` 把头部图放在 `try` 里拍，拍不到也照常往下走（`grasp picture failed: …` / `into picture failed: …` / `gather picture failed: …`），`door` 的 `ready` `press` `open` `swready` `swpress` `cpre` `crel` 也一样（`view failed: …`，腕部图 `wrist_pre` 仍然有）。**没有雷达**：`survey`、`here`（两种写法）、`squeeze`、`wall`、`into p` / `into box`（先量墙面）和要量的 `door` 动词——`look` `face` `ready` `press` `angle` `leaf` `here` `fix` `in` `sw` `swready` `cpre` `cpull` `crel` `latch` `close`——报 `mrmap: only 0 lidar points in … s - is the Livox streaming?`。**`door out` 和 `door out map` 是两回事**：`door out` 只按状态里存着的门洞几何和里程计开出去——不用地图、不扫雷达，两路流都不需要（结果行 `by the odometry`）；`door out map` 既要地图**也要雷达**——先在地图上做一次雷达定位，转向门洞之后再用雷达扫一遍出门的路，最好的一条线某一侧不足 30 mm 时在**开出去之前**拒绝（`not driving out: the best line through the doorway leaves … mm …`），雷达在这条线上看不到门洞也拒绝；开出去之后它在走廊里再用雷达量一次门洞，量不成也照常往下走（`NOT measured again from the corridor (…)`）。`go` 和 `mark` **不会**失败：它们打印 `lidar fix failed (…) - going on with the odometry`、`live look failed (…) - planning on the map alone` 或 `rear look failed (…)`，接着用里程计和存好的地图走，之后位置可能不准（用 `here` 重新找）。`stops` / `stops make` / `nogo` / `status` 只读存好的地图和状态；只动手臂或底盘的 `door` 动词（`open` `swpress` `cgrip` `rest` `out`）两路流都没有也不会失败 |
| NX | 脚本用到的命令行工具 | `tmux`（控制器的会话）、`python3`、`curl`、`pgrep`、`sha256sum`、`tar` |
| NX | 本包的代码 `$R1_NX_PKG`（默认 `~/r1d_tidy`） | `scripts/deploy.sh` 放上去 |
| NX | 运行时目录 `$R1_NX_MR_HOME`（默认 `~/mr`） | `data/`（地图、禁入区、姿态表）、`state.json`、`peek/`（每条命令留下的图）、`log.jsonl`（每条命令一行） |
| NX | 控制器的工作目录 `$R1_NX_CTL_HOME`（默认 `~/r1ctl`） | 控制器的运行文件（`rest_pose.json`）和日志；每条命令在这里启动 |
| 笔记本 | `scripts/mr.sh` 和它的助手 | 设置从 `<skill 根目录>/.env` 读；按网卡 MAC 认机器人，不按 SSH 主机密钥 |
| 笔记本 | `.env` 里可选的机器人一侧设置 | `R1CTL_IFACE`、`R1D_URDF`、`R1D_MODEL`、`R1D_SELF_DATA`、`R1D_FLOOR_CACHE`、`R1CTL_REST_FILE`、`R1D_POV_EVENTS`、`MR_NO_REC`：设了之后每条命令都会在 NX 上导出它们，`mr.sh ctl` 还会把它们写进控制器的会话。**路径：**以 `~/` 开头的值由 NX 上的 shell 展开成登录用户的主目录；其他路径必须写绝对路径，因为值是原样交给 Python 的（不展开 `$VAR`、不展开反引号）。文件缺了会怎样：`R1D_SELF_DATA/head_cam_robot.json` 没有或坏了——用出厂相机参数（坏了会打印 `head_cam_robot.json not used: …`）；`R1D_FLOOR_CACHE` 只在当场拟合地面失败时才读，没有——报 `mrmap: no floor plane in the lidar capture and no cached floor fit`，坏了——那个异常直接冒到动词上；`R1CTL_REST_FILE` 没有——不吭声，直接用内置的下垂姿态；坏了或数值超限——控制器日志里记一行 `rest_file_rejected`，改用内置的下垂姿态 |

## 2. 笔记本一侧的命令

| 命令 | 作用 |
|---|---|
| `bash scripts/mr.sh <动词> [参数…]` | 机器人动词（见第 3 节）。`MR_WHO=<名字>` 写在前面，日志里记谁发的 |
| `bash scripts/mr.sh dry <动词> [参数…]` | 空跑：不发动作，规划、可达、碰撞检查是真的。会往机器人上写场地文件的动词（`survey`、`here`、`stops make`、`scan`、`search`、带参数的 `nogo`）改为拒绝：`dry run (MR_DRY=1): <写什么> would write a file of the site on the robot - nothing was written`；只读不受影响 |
| `bash scripts/mr.sh keep 名字 [图名]` | 把 `peek/<图名，默认 view>.jpg` 另存到 `peek/keep/<月日>_<时分>_<名字>.jpg` |
| `bash scripts/mr.sh preflight` | 只读：控制器进程、故障、温度、电量、相机快照服务答不答（`SNAP ok`）、有没有在录（`REC ok`；`REC NOT RUNNING` / `REC UNKNOWN` 表示会动的动词会拒绝）、机器人上的代码和包里是否一致、地图在不在 |
| `bash scripts/mr.sh ctl` | 机器人上没有控制器进程时启动一个 |
| `bash scripts/mr.sh rec-start 名字` / `rec-status` / `rec-stop` | 相机快照服务（`$R1_NX_POV_URL`）上的录制：`rec-start` 在已经录着时拒绝再开一条；`rec-status` 打印录制状态、名字和各路画面；`rec-stop` 停掉这一条。没在录时会动的动词拒绝 |
| `bash scripts/mr.sh stop` | 紧急停，通过控制器（机器人上 127.0.0.1:7777）发两条命令：`stop` 结束正在跑的命令、底盘和升降清零，然后 `release` 把双臂驱动到自然下垂位（没有保护：不查故障、不后退、不做接触判停）之后停止流送——之后电机有没有断使能、手里的东西什么时候掉，这里都不核对；和其他命令一样往 `runs/cmd_live.log` 写一行（`safety.zh.md` 第 2 节） |
| `bash scripts/mr.sh stats` | 机器人日志里每类动词的次数、失败数、耗时 |
| `bash scripts/mr.sh pics` | 把机器人 `peek/` 里的图再拷一遍 |
| `bash scripts/mr.sh room` / `room use 名字` | 机器人上是哪份站点；把存着的那份换上去（地图、点位、禁入区）——要么整套换、要么一点不动；这份站点没有 `nogo.json` 时机器人上的禁入区会被删掉。**包里不带任何站点**：第一次用，先用 `room new 名字` 开一个自己的 |
| `bash scripts/mr.sh room new 名字` / `room save 名字` | `new`：开始一间还没建图的屋子（新目录里不需要有地图）；`save`：把机器人上现在这一份拷进 config/ 下的新目录。见 `references/mapping.zh.md` |
| `bash scripts/deploy.sh` | 把 `src/` 和 `config/` 放到机器人（旧的留成 `.bak_<时间>`）；录制期间拒绝（`RECORDING RUNS - not deploying`） |
| `bash scripts/mrd_start.sh [restart]` | 启动常驻连接（端口 8096）：命令和拷图共用一条 ssh |
| `bash scripts/mrf_start.sh [restart]` | 启动快速通道（端口 8094）：有 `runs/fast_on` 或 `MR_FAST=1` 时每条命令只起一个进程 |
| `bash scripts/watch_job.sh [分钟] [活名] [首条秒数]` | 派活之后盯着子 agent；它退出时说明原因（故障、停住、重复失败……） |

## 3. 机器人动词

机器人动词打印若干行过程，然后是**一行结果行，靠样子认**：行首是大写的动词名、一个空格、`DONE` 或 `FAILED`（`^动词 (DONE|FAILED)`），例如 `动词 DONE …` / `动词 FAILED: …`（`PICK DONE WAITING …` = 停在半路等你看图）。以两个空格开头的行是计划和实测数。它**不一定是输出的最后一行**：外层脚本可能在它后面再打印几行（把图拷回来之后：`pictures copied: N` / `pictures: …`；图没取回来时：`pictures NOT copied (…)`；快速通道 `scripts/mrf.py` 还有 `MRF ERROR …`）；`bash scripts/mr.sh help` 根本没有结果行（只打印动词清单）；命令在动词开始之前就失败——机器人连不上、包不在机器人上、连接断了、超时——也没有结果行，而是一段 Python traceback 或外层脚本报错（`mr.sh: …`、`STOP FAILED: …`、`MRF ERROR …`）。把最后一条形如 `动词 DONE` / `动词 FAILED` 的行当结果行；一条都没有，就不能从输出下任何结论：先读 `status` 再发别的。

下面这段是机器人一侧程序自带的说明（英文；`bash scripts/mr.sh help` 打印的是其中的动词表，从 `status` 那一行到 `park` 那一行，再补上 `view` 和 `charge` 两行），参数、范围和效果都在里面。它的第一行带着 2026-12-04 机器人侧说明里的启动命令，路径换成了本包的（`cd $R1D_CTL_HOME && python $R1D_PKG/src/d4run.py $R1D_PKG/src/mr.py VERB`）；本包是通过 `bash scripts/mr.sh VERB` 启动的，它在机器人上跑的是同一条命令（在控制器的工作目录里，带每个动词自己的超时）：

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

**包里不带任何站点**——没有地图文件，`config/` 下也没有站点；`src/mr.py` 自己还留着的是它自己的 `stops` / `stops make` 会建出来或会点名找的那些点位名（`n_mid`、`e_mid`、`w_mid`、`s_mid`、`<边>_pre`、`ne` / `nw` / `sw` / `se`、`bin_a` … `bin_d`，以及只报"还没存"的四个：`charge`、`bin_a`、`water`、`acbox`），任何屋子的坐标都没有。第一次用，`bash scripts/mr.sh room new 名字` 在机器人上开一个空站点；接着用卷尺量好桌高发 `site table_h M`（**要在第一次 `survey` 之前**，见 `references/mapping.zh.md`），然后 `survey new`、再到几个角上 `survey`，`stops` / `stops make`，干活要用的点位用 `mark` 起名，禁入区用 `nogo`，垃圾桶用 `bin` 登记，最后 `room save 名字` 存下来。`room use 名字` 把存着的站点放回去。

上面那段里有一行和代码不符：`stops make` **会覆盖同名的已存点位**（只有垃圾桶点位在已有时保留；规则见 `references/mapping.zh.md`）。"places marked by hand are left alone" 这句是 2026-12-04 机器人侧说明里的原话，这里照抄不改，因为上面那段就是那份说明的原文。

门和开关的动词在 `src/mrdoor.py` 开头也有一份（英文）：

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

关门那几条（`door in / here / fix / leaf / cpre / cgrip / cpull / crel`）怎么用写在 `references/jobs/door_close.zh.md`；开门在 `references/jobs/door_open.zh.md`，关灯在 `references/jobs/light.zh.md`。第一版动词 `door push` / `grab` / `pull` / `release`（从没在真机上跑过）和 `door close` 在上面的表里；`door close` 一条命令关完，作为一条命令从没在真机上跑过，门没关严时报 `NOT CLOSED`。

关门一侧还有两条在上面的表里没有自己的行（2026-12-04 的机器人侧说明里没列，只有 `src/mrdoor.py` 里写了；`door rest` 是 `door close` 给不干活那只手用的那一步）：

| 动词 | 作用 |
|---|---|
| `door rest left\|right` | 不干活的那只手臂放到自然下垂位（结果行 `left arm hangs` / `right arm hangs`）；那只手在把手上时拒绝，已经垂着时打印 `left arm already hangs`。 |
| `door latch [down MM] [back MM]` | 有一只手夹着把手时：把手往下压（`down`，默认要 150 mm，按 15 mm 一步）、底盘后退（`back`，默认 30 mm）、再把把手抬起来——给停在锁舌上的门扇用。没有手夹着把手时拒绝（`no hand holds the lever`）。结果行末尾是 `hand still on the lever: door crel`。 |

有两个动词在上面的表里没有自己的行（2026-12-04 的机器人侧说明里就没给它们写）：

| 动词 | 作用 |
|---|---|
| `view [俯仰] [偏航]` | 拍头部图 `peek/view.jpg`（边框上有像素刻度，`point U V` 用它）。不带参数时不动头、不发动作；带俯仰 / 偏航（弧度）时先转头，所以和其他会动的动词一样要先问录制。头的俯仰只能到 -0.09 到 0.57：超出部分被截掉，结果行里会说明（`NOTE: the head pitch goes from -0.09 to 0.57 only - asked …, this is the picture of view …`）。`front` 把头转回来。 |
| `charge …` | 充电草稿（`src/mrcharge.py`，它自己的说明在那个文件开头）：`charge over X Y H`、`nudge`、`lower`、`raise`、`jaw`、`away`、`px`、`left up\|down`、`waist`、`where`。真机上只跑过 `over` 和 `away`，其余都没跑过。 |

## 4. 结果行里要认的字

| 字 | 意思 |
|---|---|
| `WAITING` | 机器人停在半路（手在东西上方、门把手前）等你看图；下一条命令接着做 |
| `NOT HELD` / `NOT measured` / `edges not understood` | 命令跑完了，但没夹住 / 没量到 / 没看懂桌沿 |
| `NOT CLOSED` | `door close`（一条命令关完）跑完但门没关严：手还在把手上 / 把手前，结果行里写了下一条发什么 |
| `RECORDING NOT RUNNING` | 会动的动词什么都没发就被拒了：相机快照服务上没有在录（或它没应答） |
| `LOW MATCH` / `does NOT confirm` | 雷达定位匹配不到 90 %，位置不能信 |
| `STOPPED: SHUT` | 关门时被门框挡住停了（好的）；别的 `STOPPED: …` 是被别的东西挡住 |
| `kept back` | 有登记的东西挡着，靠桌停得远 |
| `not engaged` | 控制器没有接管机器人，什么都没动 |
| `MOTOR FAULT` / `STOPPED BY OPERATOR` | 电机故障 / 控制器收到了停止（也可能是接触检测或底层数据断了一下） |

## 5. 坐标和单位

- 长度用米、毫米（命令里带 `_MM` 的参数是毫米），角度用弧度（`turn DEG`、`go … DEG` 用度）。
- 桌面坐标：x = 腰轴往前，y = 往左（右为负）。`point` 存的是世界坐标，机器人挪动后仍有效。
- 地图坐标：机器人上的 `state.json` 里点位和地图共用的坐标系；`go X Y [朝向]` 用它。
- 头部图像素：`view` 存下的 `peek/view.jpg`，上边（列）和左边（行）有像素刻度；`point U V` 用它。
- 腕部图像素：`peek/wrist_pre.jpg`（1280×720），`pick go U V` 用它。
