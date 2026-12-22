# 脚本清单：每个文件从哪来、改了什么

[English](script_inventory.md) | 中文

这一页只讲包里每个文件的来历和改动。

**先说结论**：机器人一侧的文件就是 2026-12-04 整趟在 R1-D 会议室跑过的那份任务代码，只把路径改成通用的；笔记本一侧的 `scripts/` 是随包的入口层。改动如下。

包内 `src/` 是那一趟的代码：路径改成了通用的（有几个文件的说明里写了笔记本或看板的路径，措辞跟着改了一下），2026-12-18 和 2026-12-21 又修了检查里查出的毛病，所以 `src/mr.py`、`src/mrdoor.py`、`src/mrlib.py`、`src/mrsee.py`、`src/mrnav.py`、`src/reach.py`、`src/r1ctl_ff.py`、`src/d4run.py` 不再和那一趟的文件逐行相同——每一处改动都列在下面各行里。那一趟机器人一侧文件的快照只有四个任务文件（`mr.py`、`mrdoor.py`、`mrlib.py`、`mrmap.py`），不随包发，差异文件也不随包发。用 `diff` 对着它量，现在改动的行数（`<` 和 `>` 两种行加起来）是：`src/mr.py` 170、`src/mrdoor.py` 27、`src/mrlib.py` 16、`src/mrmap.py` 11。快照里没有的任务文件对着它们来源的工作目录量：`mrarm.py` 4、`mrsee.py` 8、`mrnav.py` 56、`reach.py` 4、`mrcharge.py` 6 行。

有六个文件来自工作目录而不是那份快照：`src/mrarm.py`、`src/mrsee.py`、`src/mrnav.py`、`src/reach.py`（任务代码；它们在工作目录里的文件时间是 2026-11-19 到 12-01，都在那趟之前；起初只改路径）、`src/mrcharge.py`（`charge` 背后的充电草稿，`src/mr.py` 要 import 它）和 `src/ev.py`（`src/mrlib.py` 要 import 的事件发送模块，在机器人上它放在 `~/r1d_pov/`）。`src/r1ctl_ff.py` 是那一趟机器人上装的 2026-11-25 版控制器。

## 机器人一侧：任务代码

| 包内文件 | 是什么 | 改了什么 |
|---|---|---|
| `src/mr.py` | 全部动词 | 48 个动词都在——`patrol` `todo` `search` `approach` `inspect` `align` `stand` `check` `press` `goto` `back` `around` `stow` `charge`——录制闸（动之前 `need_rec()`）、`site auto`、`scan X Y`、`nogo … here / off` 都在，`stops make` 仍然要 `charge` / `bin_a` / `water` / `acbox` 四个点位。到 2026-12-17 为止它和 2026-12-04 那一趟的文件逐行相同。**2026-12-18（对着那一趟改了 129 行，都列在这一行里；现在是 170 行，见这一行末尾的 2026-12-21）：**`go` 在第一次动作之前先查参数（点位名写错、`S<x>`、站位不在地图里、数字不是数，都不动直接 `GO FAILED`）；`go … force` 不再绕过禁入区（直线或目标碰到禁入区——按 0.34 m 放大——报 `GO FAILED: … would touch the keep-out area 名字 …`，`nogo.json` 读不出来报 `GO FAILED: keep-out areas unreadable: … | nothing was driven`）；带参数的 `nogo`、`survey`、`here`、`stops make`、`scan`、`search` 在 `MR_DRY=1` 下拒绝（`<动词> FAILED: dry run (MR_DRY=1): … would write a file of the site on the robot - nothing was written`），只读不受影响；`survey new` 只在新地图存好之后才丢掉原来的点位 / 垃圾桶 / 门洞 / 禁入区（建图失败时旧场地还在）；`into 手 box` 改用场地设置 `site wall_box X Y RIM`（`site` 新增的选项，存在状态里、`site` 会打印），不再用代码里的常数，没设时报 `INTO FAILED: no wall box stored for this site - set it with: site wall_box X Y RIM …`；`survey room` 的用法行不再印房间矩形。没有新增动词；`VERBS` 仍是 48 个，`need_rec()` 的调用一处没增没减。**2026-12-21（又改了 41 行）：**`survey new` **先**把新地图存进状态，**再**丢掉原来的点位 / 垃圾桶 / 门洞、把禁入区文件挪开（读不出来的 `nogo.json` 照样挪开；挪不动就报 `SURVEY FAILED: … delete that file by hand before driving`）——在那之前，禁入区文件读不出来时状态会带着旧坐标系存到新地图上；`scan` 只在要存 `scan_last.json` 的那条路上在 `MR_DRY=1` 下拒绝，所以雷达地图里认得桌子的地方 `patrol` / `back` / `shift` / `around` 不再每次空跑都失败（那条路不写场地的文件）；`go S<n>` 进站位前最后那一段直行也查禁入区，加不加 `force` 都查（`GO FAILED: the way in to station N would touch the keep-out area 名字 …`；禁入区文件读不出来报 `GO FAILED: … | the way in to station N was not driven`）；`force` 那条路上禁入区文件读不出来时的文案改成 `… | no route was driven (the robot only backed off / lowered its arms)`，这才符合实际发生的事；文件头不再写运行目录 `~/r1ctl` 和 `~/mr/mr.py`，改写 `$R1D_CTL_HOME` / `$R1D_PKG` |
| `src/mrdoor.py` | 门、开关 | 逻辑没改：代码和 2026-12-04 那一趟的文件逐行相同（改的 27 行全是注释、说明和那一行用法行，别的没有）；2026-12-18 只改了说明和注释里的数字（`door in` 深度 0.30、`cpull` 右手 64、`[shut]` 那一行、`swready … [left MM]` 的用法行，去掉房间号）；2026-12-21 把说明里 `door out map` 的余量改成每侧 3 cm（和 `OUT_NEED` 一致），并在最后那行用法行里补上代码里有的选项（`cpull [shut] [xt M] [step DEG]`、`cpre … [waist RAD] [nofix] [pinch|level|top]`、`cgrip … [thin]`、`latch [down MM] [back MM]`）。`door rest` / `close` / `latch` 和 `in` / `here` / `fix` / `leaf` / `cpre` / `cgrip` / `cpull` / `crel` 都在；门没关严时 `close_()` 打印 `NOT CLOSED: …`；`cpull` 带 `step` 和 `shut`（`door cpull -16 xt 0.40 shut`）。第一版的 `door push` / `grab` / `pull` / `release` 在 `src/mr.py` 里 |
| `src/mrlib.py` | 机器人对象：控制器、相机、状态 | 改了 16 行：运行时目录改 `$R1D_MR_HOME`（默认 `~/mr`），说明里那一行改成 `$R1D_CTL_HOME` / `$R1D_PKG`，去掉三条写死的模块目录。录制闸 `need_rec()` 和事件日志钩子（`from ev import ev, ev_flush`，带兜底）原样保留。**2026-12-18：**`MR_DRY=1` 下出了意外异常只打印那一行结果行、不再打 traceback（不是空跑时什么都没变）；空跑不计入耗时统计。**2026-12-21：**说明里桌面的高度改写成 0.339（`PELVIS_Z0`），和 `table_z()` 实际用的数一致（原来写的是 2026-11-20 之前的 0.315） |
| `src/mrmap.py` | 雷达建图和定位 | 只改路径（11 行）：模块目录改文件自己所在的目录，地面拟合缓存改 `$R1D_FLOOR_CACHE`（默认 `~/selfcal/data/lidar_floor.json`），数据 / 图 / 状态文件的位置走 `$R1D_MR_HOME` |
| `src/mrcharge.py` | `charge` 动词背后的充电草稿 | 从工作目录拷进来；改了 6 行：种子表改 `$R1D_MR_HOME/data/seeds_rear_right_v1.npz`，用法行补上 `waist RAD`，两条点了笔记本文件的注释改写。是草稿：真机只做过第一步（右手绕到身后、腕部相机拍到充电口），夹、拔、插都没上过机 |
| `src/ev.py` | 把 `mrlib.note()` 的进展事件发给相机快照服务 | 从工作目录拷进来（原来在 `~/r1d_pov/`）；目标地址是 `$R1D_POV_EVENTS`，默认 `$R1D_POV_URL/events`；说明里两处路径示例改成占位符 |
| `src/mrarm.py` | 逆解、碰撞检查、姿态表 | 只改路径：姿态表缓存改环境变量 |
| `src/mrsee.py` | 头部双目：桌沿、点、俯视图 | 相机内参文件改环境变量；注释里的机器人地址改成占位符。**2026-12-21：**说明里桌面的高度改写成 0.339（`PELVIS_Z0`），和模块实际用的数一致（原来写的是 2026-11-20 之前的 0.315） |
| `src/mrnav.py` | 找路 | 路径：数据目录改环境变量。**2026-12-18：**`nogo.json` 读不出来（JSON 不合法、不是列表、某条记录缺 `x0, y0, x1, y1`）现在报错，不再当成"没有禁入区"，所以 `go` 会失败，而不是不带禁入区去规划（文件不存在仍然算没有）；新增 `seg_hits_nogo()`（`go … force` 用）。**2026-12-21：**某条记录的 `x0` / `y0` / `x1` / `y1` 不是数也算读不出来（在那之前 `float()` 会在规划里抛异常，而 `go` 只接 `RuntimeError`：机器人都已经接管、后退了才打 traceback）。`plan()` 本身没改 |
| `src/reach.py` | 离线工具：打印"手从上方能夹到哪"的可达图 | 路径：去掉一条写死的模块目录。**2026-12-21：**桌面高度改用 0.339（`mrlib.PELVIS_Z0`），和机器人代码 2026-11-20 起用的数一致；用 0.315 时这个工具对着的是偏了 24 mm 的平面。`src/mr.py` 里的 `REACH_IN = 0.27` 是 2026-11-19 用 0.315 算出来的，所以现在打印的图可能和那个数不一样 |
| `src/d4run.py` | 让控制器收到的停止结束每条命令 | 改了 45 行：说明里把看板的停止按钮写成"操作员停止"。**2026-12-18：**停止也按控制器的 `stop_n` 计数来认（`state` 返回的事件列表只留最近五条，停止可能已经滑出那个窗口）；打印的行和 `STOPPED BY OPERATOR` 退出都没变；没有 `stop_n` 的老控制器照旧 |

## 机器人一侧：控制器、模型、标定

| 包内文件 | 是什么 | 改了什么 |
|---|---|---|
| `src/r1ctl_ff.py` | 实时控制器 | 序列号从说明里去掉；日志和 `rest_pose.json` 的位置改 `$R1D_CTL_HOME`；URDF 改成同目录的 `src/r1d.urdf`。底盘速度上限（0.50 m/s、0.70 rad/s）和起步缓升是那一趟用的 2026-11-25 版；电机故障时发给相机快照服务的事件走 `$R1D_POV_URL/events`（工作目录那份写死 `http://127.0.0.1:8099/events`）。文件顶部的说明按代码实际行为改过：`release` 先把双臂驱动到下垂位再停止流送，`stop` 期间夹爪保持指令，底层数据断超过 0.1 秒是冻结动作并继续流送（超过 1.5 秒才放开）。控制行为一行没改。**2026-12-18：**`state` 另外返回 `stop_n`，一个客户端要求保持的计数，不会被截断（`src/d4run.py` 用它） |
| `src/armff.py` | 控制器的手臂部分 | 说明里写明原版 URDF 就在本文件旁边；`STOCK_URDF` 从 `models/r1d.urdf` 改成 `src/r1d.urdf`（5 行） |
| `src/r1c.py` | 控制器客户端 | 没改 |
| `src/sc.py` | 通过厂商 SDK 读机器人状态 | 去掉两条写死的模块目录；标定数据目录和相机快照服务地址改环境变量；`rec_status()` 保留（录制闸 `mrlib.need_rec()` 要问它）；这个文件自己的事件日志钩子和没人调用的 `need_recording()` 没有带过来（钩子在 `src/mrlib.py` 和 `src/ev.py` 里；包内没有任何地方调 `need_recording()`） |
| `src/r1model.py` | 读标定模型 | 标定模型改成读同目录的 `src/model.json`（可用环境变量指定）；说明里的序列号去掉 |
| `src/cams.py` | 头部相机 | 头部相机内参文件改环境变量；注释里的地址改成占位符 |
| `src/kin.py` | 正解 | URDF 候选只剩环境变量和同目录的 `src/r1d.urdf` |
| `src/lidar_reg.py`、`src/livox_cap.py`、`src/temps.py` | 雷达采集和配准、电机温度 | 没改 |
| `src/model.json` | 一台机器人的标定模型 | 序列号改成"the calibrated robot"；标定求解结果的路径删掉 |
| `src/r1d.urdf` | Unitree `unitree_ros` | 没改，来源和许可见 `THIRD_PARTY_NOTICES.md` |
| `src/models/r1d_calibrated.urdf` | 同一个文件换成一台机器人的手臂惯量和关节动力学 | 没改；和官方 URDF 差 98 行（14 个手臂连杆的惯量、14 个手臂关节的 dynamics） |

## 站点

**包里不带任何站点**：没有地图、没有点位、没有禁入区，也没有模板——任何屋子的坐标都没有。代码自己还留着的，是它自己的 `stops` / `stops make` 会建出来或会点名找的那些点位名（`n_mid`、`e_mid`、`w_mid`、`s_mid`、`<边>_pre`、`ne` / `nw` / `sw` / `se`、`bin_a` … `bin_d`；报"还没存"的是 `charge`、`bin_a`、`water`、`acbox`）；其余的点位名都由你起。`config/` 是 `room save` 存你自己建的站点的地方，每个站点一个目录 `config/<名字>/`（`map.npz`、`map.json`、`state.json`，有禁入区的还有 `nogo.json`）。怎么建站点见 `references/mapping.zh.md`。

## 笔记本一侧：`scripts/`

| 包内文件 | 是什么 | 改了什么 |
|---|---|---|
| `scripts/mr.sh` | 唯一的命令入口 | 设置从 `.env` 读，不再写死笔记本路径和密码；机器人侧路径改环境变量；`push` 改成 `deploy.sh`；新增 `room`、`stop`；`rec-start` / `rec-status` / `rec-stop` 在相机快照服务（`$R1_NX_POV_URL`）上开录、看、停；`NO MAP` 的提示改成"用 `room new` 开一个自己的站点"；动词表是 `src/mr.py` 的 48 个动词（`help` 打印 `src/mr.py` 里从 `status` 那一行到 `park` 那一行，再补上那张表里没有的 `view` 和 `charge` 两行）；每个动词的超时是那一趟用的数（`patrol` 330 秒、`stand` 220 秒、`start` / `shift` / `around` / `goto` / `back` / `go` / `door` 260 秒、`scan` / `inspect` / `drop` 200 秒、其余 150 秒）；`stop` 和其他命令一样往 `runs/cmd_live.log` 写一行，失败也写。**2026-12-18：**`rec-start` 分得清"没在录 / 已在录 / 服务没答上"，最后一种情况不开录；`STOP DONE` 那一行只说控制器收到了 `stop` 和 `release`。**2026-12-21：**`dry` 拒绝不是"一个词"的动词（它原样进了机器人一侧的命令行；另一条分支的动词取自 case 列表，`mrf.py` 用同一个正则核对），两条分支里包路径都走 `r1_quote`——`.env` 里带空格、`;` 或 `$` 的路径原来是原样贴进 NX shell 跑的命令里的；`q` 改用参数替换给单引号转义（原来的 `sed` 写法会把它丢掉，`O'Brien` 到 NX shell 时成了没闭合的引号）；`rec-start` 只认 JSON 布尔 `false`（字符串 `"False"` 原来会放行）；`preflight` 印出 "CANNOT REACH THE ROBOT" 或 "CODE DIFFERS" 时退出 1 |
| `scripts/_nx_common.sh` | `.env` 和 SSH 助手 | 新写：`.env` 读取、SSH 登录、Python 运行方式；`r1_quote` 把机器人一侧设置写进 NX 头部时，以 `~/` 开头的部分留着让 shell 展开。**2026-12-21：**交给助手的环境里去掉了没用的 `R1_MASK_PW`（没有任何地方读它；`nx.py` 按长度遮盖长密码） |
| `scripts/nxs.sh` | 在机器人上跑脚本 | 登录、MAC 核对、运行方式改从 `.env` 读 |
| `scripts/nx.py` | SSH 连接 | MAC 和网口改从 `.env` 读；短密码不再全量遮盖 |
| `scripts/nx_get.py`、`scripts/nx_put.py` | 取文件 / 送文件 | 重写成共用 `nx.py` 的连接；参数顺序变了。**2026-12-21：**`nx_get.py` 给远端模式的目录部分加了引号（`ls -1 -- '<目录>'/<通配>`）：机器人一侧主目录里带空格、`;` 或 `$` 时原来是原样进了 NX shell；文件名部分仍是通配 |
| `scripts/mrd.py`、`scripts/mrd_start.sh` | 常驻连接 | 地址、MAC、目录改从 `.env` 读；不再写死默认密码。**2026-12-21：**机器人一侧主目录的 `~` 留给 NX shell 展开（`printf %s ~/…`，原来把 `~/mr` 整体加了引号，机器人回的是字面量 `~/mr`，默认设置下经这条常驻连接拷图一张也拷不到）；`R1_NX_IFACE` 进 shell 之前和 `nx.py` 一样先核对 |
| `scripts/mrf.py`、`scripts/mrf_start.sh` | 快速通道 | 同上；每个动词的超时表和"不拷图的动词"表与 `mr.sh` 里的一致；`_q` 和 `r1_quote` 一样给机器人一侧设置加引号（以 `~/` 开头留着让 shell 展开）。**2026-12-21：**机器人一侧列图那一行也给目录加了引号（`stat -c '%Y %s %n' "$R1D_MR_HOME"/peek/*.jpg`），和普通通道的 `nx_get.py` 一致：机器人主目录带空格时原来被 NX shell 拆开，列表是空的，图就悄悄拷不下来；`tests/check_package.py` 现在拿一个带空格的目录把这一行真跑一遍；`cmd_live.log` 那一行、busy 文件和标记现在写的是原始的 `MR_WHO`，和 `mr.sh` 写的一致（原来先净化一遍，于是带连字符、空格或中文的作业名在普通通道上认得到、在快速通道上认不到） |
| `scripts/deploy.sh` | 把 `src/` 和 `config/` 放到机器人 | 新写 |
| `scripts/room.sh` | 机器人上是哪份站点；开一个站点、存一份、放回去 | 新写 |
| `scripts/start_controller.sh` | 在机器人上启动控制器 | 控制器文件改用包内的 `src/r1ctl_ff.py`；`$R1D_CTL_HOME` 和 `$R1D_POV_URL` 也写进 tmux 命令里，因为控制器自己会读这两个（静止姿态 / 日志、电机故障事件），而已经跑着的 tmux 服务器用的是它启动时的那份环境；`nq` 和 `r1_quote` 一样给机器人一侧设置加引号（以 `~/` 开头留着让 shell 展开） |
| `scripts/watch_job.sh` | 派活之后盯子 agent | 只改路径（`runs/` 目录是本包自己的）；结果行的判据是那一趟用的：`RECORDING NOT RUNNING` 立刻叫醒总管，`NOT CLOSED` 算失败。**2026-12-18：**两条一模一样的 `DOOR DONE … THE DOOR DID NOT OPEN` 算同一个失败出现两次，`stop | STOP DONE` 或 `stop | STOP FAILED` 立刻叫醒总管。**2026-12-21：**三条计数判据（同样的命令失败两次、三次失败、量得太多）原来把总管自己发的命令也算进去，总管自己量 15 次 `point` 就会把看护叫醒，还会顶掉"子 agent 没发第一条命令"；现在只数被盯的那个 agent 的行，故障 / 停止 / 没结果行仍是谁发的都认；`seen()` 比较标记文件名之前先按 `mr.sh` 同样的规则净化 `MR_WHO`（带连字符、空格或中文的作业名——正是实际用的那种——原来永远比不中，`keep` / `dry` 这类不写日志行的调用就等于没被看见，会误报"没发第一条命令"或"quiet"） |

## 文档和测试

| 包内文件 | 是什么 | 改了什么 |
|---|---|---|
| docs/operation_manual(.zh).md、docs/architecture(.zh).md、docs/validation(.zh).md、docs/script_inventory(.zh).md | 环境、分层、结果、这一页 | 动词表由 `src/mr.py` / `src/mrdoor.py` 自带的说明生成 |
| `references/*` | 各件活的步骤、规矩、总管页、建图 | 路径和命令名改成包内的；建图那一页讲的是怎么建一个自己的站点 |
| `tests/` | 离线检查 | `check_package.py`（布局、密钥、语法、导入、引号、空跑、空跑不写文件、检查脚本；同一份包上同一时间只跑一份，见 `docs/validation.zh.md`）、`dry.sh`（**2026-12-21：**退出码改成空跑本身的，不再是 `grep` 的——它收尾的那条管道原来会把崩掉的 Python 变成退出 0；另外它把调用者环境里的机器人侧设置清掉，调用者若已导出 `R1D_MR_HOME` / `R1D_MODEL` …，空跑就不会再去读写真实场地目录；并且把 `R1D_MR_HOME` 设成沙箱——`src/mrlib.py` 否则退回 `~/mr`，而原生 Windows 的 Python 从 `USERPROFILE` 而不是 `HOME` 取 `~`；`check_package.py` 自己的空跑也这样做，并且把 2026-12-21 之前从没走过的 17 个 `mr.sh` 动词（`pick`、`drop`、`place`、`into`、`gather`、`grip`、`handover` 等）逐个不带参数走一遍，每个都必须干净地拒绝）、空跑替身 `tests/offline/r1c.py`、`tests/offline/cams.py`、`tests/offline/ev.py`、`tests/offline/sc.py`、`tests/offline/livox_cap.py`（控制器客户端、头部相机、事件发送器、selfcal 的 HTTP 帮手、雷达录制器——它们让空跑不会往相机快照服务发东西、也不会绑 UDP 套接字）、一组存下来的状态和图像 |

## 外部组件和包的范围

1. NX 上的相机快照服务（默认端口 8099，`R1_NX_POV_URL`）不在包里；每次夹取的腕部图、`door` 动词的图、动词动之前 `mrlib.need_rec()` 问的录制状态都从它取。`view`、`point`、`scan` 的图取自头部原始流，不是从这项服务取；`scan` 和带角度的 `view` 动手前要向它问录制状态，不带参数的 `view` 和 `point` 不问。
2. 包里不带站点：要在屋子里跑，先照 `references/mapping.zh.md` 把那个屋子的站点建出来、把点位起好名。
