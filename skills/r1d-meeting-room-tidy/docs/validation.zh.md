# 验证记录

[English](validation.md) | 中文

这一页写：场地要满足什么、这个 skill 在这样的场地里能做什么、已知有哪些限制、随包带的检查。

## 1. 场地要满足什么

| 项 | 要求 | 为什么 |
|---|---|---|
| 桌子 | 一张长桌、周围有椅子，椅子之间有底盘能站的空当。桌面高度用卷尺量，第一次 `survey` 之前用 `site table_h M` 设好 | 雷达只在那个高度附近的一条带里找桌面；`stops make` 按找到的桌子算点位 |
| 门 | 对开门，每扇约 0.87 m（门洞宽 1.3–2.2 m），往屋里开，右扇把手一压门就弹开 | 门的动词只按这一种门写的（`src/mrdoor.py` 的 `C_LEAF` / `C_R` 就是这种门的数） |
| 灯的开关 | 在走廊一侧、门框旁：两个翘板的面板，86 mm 见方，上半边是关 | 关灯的动词是两根手指各按一块翘板 |
| 遥控器的盒子 | 在墙上，开口朝上，盒口离地约 1.47 m，净深约 3 cm，盒子前有底盘能站到离墙 0.47–0.49 m 的地方 | 遥控器要贴着墙送进去、再往下放进盒口 |
| 垃圾桶 | 桶沿离地约 0.30 m，放在底盘能开到跟前的地方 | 瓶子从桶沿上方松手 |
| 水 | 一箱新水，放在底盘能站到的地方 | 先从上方捏瓶盖，再侧夹瓶身 |
| 地面 | 没有地图里没有的东西 | 场地按 `references/mapping.zh.md` 设了 `site map_only 1` 时（`site` 的结果行末尾 `map_only ON`），`go` 只按存好的地图找路，多出来的东西它不躲、不停 |
| 桌上的东西 | 笔、笔筒、册子、水瓶、遥控器，由人随手摆；没有手对付不了的东西 | 它们在哪、朝哪只看当场的图 |

一间屋子的场地按 `references/mapping.zh.md` 的"自己把图建出来"建一次，用 `room use <名字>` 放到机器人上。点位名由用的人起，程序自己在 `stops make` 里建出来的那些除外（`n_mid`、`e_mid`、`w_mid`、`s_mid`、`<边>_pre`、`ne` / `nw` / `sw` / `se`、`bin_a` … `bin_d`）。

## 2. 这个 skill 能做什么

| 活的种类 | 操作 | 怎么做的 |
|---|---|---|
| `door_open` | 开门进屋 | 雷达量门洞，机器人站正，左手压把手，右手顶门扇、底盘慢走，腰把门拨开 |
| `pen` | 从上方夹起桌上的笔，竖着放进笔筒 | 手停在笔上方，读腕部图，合爪，把笔拿到笔筒前，抬手腕把笔摆竖直，在筒口上方张爪 |
| `water` | 从纸箱取一瓶新水放到座位上 | 从上方捏瓶盖，换成侧夹瓶身，拿过去立着放下 |
| `remote` | 把遥控器放进墙上的盒子 | 顺着长边夹住，抬到盒口上方，往里送到贴墙，照图修左右，往下放进盒口，松手 |
| `brochure` | 把错开的宣传册推成一摞 | 两只张开的夹爪压在整堆外侧的桌面上往中间推；近端探出桌沿的，从桌沿外往里推回 |
| `bottle` | 把倒着的空瓶扔进垃圾桶 | 从上方横着夹住瓶身，手转成瓶口朝上，拿到桶前，先量桶，再松手 |
| `light` | 出门关灯 | 机器人走出门洞，在开关前站正，右手张开着抬到开关前，照腕部图对正，按下去 |
| `door_close` | 关门 | 左手夹住开着那扇门的把手，边后退边把门拉回来，拉到拉不动才松手 |
| 巡视 | 绕桌看、认活 | 在存好的点位拍照，下结论前要有一张那处在身前 1 m 以内的近图；下一件按远近自己选 |
| 走动 | 在点位之间走 | `go` 去存好的点位或地图坐标，按地图找路，每段之后用雷达定位；`here` 把机器人对回地图 |

每件活由一个子 agent 照 `references/jobs/<活>.zh.md` 的步骤做；成没成看图判断，不只看结果行。

## 3. 已知限制

**机器人**
- 手够得到桌沿往里约 25 cm、左右各约 30 cm；长桌的中间从哪边都够不到。伸手到指定点偏差 7–13 mm。
- 站着干活时控制器的朝向读数会自己漂（几度到几十度）；位置以雷达量的为准。
- 电机故障 512 只能断电重启。
- 紧挨椅子垂臂可能把手落进扶手、电机报故障；`down` 碰到东西会停。
- 掉到地上的东西机器人捡不了。
- 电池每小时掉 12–17 %；一趟整的运行以小时计。

**场地**
- 门和灯的动词只支持第 1 节那一种门和开关；单扇门、更宽的门扇、压了不弹开的门都要改代码。
- 门扇宽和把手位置是代码里的常数（`src/mrdoor.py` 的 `C_LEAF` / `C_R`），换屋子要改。墙上盒子的地图位置和盒口高度是场地设置，不是常数：`site wall_box X Y RIM`（盒子开口的地图坐标，米；盒口离地高度，米），随场地一起存（`site` 打印 `wall_box map x … y …, rim … m`，没设时打印 `wall_box not set`）；没设时 `into 手 box` 拒绝并说明。
- `go` 只按存好的地图找路：地图里没有的障碍它不躲。
- 屋子重新摆过要重新 `survey`。

**软件**
- 机器人侧任务代码和作业步骤在 2026-12-04 的整趟（`whole_1204_1749`）里在 R1-D 会议室跑过；文件和改动见 `docs/script_inventory.zh.md`。那一趟跑的是 2026-12-04 当时的代码。包内 `src/` 与它的差别是：路径、点名了笔记本文件或房间号的注释，以及检查里查出的毛病——2026-12-18 修掉了（`go` 先查参数再动、`force` 与禁入区、空跑不写文件、`site wall_box`、不会漏掉的停止、`nogo.json` 读不出来算错），2026-12-21 又修了四处（`survey new` 先存新地图再丢旧场地、`scan` 只在要写文件的那条路上拒绝空跑、进站位前最后一段直行也查禁入区、`nogo.json` 里不是数的记录算读不出来）；两天的改动都按文件列在 `docs/script_inventory.zh.md` 里，第 4 节用离线检查覆盖这些修正。
- NX 上的相机快照服务（8099 端口，`R1_NX_POV_URL`）独立于本包：每次夹取的腕部图和 `door` 动词的图从它取，录制状态也从它取；`view`、`point`、`scan` 的图取自头部原始流，不是从这项服务取，但 `scan` 和带角度的 `view` 会向这项服务问录制状态（`need_rec()`，`src/mr.py` 的 `scan` / `view`；不带参数的 `view` 和 `point` 不问）。`mrlib.need_rec()` 让会动的动词在没录制时拒绝（`RECORDING NOT RUNNING - refusing to move the robot`，动词本身什么都不发；服务连不上报 `RECORDING NOT RUNNING - dashboard not reachable (…)`）。机器人一侧设 `MR_NO_REC=1` 或 `MR_DRY=1` 时跳过这个检查。`bash scripts/mr.sh rec-start <名字>` / `rec-status` / `rec-stop` 在那项服务上开录、看、停。
- 闸是按动词设的，不是每条命令都设：48 个动词里 37 个在动之前调 `need_rec()`；不调的 11 个（`status` `todo` `bin` `point` `survey` `mark` `here` `thing` `wall` `stops` `nogo`）只读雷达、相机或状态文件，另外写状态。`view` 只在带角度时才问（不带角度的 `view` 拍照但不动头）。命令被拒之后，结尾的清理除了 `view` `point` `status` `todo` `bin` `mark` `here` `wall` `stops` `nogo` 这十个动词之外都会跑，仍可能把头转回正前方（只在头歪 0.08 rad 及以上、机器人已接管时才动）。
- 标定模型（`src/model.json`）、运动学模型（`src/r1d.urdf`，或 `R1D_URDF`）和 `src/` 里的常数是本包所依据的那台 R1-D 的数；换一台 R1-D 用那台自己的标定模型和运动学模型（`README.zh.md` 的"换一间屋子 / 换一台 R1-D"）。标定 URDF `src/models/r1d_calibrated.urdf` 只属于可选的重力前馈，控制器只在 `R1CTL_FF` 大于 0 时加载它。标定工具不在本包里。
- 慢：一趟里机器人真正在动的时间不到一半，其余是命令之间等模型；每条命令的固定开销约 2–5 秒。
- 依赖操作员在场和紧急停。

## 4. 离线检查（`python tests/run_all.py`）

不开相机、不起 DDS、不连机器人、不开套接字：

- 布局：包里的文件齐全（每个文件都在检查脚本的两张清单里，清单里的每个文件也都在），没有 `.env`，`config/` 下没有场地，也没有留下 `.ruff_cache` 和 `.lock`。**别的运行时目录不查**（`runs/`、`peek/`、`pics/`、`tests/` 下的 `.home` 目录、`__pycache__/`、`*.pyc`、`.deploy_*.tgz`）：它们在 `.gitignore` 里，从仓库检出或打包不会带上，检查自己运行时也会建出再删掉那个 `.home` 目录和 `__pycache__/`。打包或发布这个目录之前自己把它们清掉。
- 语法：全部 Python 文件能编译，全部 shell 脚本能解析。
- 导入：真正导入 11 个机器人侧模块（`mrlib`、`mrarm`、`mrsee`、`mrmap`、`mrnav`、`mrdoor`、`mrcharge`、`ev`、`r1model`、`kin`、`lidar_reg`），其中 `src/ev.py` 用的是真文件；控制器客户端、头部相机、selfcal 的 HTTP 帮手（`sc`：`/rec/status`、`/snap/<name>.jpg`）和雷达录制器用 `tests/offline/` 里的空跑替身。`r1ctl_ff.py`、`armff.py`、`d4run.py`、`temps.py` 只做语法解析：它们要厂商的 DDS 栈才能跑。
- 场地：跳过——包里不带场地（用 `room new` 和 `survey` 自己建一份）。
- 空跑：50 条命令在一组存下来的状态和图像上走一遍（48 个动词加 `help`，后者打印动词表，`door` 走了两次——`mr.sh` 能发的每个动词都走一遍，最后 17 个（2026-12-21 加）不带参数调用，见下）；那组不含地图和场地数据，规划、可达、碰撞检查是真的，不发动作，事件发送、selfcal 的 HTTP 帮手和雷达录制器都换成替身，所以不会往相机快照服务发任何东西，也不开套接字。**头是空跑唯一不模拟的东西**：`src/mrlib.py` 的 `head_to()` 和 `head_front()` 在 `MR_DRY=1` 下直接返回，真头停在原处，拍的图才和空跑所用的读数对得上；所以"计划依赖头已经转过去"的动词，空跑没有覆盖到。其中 17 条通过（走到 `DONE` 的 16 个动词加 `help`）；33 条按预期是拒绝而不是崩掉，结果也是拒绝：`stops` 和 `go`（那组里没有地图）、`approach` / `goto` / `back` / `press`（什么都没量、没有站位）、`check` / `stow`（手里没东西）、`align` / `stand`（上一次扫描里没有点或桌沿）、`charge`（没带子动词：用法那一行）、`door cpull`（没有手夹着把手）、`wall` 和 `door look`（空跑里没有雷达）、`scan` 和 `search`（它们会往机器人上写场地的文件：空跑拒绝，报 `dry run (MR_DRY=1): <写什么> would write a file of the site on the robot - nothing was written`；只读不受影响，所以不带参数的 `nogo` 照常列出禁入区），以及 2026-12-21 加的 17 个，每个都不带参数调用：`patrol` / `survey` / `here`（第一步就要写场地的文件）、`shift` / `around` / `bin` / `pick` / `place` / `into` / `squeeze` / `thing`（缺参数没有用法行，报的是分发器的那句 `TypeError`）、`hover` / `gather`（用法行）、`drop` / `near` / `grip` / `handover`（手里没东西、上次扫描里没有桌沿、机器人处于释放）。对这几个动词查的是包里最大的一块代码能不能干净地拒绝——一条结果行、退出码 1、没有 traceback、没有碰套接字——而不是它能不能把活干成：后者要真桌子、真东西。每条空跑必须正好以一行预期种类的结果行结束，没有 traceback，退出码也对（`DONE` 是 0，`FAILED` 是 1）；启动器在这个进程里挡住 `socket.socket`、`socket.create_connection`、`socket.getaddrinfo` 和 `socket.gethostbyname`（`socket.socket` 仍然是类，之后导入的模块照样可以继承它、对它做 isinstance），所以哪条代码路径要去碰网络会明着失败，而不是悄悄去连本机上的活服务；空跑不写场地的任何文件（`nogo probe …` 和 `survey new` 拒绝，原来的 `nogo.json` 逐字节不变；规划手臂动作的空跑在机器人的 data 目录下还没有姿态缓存时，仍可能写出 `src/mrarm.py` 和 `src/mrcharge.py` 的 `data/seeds_left_v1.npz` / `data/seeds_rear_right_v1.npz`——它们由标定模型算出，不来自场地，哪间屋子都一样）。**这些空跑共用 `tests/` 下同一个 `.home` 目录：同一时间只跑一份检查**（同一份包目录上再起一份，会先打印 `another copy of these checks is running on this package …` 然后在第一项检查之前停下；锁是操作系统对 `tests/` 下 `.lock` 文件的文件锁，第一份怎么结束它都会释放，跑完还会把这个文件删掉）。
- 路线：跳过——包里不带地图，规划不了任何路段。
- 引号：把机器人一侧设置写进 shell 命令的三处（`scripts/_nx_common.sh` 的 `r1_quote`、`scripts/mrf.py` 的 `_q`、`scripts/start_controller.sh` 的 `nq`）各给出 15 个值的写法，由 shell 求值后三处必须得到同一个值：以 `~/` 开头展开成主目录，shell 能展开的别的东西（`$VAR`、反引号、`;`、空格、`*`）一律不展开。然后再把三处写出的**完整命令头**（`r1_hdr`、`mrf.py` 的命令头、`start_controller.sh` 的 tmux 命令）逐个拿六项设置换成带恶意字符的值各生成一次、再六项一起换一次，由 shell 求值后每项设置必须原样拿回来（132 次求值）。**这一项没覆盖的：** 加引号只发生在命令头里；`mr.sh` / `mrf.py` / `deploy.sh` / `room.sh` 命令行里的包路径、`nx_get.py` 的远端模式、`mrd.py` 的网口名，到 2026-12-21 之前都是原样贴进机器人一侧 shell 的，现在走同一条引号规则（`docs/script_inventory.zh.md` 里 2026-12-21 那几行）——这几处没有离线检查，是对着脚本拼出来的文本手工核对的。**2026-12-21 起多查了机器人一侧的另一行：**快速通道列图那一行（`stat -c '%Y %s %n' "$R1D_MR_HOME"/peek/*.jpg`，在 `scripts/mrf.py` 里拼出来）拿一个名字里真带空格的目录跑一遍，列表里必须带着这个目录回来（目录加引号之前是带不回来的）。
- 检查脚本：`watch_job.sh` 读到电机故障会报出来，`RECORDING NOT RUNNING` 立刻报，`DOOR DONE NOT CLOSED` 算失败，两条一模一样的 `DOOR DONE … THE DOOR DID NOT OPEN` 算同一个失败出现两次，`stop | STOP DONE` 或 `stop | STOP FAILED` 立刻报，普通的看图不算失败。计数类的判据只读被盯的那个 agent 的行：总管自己量 15 次、自己同一命令失败两次都不会叫醒看护，给了活名时别的 agent 的行不计，故障行不管谁发的都报。

这些检查的范围以 `tests/check_package.py` 列的为准：它扫 `src` `scripts` `config` `tests` `docs` `references` `assets` 和顶层文档。
