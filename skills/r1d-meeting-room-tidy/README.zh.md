# R1-D 整理会议室

[English](README.md) | 中文

一台 Unitree R1-D 自己整理一间会议室。入口只有一句"整理会议室"，之后都由 agent 看图决定：桌上有什么、先做哪件、站哪、怎么走、做几件、什么时候收尾。本包不规定路线、不规定顺序、不规定点位名（程序自己的 `stops make` 按地图算出来的站位会自己起名，这几个不算）：一间屋子第一次用时先把场地图建出来（见 `references/mapping.zh.md`），其余点位由用的人自己起名。

**循环**：看全屋 → 认活 → 选最近的 / 最挡路的那件先做 → 做完在原地再看 → 没有活了收尾：出门、关灯、关门、`park`。

大模型 agent 通过 `scripts/mr.sh` 一条命令一条命令地驱动机器人。总管会话看图认活、选下一件，派给一个子 agent；子 agent 照 `references/jobs/` 里那类活的步骤做。运动、碰撞检查、定位在代码里；需要看图判断的（东西在哪、夹没夹住、放进去了没有）留给 agent。

| 活的种类 | 做什么 |
|---|---|
| `door_open` | 推开门进屋 |
| `pen` | 把桌上平放的笔放进笔筒 |
| `water` | 从纸箱取一瓶新水放到缺水的座位 |
| `remote` | 把空调遥控器放进墙上的盒子 |
| `brochure` | 把错开的宣传册推成一摞 |
| `bottle` | 把倒着的空瓶扔进垃圾桶 |
| `light` | 出门关灯 |
| `door_close` | 关门 |

一间屋子里有哪几样，看图认：看见什么做什么，没有的不做。

## 演示

[assets/demo_meeting_room_r1d.mp4](../../assets/demo_meeting_room_r1d.mp4)（4 分 30 秒，1280×720，60 帧）。一趟录下来的运行，从手持跟拍剪成：等待剪掉、机位差摊成平移、有动作的片段一帧不跳，倍速标在右下角。预览图 [assets/preview_meeting_room_r1d.webp](../../assets/preview_meeting_room_r1d.webp)。

**这两个文件不在本 skill 目录里**：它们在仓库的 `assets/` 目录下，本目录往上两级（`../../assets/`；视频 27 MB）。单独发布这个包时，把它们拷到 skill 旁边，或改掉这两个链接。

## 硬件和软件

**机器人**
- Unitree R1-D（轮式底盘、升降、腰、两条 7 自由度手臂）、两只 Dex1 夹爪、头部双目相机、两只腕部相机。底盘能前进、后退、原地转，不能横移。
- 机载电脑：Jetson Orin NX（"NX"）。控制器、感知和相机快照服务都跑在 NX 上。**需要一个相机快照服务**（默认端口 8099，`R1_NX_POV_URL`；不在本包里）：每次夹取的腕部图和 `door` 动词的图都从它取，没有它抓取和开门做不了。`view`、`point`、`scan` 的图取自头部原始流，不是从这项服务取（那路流 `preflight` 不查；下一行），但 `scan` 和带角度的 `view` 动手之前要向这项服务问录制状态（`need_rec()`）——不带参数的 `view` 和 `point` 不问。它也提供录制状态（`/rec/status`）；没在录时会动的动词拒绝（`bash scripts/mr.sh rec-start <名字>` 开录）。
- NX 上还要有头部相机的原始流（RTP/JPEG，UDP 5004 / 5005，用 `gst-launch-1.0` 读进 `/dev/shm`）、Livox Mid-360 的点云和 IMU（UDP 56301 / 56401），以及 `tmux`、`python3`、`curl`、`pgrep`、`sha256sum`、`tar`。`mr.sh preflight` 不查这几样；缺哪一样会报什么，见 `docs/operation_manual.zh.md` 第 1 节。
- 上身（腰、手臂、头、夹爪）走 `rt/lowcmd`，底盘和升降走 `rt/cmd_vel`；`arm_sdk` 在这台机器上无效。控制器用 `unitree_sdk2py`。
- 标定模型（`src/model.json`）、运动学模型（`src/r1d.urdf`，或 `R1D_URDF`）和 `src/` 里的常数是本包所依据的那台机器的数；换一台 R1-D 用那台自己的标定模型和 URDF，见"换一间屋子 / 换一台 R1-D"。标定 URDF `src/models/r1d_calibrated.urdf` 只属于可选的重力前馈。

**操作员一侧**
- 一台能 ssh 到 NX 的笔记本和一个 bash。
- 一个能跑终端命令、能看图的 agent。

**场地：典型会议室要满足什么**
- 一张长桌（本包所依据的那间屋子是两张桌子拼成的 4.02 × 1.22 m），周围有椅子，椅子之间有底盘能站的空当。
- 对开门：每扇约 0.87 m（门洞宽 1.3–2.2 m），往屋里开，右扇的把手一压门就弹开。门和灯的动词只支持这种门。
- 走廊一侧、门框旁边有灯的开关：两个翘板的面板（86 mm 见方），上半边是关。
- 墙上有放空调遥控器的盒子，开口朝上，盒口离地约 1.47 m，净深约 3 cm。
- 垃圾桶（桶沿离地约 0.30 m）和一箱新水，都放在机器人能开到跟前的地方。
- 桌面高度能用卷尺量出来（`site table_h M`，第一次 `survey` 之前设）。
- 地面和桌上没有地图里没有的东西：机器人只避开地图里有的。

桌上的东西（笔、笔筒、册子、水瓶、遥控器）由人随手摆，每次位置都不同；它们在哪只看当场的图。

## 换一间屋子 / 换一台 R1-D

**换一间屋子。** 本包不带任何场地：没有地图、没有点位、没有禁入区。换自己的屋子，按 `references/mapping.zh.md` 的"自己把图建出来"建一份场地：

1. `bash scripts/mr.sh room new <名字>`——开一份新场地，把机器人上原来的地图、禁入区、状态挪开。
2. `site table_h M`——桌面离地高度（米），卷尺量，**在第一次 `survey` 之前设**（雷达只在这个高度附近的一条带里找桌面，桌高不对地图里就"没有桌子"，`stops make` 直接失败）。
3. 站在能看见整张桌子的地方 `survey new` 一次，再开到四个桌角外、两条长边中间各 `survey` 一次。
4. `stops make`——按地图里的桌子算出站位并存下来（四条桌边中点、椅子之间口子前的点、四个桌角外观测点、雷达看到的垃圾桶前）。**同名已存点位会被它覆盖**（垃圾桶点位例外：那个名字还没有时才写），所以先跑它再手存点位，或者用地图不会产生的名字（`references/mapping.zh.md`）。
5. `mark <名字>`——一趟运行要用而 `stops make` 不产出的点位：每个座位左右两边、水箱前、墙上盒子前、门内、门外、待命点。**名字由你起**，agent 用你存的名字。只有一处例外：`stops` / `stops make` 会点名找本包所依据那间屋子的四个点位名（`charge`、`bin_a`、`water`、`acbox`），缺哪个就打印 `NOT SAVED YET: …`——这四个名字写死在 `src/mr.py` 里，不拒绝任何东西，不用它们的屋子忽略那一行即可；`bin_a` 是 `stops make` 能自己建出的那一个（`references/mapping.zh.md`）。
6. `nogo <名字> X0 Y0 X1 Y1`——`go` 不能进、不能穿过的矩形（楼梯间、别的房间）；没有禁入区就不加。
7. 到桶前 `bin X Y [H]`；屋里有放遥控器的墙上盒子时发 `site wall_box X Y RIM`（盒子开口的地图坐标，米；盒口离地高度，米；没设时 `into 手 box` 拒绝）；再 `bash scripts/mr.sh room save <名字>` 存盘；`room use <名字>` 把存好的场地放回机器人（它读的是机器人上那份，所以 `room save` 之后要再跑一次 `bash scripts/deploy.sh`）。

新场地还要把代码里的场地常数（`src/mrdoor.py` 的门扇和把手、`stops` 点名要的几个点位名）和 `references/` 里的场地数按它重写，清单在 `references/mapping.zh.md`。

**换一台 R1-D。** 下面这些数来自本包所依据的那台机器；换机器时换成那台自己的值：

| 是什么 | 在哪 | 影响什么 |
|---|---|---|
| 标定模型 | `src/model.json`（`src/r1model.py` 读）、运动学模型 `src/r1d.urdf`（换一份用 `R1D_URDF`） | 每一次伸手、落点、腕部图对中 |
| 可选重力前馈的连杆质量 | 标定 URDF `src/models/r1d_calibrated.urdf`（`src/armff.py` 读，`src/r1ctl_ff.py` 只在 `R1CTL_FF` 大于 0 时导入它；它是在另一台 R1 上拟合的） | `R1CTL_FF` 是 0（默认）时不影响任何东西：不改伸手，不改落点 |
| 夹爪读数 → 毫米 | `src/mrlib.py` 的 `GRIP_MM` | "held" 和各件活步骤里认的合爪宽度 |
| 升降 0 时骨盆离地 | `src/mrlib.py`、`src/mrsee.py` 的 `PELVIS_Z0` | 桌高、瓶盖高、桶沿高都靠它换算成升降和手臂高度 |
| 立体深度比例 | `src/mrsee.py` 的 `STEREO_K` | `point` 把像素换成桌面坐标 |
| 头部相机内参 | `src/cams.py`、`src/mrsee.py` 的 `HEAD_K` / `HEAD_D`，`src/cams.py` 的 `HEAD_BASELINE`（`$R1D_SELF_DATA` 下的 `head_cam_robot.json` 会替换 K 和 D） | 同上 |
| 网卡 | `eth10`（脚本用 `R1_NX_IFACE`，控制器用 `R1CTL_IFACE`） | 脚本和控制器要能找到机器人的 DDS 网络 |

`R1CTL_IFACE`、`R1D_URDF`、`R1D_MODEL`、`R1D_SELF_DATA`、`R1D_FLOOR_CACHE`、`R1CTL_REST_FILE`、`R1D_POV_EVENTS`、`MR_NO_REC` 是机器人一侧的设置：在 `.env` 里写（`.env.example` 里列了），每条命令都会在 NX 上导出它们，`mr.sh ctl` 会把它们传给控制器的会话。以 `~/` 开头的值由 NX 上的 shell 展开成登录用户的主目录；其他路径写绝对路径。

标定工具不在本包里。

## 快速开始

包里的机器人侧任务代码和作业步骤在 2026-12-04 的整趟（`whole_1204_1749`）里在一台 Unitree R1-D 的会议室跑过。包内 `src/` 是那一趟的代码：路径改成了通用的（运行时目录、模块引用改成环境变量或同目录），2026-12-18 又修了检查里查出的毛病。每个文件和改动见 `docs/script_inventory.zh.md`。

除了上面八类活，机器人还有那一趟的全部动词（48 个；`bash scripts/mr.sh help` 打印 `src/mr.py` 里从 `status` 那一行到 `park` 那一行的表，再补上那张表里没有的 `view` 和 `charge` 两行；说明在 `docs/operation_manual.zh.md`）：绕桌巡视（`patrol`）、找桌子（`search` / `approach`）、看房间（`inspect`）、看到但这里做不了的事记待办（`todo`）、充电草稿（`charge`），以及门的第一版动词（`door push` / `grab` / `pull` / `release`，从没在真机上跑过），和各件活在用的那些门动词并列；关门一侧还有 `door close`（一条命令关完）、`door rest`、`door latch`。

1. 读 [`safety.zh.md`](safety.zh.md)。
2. 在这个 skill 目录下：`python -m pip install -r requirements.txt`（机器人一侧用 NX 上的厂商环境，文件里有说明）。
3. 离线检查：`python tests/run_all.py`（要在**建 `.env` 之前**跑，见"离线检查"）。
4. 把 `.env.example` 拷成 `.env`，填机器人地址、用户、密码、网卡 MAC（脚本按 MAC 认机器）。`.env` 不入库。
5. `bash scripts/deploy.sh` 把 `src/` 和 `config/` 放到 NX 的 `~/r1d_tidy`；`bash scripts/mr.sh ctl` 启动控制器（只有一个实例；机器人上若已有控制器它会报"已在运行"而不换）。
6. 本包不带任何场地，第一次要自己建一份：`bash scripts/mr.sh room new <名字>` → 用卷尺量桌面高度，用 `site table_h M` 设进去 → 先 `survey new` 一次，再在别的位置各 `survey` 一次 → `stops`，再 `stops make` → 跑一趟要用的点位用 `mark <名字>` 存 → `site map_only 1` → `bash scripts/mr.sh room save <名字>` 存盘；`bash scripts/mr.sh room use <名字>` 把存好的场地放到机器人上。步骤在 `references/mapping.zh.md` 的"自己把图建出来"里。
7. 让 agent 读 [`SKILL.zh.md`](SKILL.zh.md)，然后说"整理会议室"。它按 `preflight` → `here` → `start` → 循环 → 收尾 → `park` 做。

机器人上还要有相机快照服务（默认端口 8099，`R1_NX_POV_URL`；本包不含），每次夹取的腕部图和 `door` 动词的图从它取；它也答 `/rec/status`：会动的动词发动作之前先问它在不在录，没在录就拒绝（`RECORDING NOT RUNNING - refusing to move the robot`）。`view`、`point`、`scan` 的图取自头部原始流、不是从这项服务取，但 `scan` 和带角度的 `view` 动手前要向它问录制状态；不带参数的 `view` 和 `point` 不问。48 个动词里 37 个会问；只读或只登记的 11 个（`status` `todo` `bin` `point` `survey` `mark` `here` `thing` `wall` `stops` `nogo`）不问，`view` 只在带角度时才问。第 7 步之前先 `bash scripts/mr.sh rec-start <名字>` 开录（`rec-status` 看、`rec-stop` 停；机器人一侧环境里设 `MR_NO_REC=1` 可以跳过这个检查，只在调试时用）。

一条命令长这样：

```bash
MR_WHO=pen1 bash scripts/mr.sh pick pp left 70 pen
```

## 目录

```
r1d-meeting-room-tidy/
├── README.md / README.zh.md
├── SKILL.md / SKILL.zh.md          给 agent 的流程
├── safety.md / safety.zh.md        这个 skill 的安全要求
├── .env.example                    机器人地址、用户、密码、MAC（占位符）
├── ruff.toml                       lint 设置（只开 pyflakes，保持原代码排版）
├── assets/                         三张参考图：两张是放在桌上的水瓶（操作员放的 / 机器人放的），一张是门关严
├── config/                         空的：`room save` 存你自己建的场地的地方，每个场地一个目录 `config/<名字>/`
├── docs/
│   ├── operation_manual(.zh).md    环境、服务、每个动词
│   ├── architecture(.zh).md        分层、状态文件、数据流
│   ├── validation(.zh).md          场地要满足什么、这个 skill 能做什么、已知限制
│   └── script_inventory(.zh).md    每个文件从哪来、改了什么
├── references/
│   ├── whole_run(.zh).md           总管跑一趟的那一页
│   ├── patrol(.zh).md              总管：看、认活、选、派活、盯着、核对
│   ├── base_rules(.zh).md          所有活都适用的规矩、点位、极限、通用失败
│   ├── subagent_rules(.zh).md      子 agent 的通用规矩和交回格式
│   ├── mapping(.zh).md             地图和点位：换回去、另存、建另一间屋子
│   ├── side_grasp(.zh).md          侧夹瓶身
│   ├── job_template(.zh).md        加一件新活的写法
│   ├── jobs/<活>(.zh).md           每一类活各自的步骤
│   └── briefs/<活>(.zh).md         每一类活各自的简报
├── scripts/                        笔记本一侧
│   ├── mr.sh                       唯一的命令入口（笔记本上跑）
│   ├── _nx_common.sh               .env 和 SSH 助手
│   ├── nxs.sh, nx.py, nx_get.py, nx_put.py    SSH：跑脚本、取文件、放文件
│   ├── mrd.py, mrd_start.sh        常驻连接（命令和拷图共用一条 ssh）
│   ├── mrf.py, mrf_start.sh        快速通道（一条命令只起一个进程）
│   ├── deploy.sh                   把 src/ 和 config/ 放到机器人
│   ├── room.sh                     哪份场地在机器人上；新场地、存一份、换回去
│   ├── start_controller.sh         在机器人上启动控制器
│   └── watch_job.sh                派活之后盯子 agent 的检查脚本
├── THIRD_PARTY_NOTICES.md          随包带的第三方文件（URDF）的来源和许可
├── src/                            机器人一侧的代码
│   ├── mr.py                       全部动词
│   ├── mrdoor.py                   门、开关
│   ├── mrcharge.py                 充电草稿（`charge` 动词）：右手绕到充电口上方
│   ├── mrlib.py                    机器人对象：控制器、相机、状态
│   ├── mrarm.py                    逆解、碰撞检查、姿态表
│   ├── mrsee.py                    头部双目：桌沿、点、俯视图
│   ├── mrmap.py, mrnav.py          雷达建图定位、找路
│   ├── r1c.py, d4run.py            控制器客户端；控制器被停时结束正在跑的命令
│   ├── r1ctl_ff.py, armff.py       实时控制器
│   ├── reach.py                    离线工具：打印"手从上方能夹到哪"的可达图（不被别的模块导入）
│   ├── sc.py, r1model.py, cams.py, kin.py, lidar_reg.py, livox_cap.py, temps.py
│   └── model.json, r1d.urdf, models/    本包所依据的那台机器的标定模型和 URDF
└── tests/
    ├── run_all.py, check_package.py    离线检查
    ├── dry.sh                          在笔记本上空跑动词（不碰机器人）
    ├── offline/                        空跑用的控制器、相机、事件发送器、HTTP 帮手、雷达替身
    └── cap0/                           空跑用的实拍状态和图像
```

## 离线检查

在这个 skill 目录下：

```bash
python tests/run_all.py            # 布局、密钥扫描、语法、导入、空跑、检查脚本（约 1 分钟）；场地和路线规划跳过：包里不带场地
python tests/run_all.py --quick    # 跳过空跑和路线规划
bash tests/dry.sh status           # 单独空跑一个动词（需要带 numpy / scipy / opencv 的 Python）；退出码就是空跑本身的（被拒的动词退出非 0）
```

**顺序：** `python tests/run_all.py` 要在**建 `.env` 之前**跑（快速开始第 3 步）——它的布局检查拒绝带 `.env` 的目录；`bash tests/dry.sh` 同样放在 `run_all.py` 之后。目录里已经有 `.env` 时，跑检查期间先把它挪出去。`tests/dry.sh` 的状态放在 `tests/` 下的 `.home` 目录里（在 `.gitignore` 里）；要打包或发布这个目录时，先把它删掉。

这些检查不开相机、不起 DDS、不连机器人；它们检查布局、密钥、语法、导入、空跑动词和 watcher。lint：`ruff.toml` 只开 pyflakes（未定义的名字、未用的导入），不改排版。

## 限制

- **NX 上的相机快照服务（默认端口 8099，`R1_NX_POV_URL`）独立于本包**；每次夹取的腕部图和 `door` 动词的图从它取，会动的动词发动作前查的录制状态也从它取（48 个动词里 37 个会查；只读或只登记的 11 个见 `safety.zh.md`）；`view`、`point`、`scan` 的图取自头部原始流，不是从这项服务取；`scan` 和带角度的 `view` 动手前要向它问录制状态，不带参数的 `view` 和 `point` 不问；`bash scripts/mr.sh rec-start <名字>` 在它上面开录、`rec-status` 看、`rec-stop` 停。
- **NX 上的几样前提 `preflight` 不查**（UDP 5004 / 5005 上的头部原始流、用 `gst-launch-1.0` 读、`/dev/shm`、UDP 56301 / 56401 上的 Livox 点云和 IMU、`tmux`）；缺哪一样会报什么，见 `docs/operation_manual.zh.md` 第 1 节。
- 门和灯的动词只支持一种门和开关（每扇约 0.87 m、往屋里开的对开门，门框旁两个翘板的开关）；墙上盒子、开关、门、垃圾桶的位置是场地数，换屋子要重新量。
- `src/` 里的标定模型和常数是本包所依据的那台 R1-D 的；换一台 R1-D 用那台自己的标定模型和运动学模型（"换一间屋子 / 换一台 R1-D"）。
- 慢：一趟里机器人真正在动的时间不到一半，其余是命令之间等模型；每条命令的固定开销约 2–5 秒。
- 手只够到桌沿往里约 25 cm；桌子中间从哪边都够不到。
- 站着干活时控制器的朝向读数会自己漂（几度到几十度）；位置以雷达量的为准。
- 掉到地上的东西机器人捡不了。
- **本包和 `r1d-plates-to-counter` 的控制器不能同时跑在同一台机器人上**（两者用同一个控制器端口和同一套"已在运行"检查）：要先停掉一个控制器再起另一个。
- 依赖操作员在场和紧急停。

## 许可

Apache-2.0，和整个仓库一样。随包带的两个 URDF 来自 Unitree 的 `unitree_ros`（BSD-3-Clause），来源、许可全文和改动说明在 [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md)。控制器用 `unitree_sdk2py`（BSD-3-Clause），它不随包发。
