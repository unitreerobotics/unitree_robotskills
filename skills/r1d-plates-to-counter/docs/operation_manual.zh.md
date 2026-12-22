# 操作手册

[English](operation_manual.md) | 中文

适用：Unitree R1-D，Dex1 夹爪，机载 Jetson Orin NX。本文讲怎么把环境搭起来，以及 `scripts/r1.sh` 每条命令的参数、范围和做的事。流程本身（什么时候发哪条）见 [`../SKILL.zh.md`](../SKILL.zh.md)。

## 1. 组成和运行位置

| 部分 | 跑在哪 | 怎么跑 | 端口 / 文件 |
|---|---|---|---|
| 控制器 `src/r1d_plates/controller/r1ctl_ff.py` | NX | tmux 会话 `ctl`，`scripts/start_controller.sh` 启动 | TCP `127.0.0.1:7777`；日志 `~/r1ctl/log/<启动时间>.jsonl` |
| 感知 `src/r1d_plates/perception/see.py` | NX | systemd 服务 `r1d-see`（`see.py --loop`，约 1 Hz，`Restart=always`） | 写 `~/r1see/latest.json`；头部 RTP 流 UDP 5002/5003 的唯一读者 |
| 任务代码 `src/r1d_plates/*.py` | NX，`~/r1ctl/` | 每条 `r1.sh` 命令经 ssh 调起，跑完即退 | 状态文件见第 4 节 |
| 录制看板（不在本包内） | NX | 常驻服务 | 端口 8099 |
| `scripts/r1.sh` | 笔记本 | 智能体调用 | 快照拉到笔记本 |
| 第三视角相机（可选） | 笔记本 | 跟着录制自动开始 | 开发时在 `localhost:8098` |

## 2. 准备

### 2.1 网络和登录

- 复制 `.env.example` 为 `.env`，填 NX 地址、用户、密码、NX 有线网卡的 MAC。脚本连上后先核对 MAC 再发命令：宇树镜像的 SSH 主机密钥是共用的，不能靠主机密钥认机器。
- `.env` 不进版本库。文档和代码里不写真实地址、密码、MAC。
- `.env` 只补还没设置的变量：调用脚本前你自己导出的值（`R1_DRY=1`、`R1_PYRUN=…`、命令行上给的地址）优先于文件里的。
- 笔记本到 NX 的所有远程命令都带超时；每条命令的具体数值见第 3 节末尾的表。
- 未知动词把动词表打到 stderr 并以 2 退出（`r1.sh: unknown verb 'side' …`），串起来的命令到它就停；`r1.sh help`（或不带参数）打印同一份表、以 0 退出。
- **退出码（2026-12-22 起）。** 只有机器人跑了这条命令并且命令自己报成功，`r1.sh` 才以 0 退出；其余情况都非 0，所以 `r1.sh dock blue && r1.sh go 2` 在 `dock` 失败时会停下。1 = 机器人上的命令失败（它自己的状态写在 `r1.sh: the command on the robot FAILED (status N)` 这句里）；2 = `r1.sh` 的参数写错；3 = 机器人没应答，或机器人侧脚本没跑完。机器人侧的文本是 2026-11-14 那一份加上几行状态行（每条命令后 `R1_RC=<n>`，末尾 `R1_LAST=<n>` 和 `R1_DONE`），r1.sh 不把它们打印出来。`R1_DRY=1` 只打印脚本、以 0 退出，不发任何东西。

### 2.2 NX 上的环境

- 需要能 `import unitree_sdk2py` 的 Python 环境，以及厂商提供的相机流（头部双目、两只手腕）。开发时这些来自机器人自带的软件栈，在 NX 上用一个 `env.sh` 激活，并清掉会让厂商栈抢 `rt/lowcmd` 的变量（`unset R1D_ARM_LOWCMD`）。
- 用 `scripts/deploy.sh` 把 `src/r1d_plates/`、`config/poses.json`、`config/plans/side_blue.json` 推到 NX。`preflight` 会比较笔记本和 NX 两边的文件哈希，一致才打印 `CODE MATCH`。`deploy.sh` 在录制进行中**以及**录制看板没有给出可读状态时都拒绝（2026-12-21 起：回答必须是能解析的 JSON 且 `"recording": false`）；结果以机器人一侧脚本的退出码为准，被拒时以 `deploy: the robot-side script FAILED …` 结束，不能认为已经推上去了。

### 2.3 控制器

- **只能有一个控制器进程。** `r1.sh ctl` 和 `scripts/start_controller.sh` 都先查进程，已经在跑就不启动第二个。
- 控制器独占电机：上身走 `rt/lowcmd`（腰 13，左臂 15–21，右臂 22–28，头 29 俯仰 / 30 偏航，夹爪 31 左、33 右），底盘和升降走 `rt/cmd_vel`。主循环 200 Hz，底盘和升降 50 Hz。
- 速度上限：线速度 0.20 m/s，角速度 0.40 rad/s。任务里实际更慢：搬运直行 0.04–0.05 m/s，台面前小步 0.02–0.03 m/s，转身 0.10–0.18 rad/s。
- 自带的保护：任一关节 |设定 − 实测| > 0.35 rad 就冻结在实测位置；`lowstate` 超过 0.1 s 没更新时冻结正在跑的动作段、继续发送保持设定值（事件 `lowstate_stale_hold`），中断超过 1.5 s（`STALE_RELEASE_S`）才停发（事件 `lowstate_stale_release`）；动作期间客户端 3 秒没消息就停车 / 保持；底盘和升降指令有超时。控制器自己不带堵转检测：转身 3 秒航向变化不到 0.02 rad 是任务侧 `src/r1d_plates/client.py` 判的，它会停车并抛出 `BaseStall`。
- **`rt/lowcmd` 一停，抬着的手臂会掉。** 停控制器之前先让双臂处于自然下垂、已松开的状态。
- 机器人上的控制器在 2026-11-14 成功那次之后、2026-11-20 又改过；本包里的文件保留 11-14 的设置。换到另一台机器人时按那台机器核对（见 [`validation.zh.md`](validation.zh.md)）。

### 2.4 感知服务

- `see.py --loop` 约 1 Hz 从头部双目算出：每只盘的颜色、中心、半径，桌面高度，桌沿位置和偏航。结果写 `~/r1see/latest.json`，叠加图发给看板。只读，从不发动作。
- 精度：横向可能偏 8–9 cm（2026-11-13 实测）。只用于粗对位；从 `above` 起以画面为准。
- 台沿另由 `edge_cam.py` 从头部图里直接量（端着盘子挡住视野中间时也能用）。

### 2.5 录制看板（本包不含）

本技能依赖一个常驻在 NX 上的录制看板服务，需提供：
- `GET /snap/head.jpg`、`/snap/wrist_left.jpg`、`/snap/wrist_right.jpg`：当前快照；
- `GET /rec/start?label=…`、`/rec/stop`、`/rec/status`：录制开始、停止、状态（`recording`、各路源的状态和帧率）；
- 事件接口：`events.py` 往这里写过程记录，`NOTE_T` / `NOTE_D` 就是走这条路成为字幕；
- **停止按钮**：按下后结束正在跑的任务脚本，并给控制器发 `release`。只要双臂还不是低位，`release` 会先把它们驱动到下垂静止姿态（事件 `release_lowering_first`；这是控制器直接发的动作，不经过防撞检查，双手可能扫过桌沿或桌上的东西），之后才停发指令，电机不出力，手里的盘子仍可能掉。只认得名单里的脚本，名单外的步骤要通过包装器运行才能被它停住。

只有 `start` 和 `park` 开始前查录制状态，没在录就拒绝（`RECORDING NOT RUNNING - refusing to move the robot`）——它们是仅有的两条走 `startpark.py` 的命令。其余命令（`dock`、`go`、`nudge`、`grasp`、`carry`、`leg`、`shift`、`waist`、`place`、`ret`、`abort`）都不查，录制要由操作员或智能体自己开好并保持开着。

### 2.6 开工前

- 拔掉充电线。2026-11-12 插着充电线时电机失力过一次（原因没证实；2026-11-18 充着电跑了约 1.5 小时没失力）。
- 第三视角画面里要能看到机器人、三只盘、身后的台面。
- 机器人上电后接管前，双臂应是自然下垂的；`start` 会检查。

## 3. `r1.sh` 命令

调用：`[NOTE_T='标题' NOTE_D='细节'] bash scripts/r1.sh <命令> [参数]`。`R1_DRY=1` 只打印将在 NX 上执行的脚本，不发送。不带参数列出全部命令。

坐标约定：手的 `nudge` 用躯干系，X 向前、Y 向左、Z 向上，单位毫米；`shift` 同一坐标系，单位米。角度单位弧度，+ 为向左（逆时针）。

除 `preflight`、`ctl`、`rec-*`、`note`、`status` 外，每条命令结束后都把三张快照拉回笔记本（`snap` 只做这一件事）。

### 3.1 只读和服务

| 命令 | 参数 | 做的事 / 输出 |
|---|---|---|
| `preflight` | — | 控制器进程在不在；电机故障、最高温度；电池；控制器状态；感知结果的新旧和盘子读数；录制状态；NX 与笔记本代码哈希比较 → `CODE MATCH` 或 `CODE DIFFERS` |
| `ctl` | — | 没有控制器进程才在 tmux `ctl` 里启动一个，等 7 秒后打印 `CTL ok … active … lowstate age …` |
| `rec-start` | `LABEL`（字母、数字、下划线） | 开始一条录制；已在录则拒绝开第二条，录制服务没给出可读状态时也不开（`REC STATUS UNKNOWN …`）。打印 `REC recording True …` |
| `rec-status` | — | 是否在录、各路源 |
| `rec-stop` | — | 停止录制，只在最后用 |
| `status` | — | 控制器是否接管、升降高度、腰、夹爪读数；取盘状态（是否对位、下一个检查点、是否夹着、累计 nudge）；台面状态（是否搬运、放置阶段） |
| `snap` | — | 只刷新快照 |
| `note` | 需要 `NOTE_T` | 只往看板写一条说明 |

### 3.2 开工和收工

| 命令 | 参数 | 做的事 |
|---|---|---|
| `start` | — | 控制器未接管时：清掉上一次的状态文件（留 `.bak_<时间>` 备份），把上一次学到的起始值移开 → 从下垂姿态接管、转头确认电机出力、腰回正 → 量桌沿，底盘前沿离桌沿不到 0.32 m 就后退到约 0.40 m（最多 0.38 m）→ 双臂到初始姿态、升降 530。成功时 `INIT: active True` 之后还有一行 `  desk: edge …`。量不到桌沿就不抬臂（`STOP: could not read the table distance`） |
| `park` | `[M]`，0–0.38 m，默认 0.30 | 先检查：手里有盘子或手臂不在初始姿态就拒绝（`STOP: …`）。然后后退 M 米、双臂放到下垂姿态、松开控制。成功 `PARKED: active False`。身后不到半米用 `park 0`。笔记本脚本对任何 `0.x` 都照发（11-14 的正则没改）；上限在机器人上执行：`startpark.py` 在任何动作之前拒绝超过 0.38 m（`park: 0.50 m is outside 0..0.38 m - nothing moved`） |
| `abort` | — | 张开夹爪 → 沿进入方向把手退出（约 4 cm）→ 抬高约 6 cm → 回初始姿态。成功 `ABORTED` |

### 3.3 取盘

| 命令 | 参数 | 做的事 |
|---|---|---|
| `look` | — | 当前感知：每只盘 `[前方距离, 横向]`（米，横向 + 为左）、桌沿。顺便更新防撞用的桌子模型 |
| `dock` | `blue\|pink\|purple` | 让底盘正对这只盘：横向不在 ±7 cm 内就横移（转 90° → 直行 → 转回，一条命令内最多两次），再直行靠近到计划距离，腰做小修正；装载夹取计划，双手起始比盘沿宽约 3.5 cm。成功 `DOCKED <颜色> waist … resid … edge …`。失败：`plate not seen`、`did not converge`、`plate out of reach`（盘沿离桌沿超过约 20 cm）。超时 300 s |
| `go` | `1\|2`，默认 1 | 往下走一或两个检查点：`ready → above → pre → insert`。到 `insert` 后不再前进（下一步是合爪，必须用 `grasp`）。成功 `CHECKPOINT <名字>`；没到检查点 `STOPPED - no checkpoint reached` |
| `nudge` | `left\|right\|both DX DY DZ`，毫米，每个分量 ≤ 20 | 立刻挪手，并把同样的偏移加到计划里剩下的路点上。从指令位置起算。太大或到限位会 `refused` |
| `grasp` | — | 合爪（指令 0.54，停留约 2.5 s）→ 读数判空，空则停（`GRASP NOT CONFIRMED`）→ 夹持指令 = 合爪停住的读数 + 0.02 → 抬 3 cm → 把盘子朝身体拉回 9 cm → 规划搬运。成功 `GRASP DONE held True plan True`。夹爪读数：全合 0.50，空夹 0.50–0.52，夹住 0.62–0.78 |

### 3.4 搬运和放置

| 命令 | 参数 | 做的事 |
|---|---|---|
| `carry` | — | 抬高、腰回正、退到过道中间（实测约 0.40 m，按对位时量到的桌沿算）→ 转 90° + 90°（默认向左，按绝对航向分两段，每段核对；没转动就多退 12 cm 重转，还不行换方向）→ 头部相机量台沿斜率，偏 1.5°–17° 就转回来再量一次（`SQUARE slope A -> B`）→ 按量到的台沿走第一段，留约 10 cm → 停。成功 `CARRY DONE edge_now … stand … remaining R`。相机没看到台沿就不往前走（`COUNTER EDGE NOT SEEN`）。实测 60–66 s |
| `leg` | `D`，米，+ 向前，\|D\| ≤ 0.12 | 一小步底盘前后移动，经防撞检查。成功 `LEG DONE moved …` |
| `shift` | `DX DY`，米，每个 ≤ 0.06 | 双手一起挪手里的盘子（+Y 向左）。可连发。太大会 `refused` |
| `waist` | `RAD`，+ 向左，0 回正 | 转腰，让手里的盘子绕腰轴摆过去。转前后重新声明台沿和身后空间（转腰会改变航向读数）。成功 `WAIST DONE +0.xxx`。脚本接受 \|RAD\| ≤ 1.0，但腰的机械限位实测 +0.596 / −0.620，按 ±0.55 以内用 |
| `place` | — | 在台面上方下降到接触、张开、双手水平外退、后退 15 cm、双臂回初始姿态；腰转过的话一起回正。计划收手被拒时自动改走"左手向盘子回 4 cm、双手直上 6 cm"。成功 `PLACE DONE` |
| `ret` | — | 腰不是 0 先回正 → 退到过道 → 转 90° + 90°（默认向右，每段核对）回到取盘桌 → 升到行走高度。成功 `RET DONE`。实测 32–33 s |

### 3.5 超时

`r1.sh` 给每段 NX 侧脚本两个超时：远程脚本允许跑的秒数（`send` / `run` 的参数）和包在任务模块外面的 `timeout`。SSH 命令外面再包一层 `timeout <send 值 + 90>` 秒，远端脚本给 `<send 值 + 25>` 秒。

| 命令 | NX 侧脚本（`send` / `run`） | 任务模块外的 `timeout` |
|---|---|---|
| `preflight` | 90 s | — |
| `ctl` | 60 s | — |
| `rec-start` | 40 s | — |
| `rec-status` | 30 s | — |
| `rec-stop` | 40 s | — |
| `start` | 280 s | `engage` 70 s、`back` 70 s、`init` 100 s（分三次调用） |
| `look` | 80 s | 60 s |
| `dock` | 330 s | 300 s |
| `go` | 230 s | 每个检查点 100 s（一条命令最多两个） |
| `nudge` | 70 s | 45 s |
| `grasp` | 270 s | 240 s |
| `carry` | 290 s | 260 s |
| `leg` | 80 s | 60 s |
| `shift` | 90 s | 60 s |
| `waist` | 90 s | 60 s |
| `place` | 230 s | 200 s |
| `ret` | 250 s | 220 s |
| `abort` | 120 s | 90 s |
| `park` | 150 s | 100 s |
| `note` | 30 s | — |
| `snap` | 30 s | — |
| `status` | 30 s | — |

## 4. NX 上的状态文件（`~/r1ctl/`）

| 文件 | 内容 |
|---|---|
| `desk.json` | 桌高、桌沿位置和偏航、身后空间、里程基准（防撞模型） |
| `sidepick_state.json` | 当前计划、下一个检查点、是否夹着、累计 nudge、腰、是否已对位 / 已搬运 |
| `kitchen_state.json` | 搬运计划、放置阶段（hover / done / …） |
| `runlog.jsonl` | 每个阶段的用时和结果，追加写 |
| `log/<时间>.jsonl` | 控制器日志：每条指令、每个事件、10 Hz 状态 |

`start` 会清掉前两个取盘 / 台面状态文件（留备份）。上一次的盘子位置、桌沿、航向、手调量都不能沿用。

## 5. 常见输出行

| 行 | 意思 |
|---|---|
| `GUARD REFUSED …` | 防撞检查拒绝了这一步（会撞桌 / 离桌太近 / 底盘前沿会越过桌沿）。机器人没动 |
| `CONTACT STOP` | 手臂运动中某关节跟踪误差超过这一步的容差，判为碰到东西，立刻保持。默认容差是 0.07 rad（`guard.CONTACT_TOL`）；各调用处传 0.05（`nudge`、`shift`、`place` 下降、`go` 靠近盘子的路点）、0.06（`place` 收手、`abort`）、0.08（`waist`、`grasp` 后收回 9 cm）、0.12（`place` 后回初始姿态、`ret` 的转腰）、0.15（`start` 的 `init`）。放盘落座也靠它（下降段用 0.05） |
| `refused: X mm, dq Y` | 逆运动学或关节限位不允许这一步 |
| `TURN +1.57 rad -> heading changed +1.5x` | 一段转身和它的航向核对 |
| `SQUARE slope A -> B` | 按台沿对正机身 |
| `REAR NOT CHECKED drive …` | 后退不检查身后空间，只打印这一行；不是错误 |
| `RECORDING NOT RUNNING - refusing to move the robot` | 没在录；这一步没动。只有 `start` 和 `park` 会打印这一行，其余命令不查录制。`start` 把 `engage`、`back`（需要时）和 `init` 分三个进程跑，每一步各自查一次，所以后面某一步被拒时前面的已经做完：`back` 被拒后控制器已接管，`init` 被拒后已接管、底盘可能已后退。`park` 在任何动作之前查 |
