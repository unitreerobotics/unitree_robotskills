# 脚本清单：2026-11-14 实际运行的文件 → 本包中的位置

[English](script_inventory.md) | 中文

"实际运行的是什么"以 2026-11-14 原件快照（`$R1D_ORIG_SRC`）里的逐字节副本为准（不随包发布）。成功的那一次是录制
`v1_1114_1658`（2026-11-14 16:58–18:03，64 分钟，蓝 / 粉 / 紫 3/3）。

**真机验证过**指：这段代码（原文件）在那条录制或当天的同一条链里跑过。
本包是把原代码搬进一个 Python 包，路径和场地数字提到 `paths.py` / `config/`；离线测试表明它发出的指令与原代码相同（见本页末尾）。

## 机器人端（NX）：任务代码

| 原文件（2026-11-14，NX 上 `~/r1ctl/`） | 新模块 | 做什么 | 原文件真机验证 | 搬动说明 |
|---|---|---|---|---|
| `run2.py` | `src/r1d_plates/stages.py`（启动器 `bin/run2.py`） | `dock`（极坐标对位 + 横移，装入抓取会话）、`grasp`（合爪 → 抬起 → 收回 9 cm → 搬运计划）、`carry`（抬升、后退、90° + 90° 带核对的转身、按台沿对正、第一段前进）、`leg`、`ret`、`carry2` | 是：`dock`、`grasp`、`carry`（含第一次 `SQUARE` 对正）、`ret`（三只盘）；`leg` 属于这条链（那条录制里是否用到没有逐条核对） | 删掉（r1.sh 从不调用，已 grep 核对）：`ref`、`where`、`toinsert`、`learn`、`note`、`save_square()`（无调用者）、`SIDE_TOL`（注释写明未用）；11-14 之后加的 `side`、`turn`（在 `v1_1114_1658` 里没用到）也删了。场地 / 机器人数字来自 config（数值不变）。子进程改为 `bin/sidepick.py` / `bin/kitchen.py`（名字不变，停止按钮仍能结束它们）。 |
| `sidepick.py` | `src/r1d_plates/grasp.py`（启动器 `bin/sidepick.py`） | 抓取会话：`look`、`go`（下一个检查点：ready / above / pre / insert / close / lift）、`nudge`、`abort`、`status`；`measure`、`hold_init`、`shift_q`、`snaps` 供 stages / counter / startpark 调用 | 是：`look`、`go`、`nudge`、`abort` | 删掉（r1.sh 到不了）：`dock`（sidepick 自己的；链里用 `stages dock`）、`probe`、`scene`、`load`、`carry`、`approach`、`put`、`travel_h()`、`--x / --y / --tol`。夹爪读数和盘子尺寸来自 config（数值不变）。 |
| `kitchen.py` | `src/r1d_plates/counter.py`（启动器 `bin/kitchen.py`） | `plan`（搬运计划：转身半径、后退量、升降；由 `stages grasp` 调用）、`place`（逐步下降到接触、张开、双手水平外退、计划内收手或备用走法、后退 15 cm、回初始姿态）、`shift`、`waist`、`status`；`--dry --offline` | 是：`plan`、`place`（含备用收手）、`shift`、`waist` | 删掉（到不了）：`survey`、`carry`、`back`、`turn180()`、`fix_heading()`、`wrap()`、`Act.turn()` 以及只给它们用的常量。`plan` 仍照旧计算（不用的）篮筐目标。 |
| `guard.py` | `src/r1d_plates/guard.py` | 每条手臂 / 升降 / 底盘指令前的桌面碰撞保护 + 接触看门狗；`desk.json` 桌面模型 | 是（每个动作） | `K_REAL`、`K_ODO` 来自 `config/robot`（1.00、1.00）。路径来自 `paths.py`。逻辑没动。 |
| `nik.py` + hexashell `isaac/r1_grasp.py`、`isaac/r1_check.py`（正运动学部分） | `src/r1d_plates/kinematics.py` | URDF 正运动学（`UrdfFK`，保守腕俯仰限位）、自然姿态逆解（`solve`、`grasp`、`bounds`、`tcp`） | 是 | 只拷了 nik 用到的部分（`UrdfFK`、`rpy_to_R`、`axis_angle`、`ARM`、`LIFT`、`PAD_X`、`arm_pose`），照旧以 `kinematics.G` 提供；不再依赖 Isaac。URDF：照旧先看 `$R1D_URDF`，否则用包里的官方 `models/r1d.urdf`（sha256 39ad1a20…809c）。`WP_LIM`（0.72）来自 config。 |
| `r1c.py` | `src/r1d_plates/client.py` | 控制器的 JSON 行 TCP 客户端（`move`、带堵转检查的 `turn`、`drive`、`lift` 等） | 是 | 新增：端口可由 `$R1CTL_PORT` 指定（控制器本来就读这个变量），默认仍是 7777。 |
| `d4step.py` + `d4run.py` | `src/r1d_plates/startpark.py`（启动器 `bin/d4step.py`） | `engage`（从下垂姿态接管、转头测试、腰回正）、`back`、`init`、`park`、`state`；d4run.py 的操作员停止监视（`install_stop_watch`） | 是：`engage`、`back`、`init`、`park`（r1.sh `start` / `park`） | 删掉（r1.sh 到不了）：`note`、`rear`、`desk`、`wide`、`turn`、`edge`、`grip`、`shift`、`approach`、`retract`、`carry`、`fwd`、`uturn`；11-14 之后加的 `head`（没在真机上跑过）也删了。`bin/d4step.py` 等于原来的 `python d4run.py d4step.py …`（停止监视从进程启动时刻算起）。 |
| `edge_cam.py`（`~/r1_survey/`） | `src/r1d_plates/edge_cam.py` | 从头部图像量台沿距离和斜率（`carry` 对正用） | 是 | 改为导入包内的 `perception/see.py`（与 `~/r1see/see.py` 是同一份）。保留了一行未用的代码并加注。 |
| `ev.py`（`~/r1d_pov/`，看板自带的那份） | `src/r1d_plates/events.py` | 向看板发时间线事件 / 字幕 | 是 | 代码相同，只改了文档字符串和自测文字。 |
| `stop_recover.py` | `src/r1d_plates/recover.py`（启动器 `bin/stop_recover.py`） | 看板停止按钮停下后执行：释放（双臂下垂、电机不出力） | 是（11-14 停止按钮） | 看板启动的是 `$POV_STOP_RECOVER`（默认 `~/r1ctl/stop_recover.py`）；要用包里的这份，把它指向 `bin/stop_recover.py`。 |
| `restore.py` | —（不随包） | 录制前把机器人摆回保存的姿态 | 不在链里 | r1.sh 和看板都不调用。 |
| `poses.json` | `config/poses.json` | 示教的初始手臂姿态（操作员 2026-11-11） | 是 | 逐字节相同，改从 config 读，不再从 `~/r1ctl` 读。 |
| `side_blue.json` | `config/plans/side_blue.json` | 每只盘都用的那份抓取计划 | 是 | 逐字节相同。 |
| `handcal.json`、`skill.json`、`run2_ref.json`、`desk.json`、`*_state.json`、`runlog.jsonl` | —（`$R1CTL_HOME` 里的运行时文件，默认 `~/r1ctl`） | 每只手的高度标定（只有删掉的 `sidepick load` 读它）、学到的微调量、折线参考、桌面模型、会话状态、阶段日志 | — | `r1.sh start` 照旧清空 / 挪开这些状态文件。 |

## 机器人端：控制器和感知

| 原文件 | 新模块 | 做什么 | 原文件真机验证 | 说明 |
|---|---|---|---|---|
| `controller/r1ctl_ff.py`（`~/r1ctl/ff/`） | `src/r1d_plates/controller/r1ctl_ff.py` | 200 Hz 守护进程，独占 rt/lowcmd + rt/cmd_vel；TCP 127.0.0.1:7777 | 是，默认参数（没设任何 `R1CTL_*` 变量） | **`_src_1114` 里这份在成功之后的 2026-11-20 被改过**（夹爪速度上限 4.0 → 1000，会议室任务用）。本包用 2026-11-14 的值 **4.0**（= 机器人上的备份 `r1ctl_ff.py.bak_1120`，差别只有这一行）。新增：注释；仅当 `$R1D_URDF` 未设且 `~/r1d_v1/assets/r1d.urdf` 不存在时退回包里的 `models/r1d.urdf`。独立运行：只导入 numpy + unitree_sdk2py。 |
| `controller/armff.py` | `src/r1d_plates/controller/armff.py` | 重力前馈模型，只有 `R1CTL_FF > 0` 时才导入 | 11-14 没用（`R1CTL_FF` 未设） | 模型路径改为 `../models/`（同样的文件）。 |
| `controller/common.py`、`kin.py` | —（不随包） | ff/ 目录的测量工具 | — | `r1ctl_ff.py` 不导入它们。 |
| `controller/r1ctl_base.py`、`r1ctl_ff.diff`、`README.md` | —（不随包） | 旧控制器、ff 补丁、测量计划 | — | 仅供参考。 |
| `controller/models/r1d.urdf`、`r1d_calibrated.urdf` | `src/r1d_plates/models/` | 官方模型（运动学、控制器限位）/ 标定模型（armff） | 是（r1d.urdf 经 `$R1D_URDF`，推定；见下） | 逐字节相同。 |
| `perception/see.py`（`~/r1see/`） | `src/r1d_plates/perception/see.py` | 头部相机循环：盘子 + 桌沿 → `latest.json` + 叠加图 | 是（服务 `r1d-see`） | 路径走 `paths.py`（`$R1SEE_DIR`，默认 `~/r1see`）；事件 / 客户端从包里导入。用 `python -m r1d_plates.perception.see` 运行。2026-11-23 修正：搬进包以后，`main()` 里回放分支的局部变量 `paths` 遮住了 `paths` 模块，`main()` 在读参数之前就抛 `UnboundLocalError`（`--loop` 也一样）；已改名为 `npz_files`（ruff F823 查出；测试 `tests/test_imports.py::test_see_main_builds_its_arguments`）。仍需要 env.sh 里厂商的相机栈（`ea`）。 |
| `perception/r1d-see.service` | `src/r1d_plates/perception/r1d-see.service` | 感知循环的 systemd 单元 | 是（旧路径） | 包路径版本的模板；装不装可选（正在跑的 `~/r1see/see.py` 是同一份代码）。 |

## 笔记本端

| 原文件 | 新文件 | 做什么 | 原文件真机验证 | 说明 |
|---|---|---|---|---|
| `skill/scripts/r1.sh` | `scripts/r1.sh` | 唯一入口，每个动词连同固定参数 | 是 | 动词、固定参数、发到 NX 的命令都相同，只有路径不同（`tests/test_r1sh_dry.py` 核对）。登录信息来自 `.env`（不再有默认密码）。**2026-12-21：**`rec-start` 和 `deploy.sh` 一样改成 fail-closed：`/rec/status` 的回答必须是可解析的 JSON 且 `recording` 是布尔 `false`——看板没应答、错误页、缺 key、字符串 `"False"` 都拒绝，不再开第二条（拿假看板实测：只有 `false` 会开录）。`tests/test_r1sh_dry.py` 把旧块和新块列成一条替换规则。**同样 2026-12-21：**头里写进 NX 脚本的 `.env` 机器人侧路径和 `deploy.sh` 一样走 `r1_quote`（默认值下文本逐字节不变，恶意值被转义而不是被执行）；注记的级别文字（`NOTE_L`，默认 `ok`）和 `NOTE_T` / `NOTE_D` 一样走 base64——原来原样贴进机器人侧的 Python，一个引号或换行就能把注记弄坏。 |
| `laptop/nxs.sh` | `scripts/nxs.sh`（+ `_nx_common.sh`） | 把本地脚本拿到 NX 上执行（base64，远端临时文件每次不同） | 是 | 地址 / 登录 / MAC / Python 运行方式来自 `.env`。 |
| `laptop/nx.py` | `scripts/nx.py` | SSH 执行一条命令，核对 MAC，输出里遮住密码 | 是 | MAC 和网口来自 `.env`（原来写死）。 |
| `laptop/nx_peek.py` | `scripts/nx_peek.py` | 取回三张快照 | 是 | 目标目录和 NX 上的目录改为参数 / `.env`。 |
| `laptop/preflight.sh` | `scripts/nx_preflight.sh` | NX 端只读检查（故障、温度、电池、控制器、感知、录制） | 是 | 路径来自包。 |
| r1.sh `ctl` 里的 tmux 那一行 | `scripts/start_controller.sh` | 只启动一个控制器（tmux 会话 `ctl`） | 是 | 命令相同；控制器文件来自包。 |
| — | `scripts/deploy.sh`、`scripts/nx_put.py` | 把包推到 NX，保留旧副本，打印哈希 | 新增 | **2026-12-21：**录制闸改成 fail-closed（回答必须是能解析的 JSON 且 `"recording": false`；看板没应答、超时、错误页现在都拒绝，而不是照推），结果以机器人一侧脚本的退出码为准，`$R1_NX_PKG` / `$R1_NX_POV_URL` / `$R1_NX_R1CTL_HOME` / `$R1_NX_PEEK_DIR` 走 `scripts/_nx_common.sh` 里新加的 `r1_quote`（带空格、`;`、`$` 的路径原来原样贴进 NX shell）。 |
| — | `scripts/check_package.py` | 离线自检 | 新增 | |
| `laptop/px.sh` | — | 作者笔记本上的 pixi 运行器 | — | 改由 `.env` 里的 `R1_PYRUN` / `R1_PY` 指定。 |
| `laptop/side_pick.py`、`grasp_plan.py`（+ `tools/plan/lip_nik.py`） | `src/r1d_plates/planning/` | 生成 `side_blue.json` 的离线规划器 | 计划本身验证过；规划器是离线的 | 导入改为包内相对导入；仍需要 hexashell Isaac 目录（`$R1D_HEX_TREE`）和 URDF 网格。`lip_nik.py` 不在 2026-11-14 原件快照里（取自 `tools/plan/`，2026-11-11）。输出到 `plans_out/`。 |

## 与行为有关的差别（目标是没有）

- 控制器夹爪速度上限：4.0（2026-11-14 的值），不是原件快照里 2026-11-20 那份的 1000。
- 看板停止按钮按文件名找运动脚本（`pov.py STOP_SCRIPTS`）。所以本包运行 `bin/sidepick.py`、`bin/run2.py`、
  `bin/kitchen.py`、`bin/d4step.py`（原名），子进程也一样。
- 作为启动器的 `d4step.py` 含有 d4run.py 的停止监视，起始时刻照旧取进程启动时刻。
- r1.sh 把 `R1D_POV_URL` / `R1CTL_HOME` / `R1_PEEK_DIR` 按原来写死的值导出，env.sh 里即使设了别的值也改不了它们。

## 离线证据（不接触机器人）

- `tests/test_chain_equivalence.py`：go ×4、nudge ×2、合爪 + abort、go ×4、grasp、carry、leg ×2、shift、waist、
  place、ret、back、init、park，对着假控制器跑：原代码和本包发出的指令序列完全相同，搬运计划也相同。
- `tests/test_counter_dry.py`：`plan` / `place` / `shift` / `waist` / `status` 离线输出逐字相同。
- `tests/test_kinematics.py`、`tests/test_guard.py`：随机关节角上，正逆运动学和碰撞模型逐位相同。
- `tests/test_r1sh_dry.py`：r1.sh 每个动词发到 NX 的脚本 = 原脚本经过列明的路径替换，再加上 2026-12-22 的状态行。
- `tests/test_r1sh_status.py`：r1.sh 的退出码跟着机器人一侧那条命令的成败走（假执行器，不接触机器人）。
- `tests/test_config.py`：移到 config 的每个数值都等于原代码里的字面值（从原源码读出比对）。

## 机器人上要有的东西

1. 机器人一侧的文件用 `scripts/deploy.sh` 放上去（`preflight` 显示 CODE MATCH）。
2. `look`、`dock` 和 `start` 里的 `engage` 要等实时感知结果，离线没有覆盖。
3. NX 上的 `R1D_URDF`（`grep R1D_URDF ~/r1d_s5/env.sh` 并算 sha256）：nik 用的是它指向的文件，推定是官方
   r1d.urdf（39ad1a20…）。
4. 本包不含的机器人端文件：`~/r1d_s5/env.sh`（厂商软件栈）、`~/r1ctl/rest_pose.json`（`release` 用的下垂姿态，
   由 `t0_rest.py` 写出）、看板 `r1d-pov` 和相机服务。
