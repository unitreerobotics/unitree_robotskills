# 架构

[English](architecture.md) | 中文

## 1. 分层

```
LLM 智能体（读 SKILL.zh.md，看快照，决定下一条命令）
   │  bash scripts/r1.sh <命令> [参数]            笔记本
   ▼
scripts/r1.sh  ── ssh（先核对 MAC）──►  NX 上一段临时脚本
   │   ① 把 NOTE_T / NOTE_D 写到看板（字幕）
   │   ② 调任务模块（带超时）
   │   ③ 刷新三张快照并拉回笔记本
   ▼
任务层（NX，每条命令一个短进程）
   grasp.py      look / 检查点 go / nudge / abort，取盘会话状态
   stages.py     dock / grasp / carry / carry2 / leg / ret，写 runlog
   counter.py    搬运规划 / shift / waist / place
   startpark.py  接管 / 后退 / 抬臂 / 收臂
   edge_cam.py   从头部图量台沿
   events.py     往看板发过程记录
   ▼
guard.py  防撞检查 + 接触停 + 里程换算（所有手臂 / 升降 / 底盘动作都经过它）
kinematics.py  逆运动学
   ▼
client.py  控制器客户端（TCP JSON 行，127.0.0.1:7777；转身卡死检测）
   ▼
controller/r1ctl_ff.py  实时守护进程，独占电机，200 Hz
   │  rt/lowcmd（腰、双臂、头、夹爪）   rt/cmd_vel（底盘、升降）
   ▼
R1-D 电机（unitree_sdk2py / DDS）

旁路：perception/see.py（systemd 服务，约 1 Hz）──► ~/r1see/latest.json ──► 任务层、guard
      录制看板（端口 8099，不在本包）：快照、录制、事件、停止按钮
      planning/side_pick.py（离线）──► config/plans/side_blue.json
```

## 2. 各层做什么

**智能体**：只做需要"看一眼"的判断——夹哪只、头部图里两手是否分在盘子两侧、手腕图里上指是否越过盘沿、是不是顶住了、台面前左右够不够空。它不直接发关节角，只发 `r1.sh` 命令。

**`r1.sh`**：唯一入口，固定参数写在这里（例如转身方向、各命令超时），参数格式不对就拒绝。在笔记本上运行，把每条命令变成一段在 NX 上执行的脚本。

**任务层**
- `grasp.py`：双手侧夹的分段执行。会话载入一份预算好的计划（路点：`ready → above → pre → insert → close → lift`，路点带腰角和夹爪开口），`go` 走到下一个检查点，`nudge` 把偏移加到当前和剩下的路点上（从指令位置起算），`abort` 张开、沿进入方向退出、抬高、回初始姿态。双臂只在夹取时离开操作员示教的初始姿态（`config/poses.json`）。
- `stages.py`：把各段串起来。`dock` 让底盘正对盘子、需要时横移；`grasp` 合爪判空、抬起、拉近、规划搬运；`carry` 后退、两段转身逐段核对航向、按台沿对正、按量到的台沿走第一段；`leg` 小步；`ret` 回程。每段的用时和结果追加到 `runlog.jsonl`。
- `counter.py`：端着盘子时的规划（转身扫过的半径、后退量），台面前的 `shift`、`waist`，以及 `place`（下降到接触、张开、外退、后退、回正）。
- `startpark.py`：开工和收工的小步骤（`start` 和 `park`）。通过包装器运行，看板的停止按钮能结束它；只有这几步会先确认在录制，其余命令都不查录制。
- `edge_cam.py`：端着盘子时视野中间被挡住，感知服务的桌沿检测不可用；它在画面两侧的列里找台面下沿的暗线，用相机模型算出台沿位置。

**`guard.py`**
- 桌子模型（`desk.json`：桌高、桌沿位置和偏航、身后空间）来自感知或当场量。底盘动过之后按里程推算桌沿，余量随走过的距离增大。
- 手臂动作：整段路径上每个手 / 前臂点要么在桌面投影之外，要么高出桌面一定距离；沿路径分段检查。
- 底盘前进：算上停车后约 1.5 cm 的滑行，底盘前沿离桌沿不得小于 3 cm。后退不检查身后，只打印 `REAR NOT CHECKED`。
- 接触停：手臂动作中任一关节 |实测 − 设定| 超过这一步的 `tol` 就立刻保持（`CONTACT STOP`）。默认 0.07 rad（`CONTACT_TOL`）；各调用处传 0.05（`nudge`、`shift`、`place` 下降、`go` 靠近盘子的路点）、0.06（`place` 收手、`abort`）、0.08（`waist`、`grasp` 后收回 9 cm）、0.12（`place` 后回初始姿态、`ret` 的转腰）、0.15（`start` 的 `init`）。放盘时靠它判断落到台面（下降段用 0.05）。
- 里程换算：真实米数 / `odom_k_odo`（`config/robot.json`）交给控制器。

**`client.py`**：发 JSON 指令，读状态。转身时 3 秒航向变化不到 0.02 rad 判卡死并停车；转完航向误差超过 max(0.10 rad, 指令角的 15%) 也报 `BaseStall`。

**控制器 `r1ctl_ff.py`**：单独一个进程独占电机（任务进程和感知进程不和控制线程抢 Python 的 GIL）。指令：`state`、`engage`、`release`、`move`（各关节同步最小加加速度轨迹）、`hold`、`base`、`turn`（按 IMU 航向闭环）、`drive`（按底盘速度积分闭环，同时保持出发航向）、`lift`、`stop`、`busy`。保护：跟踪误差 > 0.35 rad 冻结；`lowstate` 超 0.1 s 未更新时冻结正在跑的动作段、继续发送保持设定值（事件 `lowstate_stale_hold`），中断超过 1.5 s（`STALE_RELEASE_S`）才停发（事件 `lowstate_stale_release`）；客户端 3 s 无消息停车 / 保持；指令超时；升降限位。航向来自 `rt/secondary_imu`。

**感知 `see.py`**：头部双目，约 1 Hz。颜色块判断是哪只盘、大致在哪；再把盘子远端和侧面的轮廓投到"拟合桌面 + 盘高"的平面上做圆拟合，得到盘心和半径。还输出桌面高度、桌沿。只读，不发动作。

## 3. NX 上的状态

| 文件 | 写 | 读 |
|---|---|---|
| `~/r1see/latest.json` | 感知服务 | 任务层、guard、`edge_cam.py` |
| `~/r1ctl/desk.json` | guard（来自感知或当场量） | guard、counter |
| `~/r1ctl/sidepick_state.json` | grasp | stages、counter、`r1.sh status` |
| `~/r1ctl/kitchen_state.json` | counter、stages | stages、`r1.sh status` |
| `~/r1ctl/runlog.jsonl` | stages | 人 |
| `~/r1ctl/log/<时间>.jsonl` | 控制器 | 人 |

`start` 清掉取盘和台面状态文件（留备份）。设计原则：盘子位置、机器人位置、桌沿、手相对盘沿的偏移、航向，每次当场量，不沿用上一次的（11-12 下午就是因为沿用上一次的手调量连续失败）。

## 4. 一只盘的数据流

1. `look`：读 `latest.json`，把新出的几轮感知按盘取中位数聚合，把认出的每只盘逐只打印出来；它不排序、也不替你选。先夹哪只由智能体定（`SKILL.zh.md`：横向数值最大的是最左边那只）。
2. `dock 颜色`：读盘子位置和桌沿 → 横向不在 ±7 cm 内就"转 90° → 直行 → 转回"（每段经 guard）→ 直行靠近到计划距离（盘心离腰轴约 0.49 m：计划里的目标半径 `r0` = 0.488 m）→ 腰小修正 → 载入 `side_blue.json`，双手起始比盘沿宽约 3.5 cm。输出 `waist`、`resid`（底盘没走到、加到手臂上的量）。
3. `go 2` ×2：`ready → above`，智能体看头部图；`pre → insert`，智能体看两张手腕图。
4. `nudge`：智能体按图决定，毫米级，经 guard 和接触停。
5. `grasp`：合爪 0.54 → 读数判空 → 夹持指令 = 读数 + 0.02 → 抬 3 cm → 拉近 9 cm → counter 规划搬运。
6. `carry`：抬高、腰回正 → 按对位时量到的桌沿算后退量（约 0.40 m）→ 左转 90° + 90°（client 卡死检测 + stages 逐段核对，失败多退 12 cm 重转、再换方向）→ `edge_cam` 量台沿斜率，偏 1.5°–17° 就转回来（`SQUARE`）→ 按量到的台沿前进，留约 10 cm → 停。
7. `leg`：智能体看头部图决定剩下的距离。
8. 台面前：智能体看头部图，必要时 `shift` / `waist`。
9. `place`：下降到接触停 → 张开 → 外退 → 后退 15 cm → 腰和双臂回正。
10. `ret`：右转 90° + 90° 回到取盘桌。

## 5. 停止路径

- 看板停止按钮：结束名单里的任务脚本 → 控制器 `release`：只要双臂还不是低位，控制器先把它们驱动到下垂静止姿态（事件 `release_lowering_first`；这一步不经过 `guard.py`，双手可能扫过桌沿或桌上的东西），之后才停发指令，电机不出力。不退手、不后退、不动夹爪。手里有盘子仍可能掉。
- 名单外的步骤（开工、收工）通过包装器运行，包装器每次发动作前查控制器事件，见到停止就退出。
- 控制器自身的看门狗（跟踪误差、lowstate 过期、客户端失联、指令超时）独立于看板。
- 软件停止不代替硬件急停。
