# R1-D 收盘子到台面

[English](README.md) | 中文

让 Unitree R1-D 把面前餐桌上的三只塑料盘（蓝、粉、紫）一只一只夹起来，转身 180°，平放到身后的厨房台面上。

夹法是双手从左右两侧夹住盘沿。驱动它的是一个 LLM 智能体（真机实测使用 Claude Fable 5.2）：智能体通过 `scripts/r1.sh` 一条一条发命令（对位、下手、微调、合爪、搬运、放下、回程），夹取前自己看两只手腕相机的画面，决定双手往哪边挪几毫米。底层的运动、防撞检查和转身核对都由代码完成；需要"看一眼才知道"的判断交给智能体。

> **状态：本包还没在真机上跑过，只做过离线检查。** 下面的真机结果来自整理前 2026-11-14 的原代码（见 [`docs/validation.zh.md`](docs/validation.zh.md)）。

2026-11-14 在真机上一条录制里完成 3/3：64 分钟，蓝 17 分钟、粉 22.5 分钟、紫 16.5 分钟。

## 演示

[`../../assets/demo_plates_r1d.mp4`](../../assets/demo_plates_r1d.mp4)（52 秒，变速：精细动作约 ×12、移动约 ×20、等待时间压得更快，倍速标在主画面右下角）。第三视角为主，带头部视角小窗、任务进度和过程日志。这是 2026-11-14 那条 3/3 录制；粉盘第一次对位失败的约 7.5 分钟剪掉了，所以片尾写 57 分钟而不是 64 分钟。

手腕相机里合爪前的样子：

| 能合爪 | 不能合爪（这样合爪盘子被挤飞） |
|---|---|
| ![ok](assets/wrist_ok_held.jpg) | ![bad](assets/wrist_bad_squirt.jpg) |

每张图的最下一行是合爪前的最后一帧；左半边是左手腕，右半边是右手腕。

## 硬件和软件

**机器人**
- Unitree R1-D（轮式底盘 + 升降 + 腰 + 双 7 自由度臂），两只 Dex1 夹爪，头部双目相机，两只手腕相机。底盘只能前进、后退、原地转，不能横移。
- 机载电脑 Jetson Orin NX（下称 NX）。控制、感知、录制看板都跑在 NX 上。
- 上身（腰、双臂、头、夹爪）走 `rt/lowcmd`，底盘和升降走 `rt/cmd_vel`；这台机器上 `arm_sdk` 无效。控制器用 `unitree_sdk2py`。

**操作端**
- 一台笔记本，能 ssh 到 NX，有 bash（开发时用的是 Windows 上的 git-bash）。
- 能看图、能跑终端命令的 LLM 智能体。
- 可选：一台第三视角相机，跟着录制一起开始（开发时接在笔记本上）。

**现场**（这是唯一验证过的场景）
- 取盘桌高 0.755 m，厨房台面高约 0.855 m，两张台子前沿相距约 1.6 m，中间是过道。
- 盘子：粉、蓝 R 100 mm / 盘沿高 27.5 mm，紫 R 97.5 / 25 mm；相邻盘沿间隙约 8–10 cm 时做成过；盘沿离桌沿不超过约 20 cm。
- 操作员在旁边，手边有硬件急停；看板上的停止按钮可用。

## 快速开始

1. 读 [`safety.zh.md`](safety.zh.md)。
2. 在笔记本上、本 skill 目录里：`python -m pip install -r requirements.txt`（机器人一侧用 NX 上厂家的环境，见该文件里的注释）。
3. 复制 `.env.example` 为 `.env`，填 NX 地址、用户、密码、网卡 MAC（脚本按 MAC 认机器）。不要把 `.env` 提交到版本库。
4. 复制 `config/site.example.json`、`config/robot.example.json`，按现场填好。
5. 用 `scripts/deploy.sh` 把 `src/r1d_plates/` 推到 NX，在 NX 上用 `scripts/start_controller.sh` 启动控制器（只能有一个）。感知服务和录制看板的要求见 [`docs/operation_manual.zh.md`](docs/operation_manual.zh.md)。
6. 离线自检：`python scripts/check_package.py`。
7. 让智能体读 [`SKILL.zh.md`](SKILL.zh.md)，然后说"把面前三个盘子放到后面台面上"。它会自己跑 `preflight` → `rec-start` → `start` → 10 cm 里程校验 → 三趟 → `park` → `rec-stop`。

单条命令的样子：

```bash
NOTE_T='对位蓝盘' NOTE_D='最左那只，先夹它' bash scripts/r1.sh dock blue
```

## 目录

```
r1d-plates-to-counter/
├── README.md / README.zh.md
├── SKILL.md / SKILL.zh.md          智能体读的流程
├── safety.md / safety.zh.md        本技能的安全要求
├── .env.example                    NX 地址、用户、密码、MAC（示例值）
├── ruff.toml                       代码检查设置：保留原代码排版（不查格式，只开 pyflakes）
├── assets/                         两张手腕参考图
├── config/
│   ├── site.example.json           现场尺寸（桌高、台面高、间距）
│   ├── robot.example.json          机器人相关参数
│   ├── poses.json                  操作员示教的初始姿态
│   └── plans/side_blue.json        双手侧夹的预先规划（三只盘共用）
├── docs/
│   ├── operation_manual(.zh).md    环境搭建、每条命令
│   ├── architecture(.zh).md        分层与数据流
│   ├── experience(.zh).md          经验库和运行记录
│   ├── script_inventory(.zh).md    文件清单与差异说明
│   └── validation(.zh).md          验证过 / 没验证过的
├── scripts/
│   ├── r1.sh                       唯一的命令入口（笔记本上运行）
│   ├── start_controller.sh         在 NX 上启动控制器
│   ├── deploy.sh                   推代码到 NX
│   └── check_package.py            离线检查
├── src/r1d_plates/
│   ├── controller/r1ctl_ff.py      实时控制守护进程（NX，独占电机，TCP 7777）
│   ├── perception/see.py           头部相机感知（盘子、桌沿、桌高）
│   ├── planning/side_pick.py       侧夹规划（离线生成 plans/*.json）
│   ├── client.py                   控制器客户端
│   ├── guard.py                    防撞、接触停、里程换算
│   ├── kinematics.py               逆运动学
│   ├── grasp.py                    夹取分段：look / go / nudge / abort
│   ├── stages.py                   串联阶段：dock / grasp / carry / leg / side / turn / ret
│   ├── counter.py                  台面：shift / waist / place
│   ├── startpark.py                接管、后退、抬臂、转头、收臂
│   ├── edge_cam.py                 用头部图量台沿
│   ├── events.py                   往看板写过程记录 / 字幕
│   ├── paths.py                    路径和常量
│   └── models/                     机器人 URDF
└── tests/
```

## 离线检查

在本 skill 目录里：

```bash
python scripts/check_package.py          # 目录、敏感信息扫描、离线测试（几分钟）
python scripts/check_package.py --all    # 另外用假控制器把整条命令链跑一遍（约 10 分钟）
```

和 2026-11-14 原文件逐条对比的测试需要那份原件快照（`$R1D_ORIG_SRC`）；它不在本仓库里，所以这里会显示 SKIP。这些检查都不开相机、不起 DDS、不连机器人，通过了也不能代替真机跑一次。代码检查：本目录的 `ruff.toml` 保留原代码的排版（不做格式检查，只开 pyflakes），和 `g1d-chess` 的做法一样。

## 结果

| 日期 | 录制 | 结果 | 用时 |
|---|---|---|---|
| 2026-11-14 16:58–18:03 | `v1_1114_1658` | **3/3**，平放、互不压着 | 64 分钟（蓝 17、粉 22.5、紫 16.5） |
| 2026-11-14 15:20–16:05 | `v1_1114_1520` | 2/3 放到台面；粉盘放下后后退被保护拒绝，操作员按停 | 45 分钟 |
| 2026-11-14 13:58–14:39 | `v3_1114_1358` | 1/3；粉盘夹住后转身没转过去，操作员叫停 | 41 分钟 |
| 2026-11-14 12:54–13:38 | `v2_1114_1254` | 2/3（蓝 19、粉 14 分钟）；没夹紫盘 | 44 分钟 |
| 2026-11-14 16:44 | `v1_1114_1644` | 0/3；蓝盘被挤走，操作员停录 | 约 10 分钟 |

更早的结果（用的是另一套命令链）、每次失败的原因见 [`docs/experience.zh.md`](docs/experience.zh.md)。哪些能力真机上跑过、哪些没跑过见 [`docs/validation.zh.md`](docs/validation.zh.md)。

**注意**：本目录的代码是对 2026-11-14 真机上跑的代码的重新整理（改名、分目录、去掉写死的地址和密码）。机器人上的控制器在那次成功之后、2026-11-20 又改过（夹爪限速 4.0 → 1000）；本包带的是 11-14 的值 4.0，另加了注释和 URDF 兜底路径（见 [`docs/script_inventory.zh.md`](docs/script_inventory.zh.md)）。整理后的版本要在真机上完整跑通一次才算验证过。

## 局限

- 只在一个场景、一组盘子上做成过；3/3 只出现在一条录制里，复现性没验证。
- 起始手高、内收量这些是当天的经验值；同一天白天和傍晚就不一样（原因没查清）。
- 头部相机的横向感知可能偏 8–9 cm，只用来粗对位；精对位靠智能体看手腕图。
- 里程系数每天要校验；直行打滑没有实时检测；航向读数会漂、会跳。
- 一只盘 16–23 分钟。3/3 那条 64.4 分钟的录制里，等智能体出结果占 33.8 分钟。
- 底盘不能横移，换位置要"转 90° → 直行 → 转回"，慢。
- 依赖操作员在场和急停兜底。

## 许可

Apache-2.0，与本仓库一致。控制器使用 `unitree_sdk2py`，遵循其自身许可。
