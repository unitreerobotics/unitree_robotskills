# 架构

[English](architecture.md) | 中文

## 1. 分层

```
笔记本                                   机器人电脑（NX）
┌──────────────────────────┐            ┌──────────────────────────────────────────┐
│ scripts/mr.sh            │  ssh /     │ src/d4run.py  → src/mr.py（动词）        │
│  .env（地址、密码、MAC） │───────────▶│   ├─ src/mrlib.py   机器人对象、状态      │
│ scripts/mrd.py 常驻连接  │  端口 8096 │   ├─ src/mrarm.py    逆解、碰撞、姿态表   │
│ scripts/mrf.py 快速通道  │  端口 8094 │   ├─ src/mrsee.py    头部双目、点、俯视图 │
│ scripts/watch_job.sh     │            │   ├─ src/mrmap.py    雷达建图、定位       │
│  读 runs/cmd_live.log    │            │   ├─ src/mrnav.py    找路、窄道           │
│ peek/  ← 每条命令的图    │◀───────────│   ├─ src/mrdoor.py   门、开关             │
│ runs/  ← 命令日志        │   sftp     │   └─ src/sc.py, cams.py, r1model.py, kin.py
└──────────────────────────┘            │        │ 127.0.0.1:7777                    │
                                        │        ▼                                 │
                                        │ src/r1ctl_ff.py  实时控制器（占有电机）   │
                                        │ src/r1c.py       控制器客户端             │
                                        └──────────────────────────────────────────┘
                                                 │ rt/lowcmd（上身）  rt/cmd_vel（底盘、升降）
                                                 ▼
                                             R1-D 本体
```

- **笔记本**只发命令、收图、读日志。`mr.sh` 把动词、参数拼成机器人一侧的一行命令（`python $R1D_PKG/src/d4run.py $R1D_PKG/src/mr.py <动词> …`），经 ssh 送过去；命令结束后把机器人 `peek/` 里变了的图拷回笔记本 `peek/`，并在 `runs/cmd_live.log` 写一行。
- **常驻连接**（`mrd.py`）让命令和拷图共用一条 ssh；没起时每条命令重新登录一次，慢约 6 秒，结果一样。**快速通道**（`mrf.py`）把"发命令 + 拷图 + 写日志"合成笔记本上的一个进程。
- **机器人一侧**每条动词是一个进程：`d4run.py` 包住 `mr.py`，让发给控制器的停止能结束它（每条运动命令前先看控制器最近有没有"操作员停止"事件，或控制器的 `stop_n`（客户端停止计数）自本进程启动以来变没变）。
- **控制器**（`r1ctl_ff.py`）是独立的实时进程，独占电机；动词通过 `r1c.py`（TCP 7777）发关节目标、底盘速度、升降高度，等它做完。

## 2. 一条命令的流程（以 `pick pp left 70 pen` 为例）

1. `mr.sh` 拼出机器人一侧的命令，带上环境（厂商环境、`R1D_PKG`、`R1D_CTL_HOME`、`R1D_MR_HOME`、相机快照服务的地址）。
2. `mr.py` 的 `Task()` 建一个 `mrlib.Bot`：连控制器、读标定模型（`src/model.json`）、读 `state.json`。
3. 动词 `pick`：先 `mrlib.need_rec()` 问 8099 端口的相机快照服务（`/rec/status`）在不在录，没在录就报 `RECORDING NOT RUNNING - refusing to move the robot`、动词本身不发动作；然后规划这次夹取。
4. 靠桌：`mrnav` / `mrmap` 给底盘目标，`mrarm` 算手臂姿态（逆解 + 躯干、底盘、桌子、另一只手的碰撞检查），`Bot.move` 发给控制器并等到位。
5. 停在笔上方 9 cm：`Bot.peek("wrist_pre")` 从相机快照服务取一张右腕 / 左腕的图存到 `peek/`，结果行 `PICK DONE WAITING …`。
6. agent 读 `peek/wrist_pre.jpg`，发 `pick go U V`：程序按像素算出横向修正，再拍一张、还是 `WAITING`。
7. `pick go`：下去、合爪（`Bot.close_on` 读到手指停住为止）、提 9 cm（侧夹瓶子提 5 cm）、回携带位；结果行带合爪宽度。
8. `mr.py` 结束时把头回正（`view` `point` `status` `todo` `bin` `mark` `here` `wall` `stops` `nogo` 之后不转，夹取停在预备位时也不转）、存 `state.json`、在 `log.jsonl` 记一行（动词、参数、成没成、耗时）、留一张头部图——`status` `scan` `patrol` `todo` `inspect` `view` `point` `bin` `floor` `site` `search` `survey` `wall` `stops` `nogo` 之后和空跑里不留。
9. `mr.sh` 把 `peek/` 里变了的图拷回笔记本，写 `runs/cmd_live.log`。

## 3. 状态文件

| 文件 | 在哪 | 内容 | 谁写 |
|---|---|---|---|
| `state.json` | `$R1D_MR_HOME` | 场地（桌高、靠桌间隙、`map_only`）、地图坐标系、点位、垃圾桶登记、每只手拿着什么、上一次扫描、待办（`todo`）和巡视状态（`patrol`）、门洞 / 把手 / 开关的测量 | 每条动词结束时（`mrlib.jsave`） |
| `data/map.npz`、`data/map.json` | `$R1D_MR_HOME` | 雷达点云地图和元数据 | `survey`（本包的整趟不发） |
| `data/nogo.json` | `$R1D_MR_HOME` | 禁入区矩形 | `nogo` |
| `data/seeds_left_v1.npz` | `$R1D_MR_HOME` | 手臂逆解的随机种子表（第一次用时生成，约 40 秒） | `mrarm.seed_table` |
| `log.jsonl` | `$R1D_MR_HOME` | 每条动词一行：开始时间、动词、参数、成没成、耗时、结果行 | `mrlib.run` |
| `peek/*.jpg` | `$R1D_MR_HOME` → 笔记本 `peek/` | `view`（带刻度的头部图）、`head`、`wrist_pre`、`wrist_grasp`、`into`、`gather`、`map`、`stops` … | 动词里 `Bot.peek` |
| `runs/cmd_live.log` | 笔记本 | 每条命令一行：时间、谁、用时、命令、结果行 | `mr.sh` / `mrf.py` |
| `runs/cmd_seen_<谁>`、`runs/cmd_busy_*` | 笔记本 | "还活着"和"有命令在跑"的标记 | `mr.sh` / `mrf.py`；`watch_job.sh` 读 |
| `rest_pose.json`、`log/*.jsonl` | `$R1D_CTL_HOME` | 控制器：手臂自然下垂的姿态；每条命令、每个事件的 10 Hz 记录 | 控制器 |

`state.json` 里"每只手拿着什么"是程序记的账，不是传感器读数：夹完要看图确认手里有没有。

## 4. 感知：谁量、谁认

- **雷达**（`mrmap.py`、`lidar_reg.py`、`livox_cap.py`）：建图、定位、找路、量墙和门洞、找桌沿和椅子。
- **头部双目**（`cams.py` 取原始帧，`mrsee.py` 校正、对齐、算深度）：`view` 拍图，`point U V` 把像素换成桌面坐标（给高度时取视线和"桌面上方 H"那个平面的交点），`scan` 出俯视图。
- **腕部相机**（从相机快照服务取的快照）：手停在东西上方时看"东西在两指之间吗"，只用来修横向。
- **程序不认识东西。** 叫什么、该不该动、夹没夹住、放进去了没有，由 agent 看图判断。

## 5. 动作的规矩（写在代码里）

- 夹取、放置、推之前做可达和碰撞检查（`reach()`、`go_arm()`）；不冲着东西去的动作（`down`、`start`、`home`、`park`、`front`、`drive`、`turn`、升降）不做。腰限制在 ±0.55 rad；头部俯仰 −0.09 … 0.57 rad。
- 伸手是三段：到目标上方 → 直下 → 原路抬起；控制器用最小加加速度轨迹，不做小步微调。
- 夹爪合拢读到手指停住为止；推册子先让指尖压到桌面再推。
- 走动、巡视时双臂下垂；干活才抬臂；头看完回正，底盘不带着转过的头走。
- 底盘速度上限 0.50 m/s、0.70 rad/s，起步缓升；`go` 每段按沿途离东西多远选速度。
