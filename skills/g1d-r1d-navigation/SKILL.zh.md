---
name: g1d-r1d-navigation
description: 通过 MCP 工具按自然语言目标驾驶 Unitree G1-D / R1-D 轮式底盘，每一步都依据相机画面和雷达状态判断：启动离线 stub 或真机 sidecar、运动前检查状态、在离散动作/速度序列/地图导航之间选择、处理雷达拦停和原地打转提醒、标记点位并返回、只报告经过核验的到达。用户要求机器人去某处、探索、巡航或返回，或要求启动、自检、排查这套导航系统时使用。
license: Apache-2.0
compatibility: Python 3.10+。离线 stub 不需要机器人。真机模式需要主机接入机器人内网、安装 unitree_sdk2_python（R1-D 另需 GStreamer）、一个 MCP 宿主和支持图像输入的模型。
---

# G1-D / R1-D 自然语言导航

[English](SKILL.md) | 中文

本技能的安全边界：[safety.zh.md](safety.zh.md)。安装、配置和完整工具说明见 [README.zh.md](README.zh.md)；本文件说明 agent 怎么工作。

所有命令在本技能目录下运行。真机服务 `src/navi_agent/navi_mcp_server.py` 与离线 stub `src/navi_agent/tools/stub_mcp_server.py` 提供相同的工具、名称和返回字段；在 DeepSeek-Harness 里工具名为 `mcp__robot__<name>`。由 agent 看图并决定每一次运动；服务端负责参数限幅、雷达反射层、看门狗和执行。本技能里没有任何程序会自己把机器人开到目标。

## 选择任务与阅读材料

- **不连机器人先跑通流程**：README 第 2 节。`scripts/start.sh` 等同于 `gpt stub`；`--dry-run` 只打印命令，`--headless "<指令>"` 不开网页、单次运行。
- **首次上真机或换新场地**：README 第 3 节——SDK、`src/navi_agent/config.yaml`（至少确认 `net` 和 `camera.host`）、只读相机自检，然后 `scripts/start.sh real`（R1-D）或 `scripts/start.sh real g1d`。`r1d`/`g1d` 参数选择 persona，必须与实际机型一致。第一次运动前，和用户逐项过一遍[现场检查清单](README.zh.md#36-现场检查清单)。
- **G1-D 地图导航**：README 第 3.5 节。默认关闭，需要先用厂商工具建好场地地图。
- **接入其他 MCP 宿主**：README 第 10 节。把 `host/navi-persona-<g1d|r1d>.txt` 作为模型的系统提示词。
- **故障**（无画面、雷达 `no_data`、预检 `*_stale`、`stalled`）：README 第 12 节及其中的诊断工具。工具要求先停服务时，先停服务。

阅读文档、修改配置或运行 stub，都不代表获准驱动真机底盘。只有在用户明确提出运动任务、并确认有人守在硬件急停旁时才运动。

## 两种机型

| | G1-D | R1-D |
|---|---|---|
| 相机 | 单目视频流；画面中底盘的白色弧形可用来判断距离 | 头部左眼；每帧给出约 66° 的视角用于判断距离，以及约 105° 的全幅画面用于搜索 |
| 雷达 | SLAMWARE 2D 扫描；默认 `navi.lidar.require: false`，扫描断流时不会阻止前进 | 底盘前方 Mid-360；能看到近处约 5 cm 以上的物体，看不到视野上沿以上的悬空物；数据缺失时禁止前进 |
| 序列速度上限 | 0.5 m/s，0.5 rad/s | 1.0 m/s，0.4 rad/s |
| 返回点位 | `navigate_to`，由机载规划器执行 | `list_places` 给出距离和方位，用运动工具开回去（不支持 `navigate_to`） |

两种机型 `move` 的默认速度都是 0.3 m/s，首次运行保持默认值。

## 驾驶循环

1. **运动前检查。** `get_status` 中 `robot_connected`、`camera_connected`、`lidar.ok` 都必须为 true。把指令拆成子任务，用 `update_tasks` 展示；之后随运动调用一起重新提交完整列表。
2. **观察。** 调用 `observe`，找出目标、与底盘同宽的可通行走廊、行人、低矮物体和玻璃。报画面过期时重新观察，绝不依据旧画面行动。
3. **只选一种运动方式。**
   - `move`（`forward`/`backward`，最多 5 m）和 `turn`（10°–360°，正值左转）：用于短距离对准和狭窄空间，阻塞执行并返回停稳后的画面。
   - `submit_sequence`：用于开阔区域、走廊和绕障的连续行驶，立即返回运动中拍到的画面。当前计划执行完之前要提交下一段，否则序列看门狗会让机器人减速停车。
   - `navigate_to`：只用于已保存的点位，且仅限开启了导航的 G1-D。返回 `running` 只表示目标已受理；轮询 `navigation_status`，直到 `state=arrived` 且 `active=false`。
   `navigate_to` 进行中，其他运动工具会被拒绝；`stop` 在任何模式下都可用。
4. **每个结果都看完再做下一步。** `status="blocked"` 表示雷达拦停了前进：重新观察，换一条路线或停止，不要朝同一方向硬推。出现 `spin` 提醒表示原地累计转了 360° 却没有离开原位：选定一个方向开出去。导航返回的 `stalled`、`timeout`、`fault` 都算失败。后退和原地转向不受雷达保护，执行前先看清楚。
5. **标记与返回。** 只有在静止、且 `get_localization` 报 `ok=true` 时才调用 `save_place(name)`。R1-D 用 `list_places` 中的 `distance_m` 和 `bearing_deg`（正值为左）开回去。`get_odometry` 只是指令积分，不能作为到达依据。
6. **收尾。** 调用 `stop`，再观察一次，把子任务标为 `done` 或 `dropped`，然后汇报。

## 何时停止

- 用户说停、说撞了或说先别动：立即调用 `stop`，再暂停任务目标（DeepSeek-Harness 中为 `update_goal(pause)`）。界面上的停止按钮只会结束模型推理，正在执行的序列会继续，直到跑完或被看门狗刹停。
- 每条路线都反复被拦、定位报 `lost`、相机或雷达断开、工具返回无法解释的错误、有人站在路径上且距离不到约 1 m：停止并汇报。
- 画面无法排除雷达可能漏检的障碍（见下）时，停下来，不要猜。

## 已知限制

- 雷达盲区：机器人正后方；贴地物体，如线缆、门槛（R1-D 上低于约 5 cm 的都看不到）；玻璃和镜面；R1-D 看不到悬空物——0.5 m 处高于约 0.4 m、1 m 处高于约 0.6 m 的物体。底盘能钻过去，不代表上半身也能过。
- R1-D 雷达窗口被遮挡，或障碍物距前沿不到 3 cm 时，可能被当成畅通。
- R1-D 雷达 SLAM 没有回环检测，长时间运行会累积误差，在从未到过的区域无法定位。
- `stop` 是软件停止，只有硬件急停才是可靠保障。

## 汇报

汇报实际执行的动作、最后一帧画面显示的情况、可用时的最终定位、每个子任务的状态，以及运行日志路径（`logs/run-<timestamp>.jsonl`）。画面和定位没有同时确认到达时，说明目标未经核验；没有亲眼确认的到达，绝不报告为已到达。

## 离线检查

```bash
python -m src.main --instruction home                          # 符号化预览：不连机器人、不调模型
python -m unittest discover -s common/tests -t . -p 'test_*.py'
python -m unittest discover -s tests -t . -p 'test_*.py'
(cd src/navi_agent && python -m pytest -q)                     # 运行时测试，不需要硬件或 SDK
(cd host/navi-observer && node --experimental-strip-types --test *.test.ts)   # Node >= 22.6
```

这些检查不能代替有人监护的真机运行。
