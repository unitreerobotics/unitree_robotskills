---
name: g1d-r1d-navigation
description: "通过自然语言指令驾驶 Unitree R1-D / G1-D 轮式底盘：Agent 观察相机画面，经 MCP 工具下发 move、turn、submit_sequence 或 navigate_to 动作，含雷达安全层与离线 stub 干跑。用于室内行驶任务，如走到地标处、返回已保存点位、按航点巡航等（R1-D / G1-D）。"
compatibility: "离线 stub 与预览需 Python 3.10+；真机模式要求机器人在同一局域网、受支持的 MCP 宿主（默认 DeepSeek-Harness）与支持图像输入的大模型 API 密钥。"
---

# R1-D / G1-D 自然语言导航

[English](SKILL.md) | 中文

本技能的安全边界：[safety.zh.md](safety.zh.md)。

安装、部署、工具语义与配置见 [README.zh.md](README.zh.md)。

通过自然语言指令驾驶 R1-D / G1-D 轮式底盘。Agent 读取相机画面、选择运动动作、并在闭环中核验结果。离线 stub 提供与真机一致的工具签名与返回字段，无需硬件即可干跑。

## 运动前

确认任务已获授权、行驶区域已清空、操作者可以随时让机器人停止。首次运行保持默认速度（0.3 m/s）。`stop` 工具不能替代硬件急停。[安全说明](safety.zh.md)

## 操作

1. 用 `scripts/start.sh` 启动（干跑用 `stub` 目标；`r1d` / `g1d` 须与实际机型一致），或将任意 MCP 宿主直接接到 `src/navi_agent/navi_mcp_server.py`。[README.zh.md](README.zh.md)
2. 运行 `observe` 查看当前画面，识别目标与净空。用 `get_status` 查看雷达走廊与扇区净空；仅当 `get_localization` 的 `ok` 为真时才可作为位置依据。永远不要把 `get_odometry` 当作到达依据。
3. 从当前证据中选择一个运动动作：离散步用 `move` 或 `turn`，连续运动用 `submit_sequence`。遵守文档限制（平移 ≤ 5 m；转向 10°–360°；G1D 0.5 / R1D 1.0 m/s）。
4. 每次动作后检查返回画面。出现 `status="blocked"` 或 `spin` 提醒时，重新观察并换方向或停止。用 `update_tasks` 与运动工具并行更新任务看板。
5. 返回已标记点位：先用 `save_place` 保存，再调用 `navigate_to`（G1D 使用机载 SLAMWARE 规划器），或用 `list_places` 配合手动驾驶（R1D）。用 `get_localization` 确认到达，不要用里程计。
6. 从最终观察核验结果：机器人已停稳、到达位姿与指令一致。运行 `stop` 清空序列并取消导航。证据不足时如实报告未核验的结果。

## 无硬件验证

```bash
python -m src.main --instruction home        # 符号化航点预览，不连机器人、不调模型
python -m unittest discover -s common/tests -t . -p 'test_*.py'
python -m unittest discover -s tests -t . -p 'test_*.py'
(cd src/navi_agent && python -m pytest -q)   # 真机运行时测试，不需要硬件
```

真机验证不在自动化测试范围内；上机前请按 README 现场检查清单与仓库安全说明逐项确认。
