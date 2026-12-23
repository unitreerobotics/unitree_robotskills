# R1-D：用微波炉加热面包

[English](README.md) | 中文

Agent 的工作流程见 [SKILL.zh.md](SKILL.zh.md)。

一台 R1-D 轮式人形机器人（双手 Dex1 夹爪）一次完成整个任务：

1. 开到微波炉前，开门，从台面上取面包盘，放进炉内，关门，启动加热。
2. 一分钟后开门，取出盘子，关门。
3. 开到餐桌前，把盘子放下。

底盘由 agent 看头部相机画面来开；手上的活固定分成 9 个步骤。

- 每一步都从头部图像里拟合微波炉、门和盘子的模型来测量，不用深度相机。
- 手臂的每个动作都基于 R1-D 官方 URDF 做 IK 规划，并检查不会碰到机器人自身。

<p align="center">
  <a href="https://www.bilibili.com/video/BV1MRCtzHEDW/"><img src="../../assets/r1d-microwave-bread/preview.zh.webp" alt="演示：完整一轮" width="100%"></a><br>
  <sub>完整一轮（加速播放），点击看视频。</sub>
</p>

这套方法是在一台真机、一个厨房里摸索出来的，作为参考公开。真机试验中得到的经验（包括失败）写在 [references/lessons.zh.md](references/lessons.zh.md)。在新的真机上请先一步一步测试，见「真机首次运行」。

## 硬件和场景

| 部件 | 说明 |
| --- | --- |
| 机器人 | R1-D（轮式底盘、升降、腰、两条 7 自由度手臂、云台头部） |
| 夹爪 | 双手 Dex1。左手开关门，右手拿盘子。 |
| 相机 | 头部相机（拟合只用它）；腕部 USB 相机，名字写在 `config/robot.yaml` |
| 底盘位姿 | 轮速里程计（`rt/state_vel`）加 IMU 航向（`rt/secondary_imu`）；没有激光雷达，也没有地图。**底盘必须处在中速挡**：轮速读数是归一化值，按该挡位的最高速度换算。 |
| 微波炉 | 放在台面上，门铰链在左，控制面板在门的右侧，门上有把手杆 |
| 盘子 | 圆盘，盛着面包，放在微波炉右侧的台面上 |
| 餐桌 | 透明玻璃桌面，高 0.39 m |

## 准备

以下各项和 MCP 服务本身都在 R1-D 内置的 Orin NX 上运行：服务在这台电脑上读取头部相机的视频流（UDP 5002）和 USB 腕部相机。

1. **Python 3.10+**，然后 `pip install -r requirements.txt`。
2. **GStreamer**：头部相机的 H.264 视频流和 USB 腕部相机都靠 `gst-launch-1.0` 读取，不装就没有图像：

   ```bash
   sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-libav
   ```

3. **机器人 SDK**：从仓库安装 [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) 和 CycloneDDS。Orin NX 要能通过 `--nic` 指定的网卡访问机器人的 DDS 网络。
4. **R1-D URDF**：首次启动时用 git 从 Unitree 的 `unitree_ros` 拉取。版本固定在一个 commit，并校验 checksum，存放在 `R1D_ASSETS`（默认 `~/.cache/agentlib/assets`）。没有外网的机器，要把这个目录从别的机器拷过来。
5. **标定文件**，放在 `R1D_CALIBRATION`（默认 `~/.config/agentlib/calibration`）：
   - `r1d_head.json`（必需）：头部相机的内参、畸变，以及它在头部 link 上的位姿。
   - `r1d_left_wrist.json`、`r1d_right_wrist.json`：腕部相机。
   - `r1d_joint_offsets.json`：编码器零位偏差。
   - `r1d_base_tilt.json`：机器人站立时的倾斜。

   文件格式见 [src/robot/calibration.py](src/robot/calibration.py)。本 skill 不包含标定工具，这些文件需要你按上述格式自行准备。标定结果只对应一台机器人：换一台 R1-D，可能需要重新标定。没有头部标定，任何步骤都无法测量。

## 启动 MCP 服务

agent 的工具由一个常驻进程通过 stdio 提供，整个任务期间都不能退出，原因有两个：

- 手臂靠这个进程持续发出的指令流保持姿态；
- 底盘位姿是里程计，进程启动时从零开始。

```bash
python src/server.py --nic eth0 --log runs/task.jsonl
```

`--log` 会把每次工具调用和每个步骤以 JSON 行的形式追加到日志里。任何能运行 stdio 服务的 MCP host 都可以接入。Claude Code 的接法：

```bash
MCP_TOOL_TIMEOUT=900000 claude mcp add r1d-microwave -- python /path/to/src/server.py --nic eth0
```

用 JSON 配置的 host：

```json
{"mcpServers": {"r1d-microwave": {"command": "python", "args": ["/path/to/src/server.py", "--nic", "eth0"]}}}
```

- **要允许工具调用耗时较长。** 一个步骤最长阻塞约 7 分钟，第 6 步还要先等加热结束。请把 host 的工具超时设为至少 15 分钟。Claude Code 用 `MCP_TOOL_TIMEOUT` 设置，单位是毫秒，见上例。
- 然后把 [SKILL.zh.md](SKILL.zh.md)（或 SKILL.md）作为 skill 或指令交给 agent。

## 真机首次运行

全程有人守在急停旁。按下面的顺序进行，每一项检查通过后再做下一项：

1. 只调 `get_status`：确认没有电机故障，升降、手臂、头部的角度都正常。
2. 调 `observe`：头部图像清晰，并且是当前的画面。
3. 检查里程计：`move(0.5)` 后用卷尺量实际距离，应走直线，误差在几个百分点以内。`turn(90)` 必须向**左**转 90°，误差在几度以内。距离不对，说明底盘不在中速挡。直行走成弧线，或转角偏差超过几度，问题多半在 IMU 航向的正负号（代码假设逆时针为正）或腰转角的扣除：先停下，在 `src/robot/r1d.py` 里检查这两处。
4. 把机器人放在微波炉前，逐个执行步骤。每一步都先看结果和画面，再执行下一步。
5. 最后测试开到餐桌和第 9 步。

## 安全

本技能的安全限制见 [safety.zh.md](safety.zh.md)。所有技能共同遵守的要求见仓库 README 的[安全](../../README.zh.md#safety)一节。

## 目录

| 路径 | 内容 |
| --- | --- |
| [SKILL.md](SKILL.md)、[SKILL.zh.md](SKILL.zh.md) | agent 的工作流程：顺序、两段驾驶、在餐桌前停车、失败处理 |
| [references/lessons.zh.md](references/lessons.zh.md) | 真机经验，按步骤整理 |
| `config/scene.yaml` | 微波炉、台面、盘子、餐桌的尺寸 |
| `config/steps.yaml` | 各步骤的调参值 |
| `config/robot.yaml` | R1-D 配置：限位、预设姿态、相机、底盘 |
| `src/server.py` | MCP 服务：observe、move、turn、stop、get_status、run_step |
| `src/steps/` | 任务本身：`sequence.py`（9 个步骤）、`microwave.py`、`plate.py`、`table.py`、`moves.py`（共用的动作）、`scene.py`、`world.py`（测到了什么、测量时底盘在哪里）、`runtime.py` |
| `src/perception/` | 在头部图像中拟合微波炉、门和盘子（`measure.py`）；相机帧 |
| `src/motion/` | 步骤调用的工具：IK 规划、带力限的移动、底盘移动、自碰撞和视线检查 |
| `src/robot/` | 通过 DDS 控制 R1-D：手臂、夹爪、升降、腰、头部、相机、里程计底盘；以及模型、URDF 资源、标定、配置 |
| `tests/` | 不需要真机就能跑的测试：`python -m pytest -q tests` |
