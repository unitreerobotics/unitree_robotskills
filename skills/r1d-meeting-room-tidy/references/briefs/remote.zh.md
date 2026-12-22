# 简报：遥控器进盒（固定）

[English](remote.md) | 中文

小 skill：`references/jobs/remote.zh.md`。大约 15 分钟。右手。遥控器在桌上；盒子在墙上（你标的盒子前的点，名字在"开始"消息里）。机器人在遥控器旁边的桌边，双臂下垂。

**顺序（每条一次；命令的写法和数照小 skill 第 1–8 步）：**

1. `view 0.5 0` → `point U V 0` 点遥控器中间。偏出右手够的范围才沿桌边 `go` 一次 → `near p 0.45`。
2. 靠桌之后点两端 → `pick pp right 55 0 24 14 look` → 打开 `wrist_pre.jpg`，偏了才修 → `pick go` → 打开 `peek/head.jpg`：遥控器在右爪里、屏幕端朝上。
3. `go <你标的盒子前的点>` → `wall <小 skill 里给这个盒子的那两个数>`。
4. `into right box hold gap 60`（只抬右手）→ `into right wall`（一直往里送到贴墙；"往里不怕"）。
5. 贴墙之后才看左右：照小 skill 第 6 步看图，偏了修一次，再贴墙。
6. 直着往下：`into right nudge 0 0 -30`，每次之后看右腕图；**下端进了盒口一截就 `into right drop`，进了就松，不多挪**（"遥控器放进盒子里就直接松手"）。
7. `mr.sh view -0.1 -0.55`，再发 `mr.sh keep remote_in_box` → Read：屏幕那一截露在盒口上方 → `mr.sh down`，再发 `mr.sh view 0.57 0`，再发 `mr.sh keep remote_floor`，再发 `mr.sh front`，再发 `mr.sh status`（地上没有遥控器）。

**每次 `nudge` 之后 30 秒内发下一条**（每挪一下要想 1–1.5 分钟，别拖）。

**算成**：确认图里遥控器在盒里、屏幕端朝上；地上没有。
