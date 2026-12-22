# 简报：笔进笔筒（固定）

[English](pen.md) | 中文

小 skill：`references/jobs/pen.zh.md`。大约 9 分钟。左手。机器人在笔旁边的桌边，双臂下垂；**笔筒在哪一端看当场的图**（`view` 里看它在桌子哪一头，从你站的地方绕过去该怎么走）——夹住后去它那一端放。

**顺序（每条一次）：**

1. `view 0.5 0` → `point U V 0` 点笔的一端 → `point U V 0` 点另一端。**这一步趁手臂还没抬、笔没被挡住的时候做**：量出的长度该在 14 cm 上下；只有 7 cm = 只点了露出来的半截，重拍重点。→ `near p 0.46`（只靠这一次）。
2. 靠桌后笔被自己的手挡住是**正常的**：不再转头拍、不再点头部图。直接 `pick pp left 70 pen`——它把左手摆成往下抓的姿势、停在笔上方 9 cm，存 `wrist_pre.jpg`。被拒（`cannot get there` / `different arm posture` / `off by` 5 cm 以内）：**先看第 1 步量出的 y 中点**——> +0.28 = 站偏了：不试 90/50，`down` → 沿桌边挪到中点 ≈ +0.20 → `view` 重新点两端 → 再 `pick pp left 70 pen`；y 在 +0.10…+0.28 里才空跑 `90`、再 `50`，哪个有解发哪个。
3. 打开 `peek/wrist_pre.jpg`：**只看这一张**把笔对到两指正中，`pick go U V` 一次（最多两轮）。笔在两指之间 → 第 4 步。
4. `pick go` → 打开 `peek/head.jpg`：笔在左爪里、桌上原处没有了。`keep pen_held`。
5. `go <你标的、笔筒所在那一头的点>` → `view 0.5 0` → `point U V 0` 点筒底靠近你的那一沿。打印的 |y| 不超过 8 cm 就不挪 → `near p 0.41`。
6. `view 0.57 0` → `point U V 0 cup`（还是筒底近沿）。
7. `into left cup hold dx 40 dz 110 hang 71 lift 450`。
8. `view 0.57 0` 看一张（看得到一侧筒沿、筒立着）→ **30 秒内** `into left drop`。**绝不往下送**（筒很轻）；笔明显在筒口外才 `into left nudge DX DY 0` 水平挪一次。
9. `mr.sh view 0.57 0`，再发 `mr.sh keep pen_in_holder`，再发 `mr.sh down`，再发 `mr.sh front`，再发 `mr.sh status`。

**不做的**：旁边立着的水、笔筒不 `thing` 登记；不为几厘米发 `go`；不发 `into left back`。**垂臂不在桌边做**：手边紧挨椅子就 `go` 到沿桌边没有椅子的地方再 `down`。

**算成**：确认图里笔在筒里、筒立着、桌上和地上没有掉出来的笔。
