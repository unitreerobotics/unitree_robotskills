# 简报：补水（固定）

[English](water.md) | 中文

小 skill：`references/jobs/water.zh.md`。大约 12 分钟。右手捏盖提出 → 换到左手 → 放到总管说的那个座位右手边。机器人从上一件活结束的地方出发，双臂下垂、两手空。

**顺序（每条一次；命令的写法照小 skill 第 1–13 步）：**

1. `go <你自己标的水那个点>` → `view 0.50 0` → `point U V` 点要取的那只瓶盖（挑法照小 skill 第 2 步；躺着的不取）。
2. `pick p right neck`（靠过去）→ `view 0.57 0` → `point U V` 同一只瓶盖 → `pick p right neck`（手到瓶盖上方）。
3. 打开 `wrist_pre.jpg` → `pick go U V`（一般一轮）→ `pick go`（提出）。
4. `handover` → 打开左腕 `wrist_pre.jpg` → 偏了才 `pick go L R` → `pick go`（左手夹住）→ 打开 `peek/head.jpg`：瓶子立着在左手里。
5. `go <你标的、总管说的那个座位旁边的点>`。**到了不靠桌：不发 `scan`、不发 `near`**（"每次放水为什么先往前，最后退回来再放置""可以到点位直接放"）。
6. `view 0.5 0` 看椅子在哪 → **沿桌边朝椅子那侧 `go` 一次 20–25 cm**（只改沿桌边那个坐标）→ `view 0.5 0` 重新看 → `point U V 0` 点落点：**紧挨右扶手外侧、离桌沿 5–15 cm、周围 6 cm 内没有别的东西**。落点以图为准；沿桌边那个坐标取够得着的、最靠椅子的一点（比 +0.24 还靠中间就重拍）。**落点以图为准。夹着瓶子不停着想。**
7. `place left p`。
8. `mr.sh view 0.5 0`，再发 `mr.sh keep water_placed`，再发 `mr.sh down`，再发 `mr.sh front`，再发 `mr.sh status`。

**算成**：确认图里瓶子立在那个座位的右手边、旁边的东西没碰乱。
