# 简报：关门（固定）

[English](door_close.md) | 中文

小 skill：`references/jobs/door_close.zh.md`。大约 6 分钟。左手一只手。机器人在走廊开关前（刚关完灯），双臂下垂、两手空，右扇门开着、灯已灭。

**顺序（每条一次）：**

1. `mr.sh door in 0.42 0.49`，再发 `mr.sh door here`。读 `door here` 的三个数：歪超过 3° → `mr.sh turn N`，再发 `mr.sh door here`；门里不到 0.39 m → `mr.sh drive 0.0N`，再发 `mr.sh door here`（补到 0.41）。
2. `door cpre left`。
3. `door cgrip 0 0 0 ins 50 look` → `door cgrip 0 0 0 ins 68`（9–15 mm = 夹住；报 `tall end`：`door cgrip 30 0 0 ins 68`）。
4. **夹住马上发，一秒不多停：** `mr.sh door cpull -16 xt 0.40`，再发 `mr.sh door cpull -16 xt 0.40`，再发 `mr.sh door cpull -16 xt 0.40`，再发 `mr.sh view 0.25 0.45`，再发 `mr.sh keep door_held`。
5. 读三条结果行的 `base backed`：**最后两条都不到 0.02 m = 拉不动了**。还有一条退了 0.02 m 以上：原样再发 `door cpull -16 xt 0.40`，直到连着两条不到 0.02 m。（"一直往后拉！到拉不动"。）**拉不动之前不松手。**
6. 打开 `door_held` 那张：两扇门齐平、中缝不透光、左手还夹着把手。
7. `mr.sh door crel`，再发 `mr.sh down`，再发 `mr.sh status`。

**不做的**：不凭图里"看着关上了"就松手——门还开着 3–4° 的缝图里看不出来，松手的条件是第 5 步；夹着把手不停着想。

**算成**：第 5 步拉不动 + 第 6 步的图里中缝不透光。
