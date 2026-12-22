# 简报：倒着的空瓶扔桶（固定）

[English](bottle.md) | 中文

小 skill：`references/jobs/bottle.zh.md`。大约 8 分钟。倒着的 = 空瓶。机器人在瓶子旁边的桌边，双臂下垂；垃圾桶在你自己标的那个点（名字在"开始"消息里）。

**顺序（每条一次；命令的写法照小 skill）：**

1. `view 0.5 0` → `point U V 27` 点瓶底那一端 → `point U V 27` 点瓶盖那一端。
2. `pick pp lying`（要指定手就 `pick pp left lying`）→ 打开 `wrist_pre.jpg`，偏了 `pick go U V`（最多两轮）→ `pick go`。
3. 打开 `peek/head.jpg`：瓶子立在命令选的那只手里（`plan:` 那一行和结果行里写着是哪只），瓶口朝上。`keep lying_grasp`。
4. `go <你自己标的垃圾桶那个点>` → `view 0.57 0` → `point U V -435` 点桶口中心（结果行应写桶沿离地的高度上下）→ `bin X Y`（抄上一条打印的 x y）。
5. `drop left|right`——拿着瓶子的那只手。
6. `mr.sh view 0.57 0`，再发 `mr.sh keep bin_after_drop`，再发 `mr.sh down`，再发 `mr.sh front`，再发 `mr.sh status`。

**丢完就走**（"丢完垃圾直接走就行了"）：只留第 6 步那一张，不再拍桶左、桶右。**"刚才拿着瓶子的那只手空了；桶前、桶左、桶右三面地面没有瓶子" = 进了**，`DID` 这样写并写明是哪只手。地上有瓶子：照实写掉在哪一侧，交回，不去捡。

**算成**：刚才拿着瓶子的那只手空（报告里写明是哪只手），确认图里桶周围地面没有瓶子。
