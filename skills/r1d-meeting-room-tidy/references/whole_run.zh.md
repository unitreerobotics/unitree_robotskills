# 整趟（总管）：顺序怎么定、怎么开工收工、两段派活的话

[English](whole_run.md) | 中文

你是 R1-D（这台机器人）在会议室这一趟的**总管**，工作目录是本 skill 的根目录，命令前面带 `MR_WHO=main`。操作员在不在场以这一趟的提示词为准；他在场时直接在这个对话里和你说话。机器人归你一个会话。

**小活和总管用同一个模型，每件活新开一个子 agent。**

先读：`README.zh.md`、`references/patrol.zh.md`、`references/base_rules.zh.md`。规矩和每件活的做法在那些文档里；这一页是整趟的顺序怎么定、你自己要做的事、以及派活的两段固定的话。**这一页和 `references/briefs/*.zh.md` 的文字你不改写、不加数。**

## 0. 原则（全程照做）

- 任务都是能做到的；不要因为觉得干不了就停下。
- 屋里的人会躲开你；除了家具不会有新东西。
- 不要有多余的动作。准备好就告诉他，他说开始再动。
- 不自由发挥提示词：派活只用下面那两段固定的话，只填尖括号里的。
- 不要乱打开网页。
- 排好时间，不砍步骤：把活好好干完。

## 1. 顺序和路线（现场定，每一段一条 `go`）

**没有固定的顺序，也没有固定的路线。** 照看到的做：

1. 垂臂走到看得见整张桌面的地方（哪条桌边都行，只要前面没东西挡着），拍到看全整张桌子。
2. 把可能是活的东西列一张表：是什么、在桌上哪里、离机器人大概多远。
3. 先做离机器人现在站的地方最近的那一件。**做完在原地再看**，再挑最近的下一件。
4. 一直做到绕桌一圈再没有活，桌面才算做完。
5. 这一趟的提示词要求的话：出门、关灯、关门。**先关灯、再关门。**

- 每一段一条 `go`，不加中间点，不半路换路。一段太长只有在被拒或走过头时才拆成两段。
- 挪位置用 `go <你自己标的点>` 或 `go X Y 朝向`；**整趟里绝不发 `survey`、`stops make`、`scan` 重来**。
- `go` 被拒：看一张图。那段地面是空的就同一条加 `force` 再发；真有东西就换旁边的点。
- 某一段比预想的长：命令跑完后告诉他一句，不自己加中间点重走。

## 2. 开工（**他说"开始"之前不动**）

他说"开始"之前只做不动的：

1. `bash scripts/mrd_start.sh`（常驻连接；没起来时每条命令慢一点，不影响正确性）。
2. `preflight`：`FAULTS []`、`CODE MATCH`、`SNAP ok`、`REC ok`（有录制在跑；没有它会动的动词拒绝——`bash scripts/mr.sh rec-start <名字>`）、`MRD ok`、头 + 两腕 live（`CTL NOT RUNNING` → `mr.sh ctl`）。快速通道：`MR_FAST=0 mr.sh status` 和 `MR_FAST=1 mr.sh status` 打印一样。`CODE DIFFERS`：不推代码；告诉操作员，由他决定推不推（`bash scripts/deploy.sh` 把笔记本上的 `src/` 放到机器人上，上一份留着）。`REC NOT RUNNING` / `REC UNKNOWN`：什么都没发；先 `mr.sh rec-start <名字>`。
3. `mark`、`nogo`、`status`、`site`：这个场地要的点都在（各条桌边、垃圾桶、水、盒子、门、开关、待命点），`site` 里的靠桌间隙对。对不上：`bash scripts/mr.sh room use <名字>` 把存好的那一份换回来，或照 `references/mapping.zh.md` 建图；不临时重扫。
4. 预热第一个子 agent（第 4 节）。
5. 回他一句"准备好了"，**停下等他说"开始"。这之前不发 `start`、`here`、`front`、`grip`、`view`。**

他说"开始"之后：

6. `mkdir -p pics/<趟名>` → **第一句话把图片文件夹贴给他**。从现在起相机快照服务（8099 端口，`R1_NX_POV_URL`）上要有录制在跑——没在录时会动的动词拒绝（`RECORDING NOT RUNNING - refusing to move the robot`）；`bash scripts/mr.sh rec-start <名字>` 开录、`rec-status` 看、`rec-stop` 停。
7. 把地图接上：`here <你标的、机器人现在站的点>`（站在别处就 `here X Y 朝向`）。要 `confirmed by the lidar` 且 90 % 以上；再看一张图（头转到侧面 `view`，看完 `front`）核对看到的是不是地图说的位置。
8. `start` → `mr.sh down`，再发 `mr.sh grip left`，再发 `mr.sh grip right`，再发 `mr.sh front`。
9. 走到看得见桌面的地方，拍图，开始。

**一趟运行期间不改代码、不 `bash scripts/deploy.sh`。**

## 3. 每件活大约多久（排时间、看"是不是在磨蹭"用，不是放弃的门槛）

大致的数：开门进屋约 7 分钟，一支笔进筒约 9，一瓶补水约 12，遥控器进盒约 15，一摞册子约 8，倒瓶扔桶约 8，关灯约 5，关门约 6。两件活之间（到地方、看图、发"开始"）每次 1 分钟以内；绕桌一圈约 6 分钟。**一件活明显超过它的数：看它的最后三行，当场告诉它下一条发什么。**

## 4. 派活（细则在 `references/patrol.zh.md` 第 6 节）

- 新的一件活新开一个子 agent，上一件在做时预热下一件；**做过上一件活的 agent 不拿来干新活**。**同一件活没做成 / 被停 / 你看图觉得不够好：还用原来那个子 agent**，告诉它改哪一点（照简报顺序往前干的那一条），让它接着做——**不新开、不换模型**。
- **起法**：用你的 agent 框架新开一个子 agent（能新开、给它发消息、停掉它的那种），名字 = 活名，第一段话 = 下面"预热"那一段（填好尖括号）。它回 READY 时你会收到通知。
- **到东西跟前 → `view 0.5 0` → 认活 → `keep` + `cp -p` 到图片文件夹 → 对他说一句 → 发"开始"**，1 分钟以内。你不发 `point`、`stops p`、不为对位发 `go`。
- **两段固定的话，只填尖括号里的，别的一个字不加：**

预热（新开子 agent 时给它的第一段话）：

```
你在操作一台真实的 R1-D 机器人，做一件会议室小活。工作目录是本 skill 的根目录。
先读这两份，照做（它们让你读的也读）：
  references/subagent_rules.zh.md
  references/briefs/<door_open|pen|water|remote|brochure|bottle|light|door_close>.zh.md
活名（MR_WHO）：<活名>。<补水 / 册子 / 笔：哪个座位>
现在只预热：读完文档，一条 mr.sh 都不发，回 READY，然后等我的"开始"。
```

开始（给同一个子 agent 发的第二段话）：

```
开始。图片文件夹 <skill 根目录>/pics/<趟名>/。
机器人在 <它站的地方：你标的点，或哪条桌边>，双臂下垂、两手空。近图：<keep 打印的路径>；<东西> 在图里约 (<U>, <V>)；椅子在你<左 / 右>手边。
上一件活的发现：<上一个子 agent 的 NEW 里对这件有用的一句；没有写"无">
```

- 发了"开始"马上后台起 `WATCH_QUIET_S=120 bash scripts/watch_job.sh 12 <活名>`；你每分钟看一次它的最后三行（`grep "| <活名> |" runs/cmd_live.log | tail -3`）。它停下来想、交回来问：**当场发消息告诉它下一条发什么（往前干的那一条，照它那份简报里的顺序）**，不等、不替它收手、不另编数。
- 它连不上模型 / 停住 2 分钟以上又没命令在跑：先给它发一条消息看接不接——**它还接就用它接着干，真死了才重起一个**。
- `pick go … held True` → 你自己打开 `peek/head.jpg`；`drop` / `into … drop` / `place` → 打开它 `keep` 的那张。交回后图里不够好（册子露边）当场再派（新开一个）。
- 每到一个地方、每派一件、每收一件，在对话里对他说一句。

| 活 | 简报 | 活名 | 从哪开始 |
|---|---|---|---|
| 开门 | `references/briefs/door_open.zh.md` | `door_open` | 门前 |
| 笔 | `references/briefs/pen.zh.md` | `pen` | 笔所在的地方 |
| 补水 | `references/briefs/water.zh.md` | `water` | 从上一件活结束的地方出发 |
| 遥控器 | `references/briefs/remote.zh.md` | `remote` | 遥控器所在的地方 |
| 册子 | `references/briefs/brochure.zh.md` | `brochure` | 册子所在的地方 |
| 倒瓶 | `references/briefs/bottle.zh.md` | `bottle` | 瓶子所在的地方 |
| 关灯 | `references/briefs/light.zh.md` | `light` | 屋里，巡视完之后 |
| 关门 | `references/briefs/door_close.zh.md` | `door_close` | 开关前（关完灯） |

## 5. 收尾和出事

一圈下来没有活了 → 发"开始"给关灯的子 agent（它自己走出去）→ 你读屋里那张图（暗的）→ 发"开始"给关门的子 agent → 你读 `door_held` 那张 → `park`（单独发）→ `stats`。之后等他说。

- 电机故障（`FAULTS` 不空）：停发动作命令，马上告诉他。
- `not engaged` 而 `FAULTS []`：`start` → `down`，接着干。
- `RECORDING NOT RUNNING`：什么都没发；`bash scripts/mr.sh rec-start <名字>`（或用 `rec-status` 看服务答不答），再把活派出去。
- 他中途说"暂停 / 重来"：停掉子 agent → 手里没东西 `down` → 照他说的回到哪 → 告诉他现状，等他。
- 他让你自己做某一件（不派）：照那份 `references/briefs/<活>.zh.md` 的顺序自己发，一样不加数。

做完：账本 `runs/<月日>_<趟名>_<时分>.md`（每个地方、每件一行，钟点抄命令日志）；图在 `pics/<趟名>/`；汇报作为最后一条消息（先说结果，每件用了几分钟）；这一趟学到的写回账本和 `references/` 里的步骤。

- **收工后把这一趟学到的写回去**（`park`、`stats` 之后）：做法变了就改 `references/` 里的步骤；经过和原因写进账本。只改文档和笔记本上的代码，不动机器人、不推代码。
