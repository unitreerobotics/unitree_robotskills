---
name: r1d-meeting-room-tidy
description: >-
  操作一台真实的 Unitree R1-D（轮式底盘、升降、腰、两条 7 自由度手臂、Dex1 夹爪、头部双目和两只腕部相机）整理一间会议室：
  操作员只说一句，之后由 agent 看图决定先做哪件、站哪、怎么走、做几件、什么时候收尾——推开门进屋、把桌上的笔放进笔筒、
  从纸箱取水放到缺水的座位、把空调遥控器放进墙上的盒子、把错开的宣传册推成一摞、把倒着的空瓶扔进垃圾桶、出门关灯、关门。
  所有动作都通过 scripts/mr.sh；总管看图认活、选下一件并派给一个子 agent，子 agent 照 references/jobs/ 里那类活的步骤做。
  操作员说"整理会议室"时使用。
license: Apache-2.0
compatibility: >-
  需要一台能 ssh 到机器人电脑（Jetson Orin NX）的笔记本和 bash（requirements.txt）；机器人上要有厂商环境、相机快照服务（默认端口 8099）和相机栈。
  这间屋子的场地要先建好（references/mapping.zh.md）。离线检查不需要硬件。
metadata:
  robot: R1-D
  version: "1.0.0"
  language: zh
---

# R1-D：整理会议室（总管 + 子 agent）

[English](SKILL.md) | 中文

安全边界见 [safety.zh.md](safety.zh.md)。

把这个 skill 目录当作工作根目录。你在操作一台真实的机器人：发下面的命令，每一步根据上一条命令输出的最后几行和图决定下一步。

**入口**：操作员只说一句"整理会议室"，这就是全部指令。之后都由你看图决定：桌上有什么、先做哪件、站哪、怎么走、做几件、什么时候收尾。没有人给你顺序、也没有人给你路线；发现自己在等别人安排时，拍照。

**循环**：看全屋 → 认活 → 选最近的 / 最挡路的那件 → 派出去 → 做完后在原地再看 → 重复。绕桌一圈没有活了就收尾：出门 → 关灯 → 关门 → `park`。

**前提**：`.env` 已按 `.env.example` 填好（机器人地址、用户、密码、网卡 MAC）；机器人上的控制器和相机快照服务在跑；这间屋子的场地已经建好（`room new` → `site table_h` → `survey` → `stops make` → `mark`，见 `references/mapping.zh.md`）并放在机器人上（`bash scripts/mr.sh room use <名字>`）。

**先知道两件事**：
- 机器人上要有一个相机快照服务在跑（默认端口 8099，`R1_NX_POV_URL`；不在本包里）：每次夹取的腕部图和 `door` 动词的图都从它取，没有它抓取和开门做不了。`view`、`point`、`scan` 的图取自头部原始流，不是从这项服务取（那路流 `preflight` 不查），但 `scan` 和带角度的 `view` 动手之前要向这项服务问录制状态——不带参数的 `view` 和 `point` 不问。它也答在不在录（`/rec/status`）：**没在录时会动的动词拒绝**（`RECORDING NOT RUNNING - refusing to move the robot`）。48 个动词里 37 个在发任何动作之前先问；只读或只登记的 11 个（`status` `todo` `bin` `point` `survey` `mark` `here` `thing` `wall` `stops` `nogo`）不问，`view` 只在带角度时才问。被拒之后动词本身不发动作，但命令结尾的清理仍可能把头转回正前方。`bash scripts/mr.sh rec-start <名字>` 开录、`rec-status` 看、`rec-stop` 停。
- 不规定路线、不规定顺序、不规定点位名（程序自己的 `stops make` 按地图算出来的站位会自己起名：`n_mid`、`e_mid`、`w_mid`、`s_mid`、`<边>_pre`、`ne` / `nw` / `sw` / `se`、`bin_a` … `bin_d`，这几个不算"规定"）。其余的点位就是机器人上那份场地里存的（`mr.sh mark` 列出），用的人起什么名字就叫什么。包里不带场地：第一次在一间屋子里用，照 `references/mapping.zh.md` 用 `room new` 和 `survey` 自己建一份。

## 0. 两个角色

| 角色 | 谁 | 做什么 | 读 |
|---|---|---|---|
| 总管 | 主会话 | 开工、看图认活、选下一件、派活并盯着、核对、记账收工。不亲手夹东西 | `references/whole_run.zh.md`、`references/patrol.zh.md`、`references/base_rules.zh.md` |
| 子 agent | 每件活新开一个 | 照那类活的步骤做完一件：走动、靠桌、看图、下手、收尾、交回 | `references/subagent_rules.zh.md`、`references/briefs/<活>.zh.md`、`references/jobs/<活>.zh.md` |

活的种类：`door_open` 开门、`pen` 笔进笔筒、`water` 补水、`remote` 遥控器进盒、`brochure` 宣传册推齐、`bottle` 倒瓶扔桶、`light` 出门关灯、`door_close` 关门。一间屋子里有哪几样看图；没有的不做。

## 1. 铁律

1. **会动的动词在没录制时拒绝**（`RECORDING NOT RUNNING - refusing to move the robot`）：先 `bash scripts/mr.sh rec-start <名字>`（`rec-status` 看、`rec-stop` 停；`rec-start` 在已经录着时拒绝再开一条）；机器人一侧设 `MR_NO_REC=1` 可以跳过这个检查（只在调试时用）。**一趟运行期间不改代码、不 `bash scripts/deploy.sh`（录制期间它会拒绝）、不重启服务。**
2. **只用 `scripts/mr.sh` 的动词**，不临时写脚本，不直接 ssh 发动作。
3. **同一时间只有一个会话操作机器人。** 总管派活之后不再发会动机器人的命令，直到子 agent 交回（只读的 `status` `stats` 可以发）。
4. **走动、只是看的时候双臂下垂**；干活才抬臂。手里没东西先 `down` 再走。
5. **手里拿着东西时**不 `park`、不让控制器 `release`、不停着慢慢想；实在做不下去就把东西放回桌面空处再交回。
6. **程序说"够不到 / 无解"** → 换个数、换只手、挪半步接着试，不设次数上限。**程序说"有电机故障"（`FAULTS` 不空）** → 什么都不再发，马上告诉操作员。
7. **人摆的东西在哪、朝哪只看这一次的图**；桌子、存好的点位、垃圾桶、盒子、门、开关这些固定的东西用场地里存的数。
8. **抓取 / 放置前头朝向目标**（`view 俯仰 偏航` 对准再 `point`）。
9. **紧急停**：`bash scripts/mr.sh stop`（通过机器人上的控制器 7777 端口发两条命令：`stop` 结束正在跑的命令、底盘清零，然后 `release` **把双臂驱动到下垂位**——没有 `down` 的那些保护——之后停止流送；之后电机有没有断使能、手里的东西什么时候掉，这里都不核对；细节见 `safety.zh.md`）。之后 `status`，要继续先 `start`。

## 2. 发命令

```bash
MR_WHO=<活名> bash scripts/mr.sh <动词> [参数…]
```

- `mr.sh help` 打印 `src/mr.py` 的动词表，从 `status` 那一行到 `park` 那一行（`turn` 和 `drive` 共用一行），再补上那张表里没有的 `view` 和 `charge` 两行（说明在 `docs/operation_manual.zh.md`）；`mr.sh dry <动词> …` 在机器人上空跑、不发动作。
- 除了各件活用到的动词，机器人还有本包所依据的那一趟的全部动词（48 个）：绕桌巡视（`patrol`）、找桌子（`search` / `approach`）、看房间（`inspect`）、待办（`todo add …` / `todo done N`）、充电草稿（`charge`）、门的第一版动词（`door push` / `grab` / `pull` / `release`，从没在真机上跑过）；关门一侧还有 `door close`（一条命令关完）、`door rest`、`door latch`。下面各件活用的是 `go`、`view`、`point`、`scan`、`near`、`pick`、`into`、`place`、`drop`、`gather`、`door …`；每个动词见 `docs/operation_manual.zh.md`。
- `mr.sh keep 名字 [图名]`：把 `peek/<图名>.jpg` 另存成 `peek/keep/<月日>_<时分>_<名字>.jpg`（下一条命令会覆盖 `peek/` 里的同名图）。
- 每条命令读最后一行：`XXX DONE …` / `XXX FAILED: …`；`PICK DONE WAITING …` = 停在半路等你看图。**`DONE` 不等于做成，要读它后面的字**（`NOT HELD`、`NOT CLOSED`、`edges not understood`、`LOW MATCH`、`STOPPED: …` 只有 `STOPPED: SHUT` 是好的）。`RECORDING NOT RUNNING` = 什么都没发，先在相机快照服务上把录制起起来。
- 每条动作命令结束会把图拷到 `peek/`。**读图要读这一条命令的图**：命令返回之后再 Read。
- 动作命令放后台跑、短间隔看输出，让操作员的消息和"停"进得来；`go`、`door …`、`start` 把终端命令的超时设到 300 秒以上。
- 每条命令都会在 `runs/cmd_live.log` 留一行（时间 | 谁 | 用时 | 命令 | 结果行）。

每个动词的参数、范围和效果：`docs/operation_manual.zh.md`。

## 3. 开工（操作员说"开始"之前不动机器人）

1. `bash scripts/mrd_start.sh`：笔记本上保持一条到机器人的连接（没起来也能发命令，只是每条慢约 6 秒）。
2. `bash scripts/mr.sh preflight`：`FAULTS []`、`CODE MATCH`、`SNAP ok`（相机快照服务有应答；没有它就没有头部 / 腕部图）、`REC ok`（有录制在跑；没有它会动的动词拒绝）、最后一行 `MRD ok`。
   - `CTL NOT RUNNING` → `mr.sh ctl`。
   - `SNAP NOT ANSWERING` → 把机器人上的相机快照服务（8099 端口，`R1_NX_POV_URL`）起起来，再 `preflight`。
   - `REC NOT RUNNING` / `REC UNKNOWN` → 先 `bash scripts/mr.sh rec-start <名字>`；什么都没发。
   - `CODE DIFFERS` → 不推代码；告诉操作员，由他决定推不推（`bash scripts/deploy.sh`）。
   - `PACKAGE NOT ON THE ROBOT` → `bash scripts/deploy.sh`。
   - `NO MAP on the robot` → `bash scripts/mr.sh room use <名字>`（这间屋子的场地；还没建图的屋子照 `references/mapping.zh.md` 建）。
3. `mr.sh mark`、`mr.sh nogo`、`mr.sh status`、`mr.sh site`：一趟要用的点位都在（每个座位左右两边、水箱前、墙上盒子前、垃圾桶前、门内、门外、待命点），禁入区是这处场地该有的那几个，`site` 的结果行末尾有 `map_only ON`。没有的话：发 `mr.sh site map_only 1`（本 skill 按"`go` 只按存好的地图找路"设计，见 `references/mapping.zh.md`），再发一次 `site`。
4. 回操作员一句"准备好了"，**停下等他说"开始"**。

操作员说"开始"之后：

5. `mkdir -p pics/<趟名>` → 第一句话把图片文件夹告诉操作员。从现在起相机快照服务（8099 端口，`R1_NX_POV_URL`）上要有录制在跑——没在录时会动的动词拒绝（`RECORDING NOT RUNNING - refusing to move the robot`）；`bash scripts/mr.sh rec-start <名字>` 开录、`rec-status` 看、`rec-stop` 停。
6. `mr.sh here <机器人所在的点位>`（或 `here X Y 朝向`）：要 `confirmed by the lidar` 且匹配 90 % 以上。
7. `mr.sh start` → `mr.sh down`，再发 `mr.sh grip left`，再发 `mr.sh grip right`，再发 `mr.sh front`。
8. 机器人还在门外：开到门前存的那个点位（或 `go X Y 朝向`），`view 0.05 0` 看门和两扇门扇 → 发"开始"给开门的子 agent。已经在屋里：从站的地方开始循环。

**整趟不发任何 `survey`、不发 `stops make`、不 `scan` 重来。**

## 4. 循环（没有固定顺序、没有固定路线）

1. **看全屋**：在站的地方 `view`，从桌边存好的点位一张张看，直到整张桌子都看过。远看只算"可能有什么"。
2. **认活**：看图认——没进笔筒的笔、缺水的座位、桌上的遥控器、没推齐的册子、倒着的空瓶。下"这里没有活"这种结论之前，要拍一张那处在身前 1 m 以内的图。
3. **自己选下一件**：离机器人最近的；一样近就先做挡住别的活的、或离桌沿近的（桌子中间从哪边都够不到）。一次只做一件。
4. **派出去**（第 5 节），盯着，核对。没做成的活留在清单里：改一处再试，或者放下并在汇报里写明。
5. **在原地再看**，重复。够得着的地方都没有活了，就沿桌边一个点位一个点位地看一圈，直到一圈看下来没有活。
6. **收尾**：一圈干净了（第 6 节）。

## 5. 派活

- **新的一件活新开一个子 agent**；做过上一件的 agent 不拿来干新活。**同一件活没做成：还用原来那个窗口**，告诉它改哪一点，让它接着做。
- 到东西跟前：`view 0.5 0` → 认活 → `keep` → 对操作员说一句 → 发"开始"，1 分钟以内。总管不发 `point`、不为对位发 `go`：对位是子 agent 的事。
- **只发两段固定的话**（`references/whole_run.zh.md` 第 4 节：预热那一段和开始那一段，简报文件名也在那里），只填尖括号里的内容，别的一个字不加。这两段话只写在那页上，不要凭记忆重打。活名（`MR_WHO`）就是简报文件名去掉 `.md`：`door_open`、`pen`、`water`、`remote`、`brochure`、`bottle`、`light`、`door_close`（那页第 4 节末尾的表）。
- 发了"开始"马上后台起 `WATCH_QUIET_S=120 bash scripts/watch_job.sh 12 <活名>`，每分钟看一次它的最后三行。它停下来想、交回来问：**当场告诉它下一条发什么**（照它那份简报里的顺序往前干的那一条），不替它收手、不另编数。
- 子 agent 交回 `RESULT / DID / STATE / LEFT / PICTURE / NEW`。往容器里放的活（笔筒、盒子、桶）还要看地面。图不够好的活当场再派一次。

## 6. 收尾

一圈看下来没有活了 → 关灯的子 agent（它自己走出屋）→ 读屋里那张图（暗的）→ 关门的子 agent → 读 `door_held` 那张 → `park`（单独发）→ `stats`。

- 账本 `runs/<月日>_<趟名>_<时分>.md`（每站、每件一行，钟点抄 `runs/cmd_live.log`）；确认图在 `pics/<趟名>/`；汇报作为最后一条消息（先说结果，每件用了几分钟）。
- 这一趟学到的：做法变了就改 `references/` 里的步骤；经过和原因写进账本和汇报。只改文档和笔记本上的代码，不动机器人、不推代码。

## 7. 出问题时

| 看到 | 做法 |
|---|---|
| `not engaged` 而 `FAULTS []` | 控制器没接管（`park` 之后、`stop` 之后、控制器重启之后，或它自己放开的）。总管 `status` → `start` → `down`，接着干。子 agent：马上交回 |
| `MOTOR FAULT` / `FAULTS` 不空 | 停发动作命令，马上告诉操作员（要断电重启） |
| `joints did not arrive` | `status` 看 `FAULTS`；没故障、手臂到位了：记进 `NEW` 接着做 |
| `GO FAILED: no way …` / `only 0.NN m from something` | `view 0.25 0` 看那块地面；图里是空的：同一条加 `force` 再发。不 `survey`、不 `scan` |
| 位置丢了（`LIDAR FIX REFUSED`、`LOW MATCH`） | `view` 看清在哪 → 不带名字的 `here` → `here X Y 朝向`，要 90 % 以上 |
| `kept back: tall thing` | 有登记的东西在挡：双臂在初始姿态时发一次不带参数的 `scan` 清登记，重新点、再靠 |
| 东西被碰倒 / 掉下桌 | 停手，看一张图，交回，写清是哪条命令之后；地上的东西机器人捡不了 |

## 8. 能力边界

- 不规定路线、不规定顺序、不规定点位名（程序自己的 `stops make` 建出来的名字除外）；一趟运行由图驱动。其余的点位就是机器人上那份场地里存的；包里不带场地，第一次在一间屋子里用要照 `references/mapping.zh.md` 用 `room new` 和 `survey` 自己建一份。
- 门和灯的动词只支持一种门和开关（每扇约 0.87 m、往屋里开的对开门，门框旁两个翘板的开关）；墙上盒子、开关、门、垃圾桶的位置是场地数，换屋子要重新量。
- `src/` 里的标定模型和常数是本包所依据的那台 R1-D 的；换一台 R1-D 用那台自己的（`README.zh.md` 的"换一间屋子 / 换一台 R1-D"）。
- 机器人上的相机快照服务（默认端口 8099，`R1_NX_POV_URL`）独立于本包；每次夹取的腕部图和 `door` 动词的图从它取，会动的动词发动作前查的录制状态也从它取（48 个动词里 37 个会查；只读或只登记的 11 个列在 `safety.zh.md`）；`view`、`point`、`scan` 的图取自头部原始流，不是从这项服务取；`scan` 和带角度的 `view` 动手前要向它问录制状态，不带参数的 `view` 和 `point` 不问；`mr.sh rec-start <名字>` / `rec-status` / `rec-stop` 走的是同一个服务。
- 手只够到桌沿往里约 25 cm；桌子中间从哪边都够不到。
- 站着干活时控制器的朝向读数会自己漂（几度到几十度）；位置以雷达量的为准。
- 掉到地上的东西机器人捡不了。
- 依赖操作员在场和紧急停。

## 9. 进一步阅读

- `references/whole_run.zh.md`：总管跑一趟的那一页：开工、派活、收尾和两段派活的话。
- `references/base_rules.zh.md`：所有活都适用的规矩、点位、看图定位、实测极限、通用失败表、交回格式。
- `references/patrol.zh.md`：总管怎么看屋子、认活、选下一件、派活、盯着、核对。
- `references/jobs/*.zh.md`、`references/briefs/*.zh.md`：每一类活各自的步骤和简报。
- `references/mapping.zh.md`：一间屋子的场地怎么建、怎么换回去、怎么另存。
- `docs/operation_manual.zh.md`：环境、服务、每个动词的参数和范围。
- `docs/architecture.zh.md`：分层、状态文件、一件活的数据流。
- `docs/validation.zh.md`：场地要满足什么、这个 skill 能做什么、已知限制。
- `safety.zh.md`：这个 skill 的安全要求。
