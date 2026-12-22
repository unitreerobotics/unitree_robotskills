# 简报：开门进屋（固定）

[English](door_open.md) | 中文

小 skill：`references/jobs/door_open.zh.md`。大约 7 分钟。机器人在门前（你标在门前的那个点），两扇门关严，双臂下垂。

**顺序（每条一次；左手只举一次）：**

1. `mr.sh door look`，再发 `mr.sh door face 1.0`，再发 `mr.sh view 0.05 0.3`——读到 `door … m ahead | robot … m left of the right edge` 才算量到门。
2. 打开 `view.jpg`，找右扇把手杆的中段 → `door handle U V`。读它报的 `lever 0.NNN m left of the right edge`，算 `DY` = −（0.NNN − 小 skill 里给的把手离右门框的设计距离）× 1000（毫米）。
3. `mr.sh door ready 0.52`，再发 `mr.sh door press DY 0 down 180 push 0`——预备好马上压，中间不停、不看图。
4. `mr.sh door open 0.35 sweep 0`，再发 `mr.sh door open 0.15 sweep -0.5`，再发 `mr.sh door angle`。**这两条推完，`door angle` 不到 80° 就补一条 `door open 0.10 sweep -0.5`；补一条之后 75° 以上就进屋，不来回微调**（"开到差不多就直接…顶住就行了"）。
5. `mr.sh down`，再发 `mr.sh drive 1.0`，再发 `mr.sh front`，再发 `mr.sh here <你在门内标的点>`——要 90 % 以上和 `doorway kept in the map frame` 那一行（关灯要用它）。

**不成时（不交回）**：第 3 步的 `door ready` 报 `FAILED`：`door look` 一次，再发一次 `door ready 0.52`，只这一次。
- 门没弹开：看图改 `DY` / `DZ` 或加深；再发 `door press DY DZ down NNN push 0`——没压开门的那一压留着（结果行 `THE DOOR DID NOT OPEN: press again with …`），下一条 `door press …` 手自己回到把手上，不需要 `door ready`；只有没留压时才报 `door ready first`（刚开始，或门已经压开之后）。
- 门只开 1–2°（力没进去）：下压加深到 `down 200`（最多 210）、加 `push 5`、按压点往下调 4–5 cm，再发；按着不开就一直换着压（DY 往杆尖挪 5–8 mm、重拍重点把手），**不设次数上限**。
- `door ready 0.52` 报 `too much sideways`：`turn 180` → `drive 0.5` → `turn 180` → `door face 0.90` 再 ready。别的照小 skill 失败表。

**算成**：机器人在屋里你标的门内那个点，`here` 90 % 以上，右扇门开着，双臂下垂。确认图：`keep door_open_in`。
