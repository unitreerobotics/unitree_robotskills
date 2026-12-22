# 地图和点位：自己建图、自己起名、存一份

[English](mapping.md) | 中文

这一页只讲机器人干活那间屋子的地图：怎么从头建出来、里面的地方怎么起名、怎么在笔记本上存一份、怎么把存着的一份放回机器人。**包里不带任何站点**——没有地图文件、没有点位、没有禁入区，任何屋子的坐标都没有。第一次在一间屋子里用，先用 `room new <名字>` 开一个空站点，再用 `survey` 建图、用 `mark` 起名，最后用 `room save` 存下来。名字由你自己定，`stops make` 按地图算出来的站位由程序自己起名的那几个除外（`n_mid` / `e_mid` / `w_mid` / `s_mid`、`<边>_pre`、`ne` / `nw` / `sw` / `se`、`bin_a` … `bin_d`）。

**整趟整理里不重新建图**（人在旁边时 `survey` 会把人存进地图）。建图（`survey` / `survey new` / `survey fresh` / `survey room` / `stops make`）是在一间屋子第一次开工之前做的，或者屋子变了才重做。

## 站点是什么

一个站点就是一间屋子：一张激光雷达地图、里面存着的点位、禁入区、这间屋子的设置（桌高、靠桌间隙）。在机器人上是四个文件：`$R1_NX_MR_HOME/data/` 下的 `map.npz` / `map.json` / `nogo.json`，和 `$R1_NX_MR_HOME/` 下的 `state.json`（点位、垃圾桶、门洞测量、站点设置）。笔记本上存的一份就是 `config/<名字>/` 这个目录，里面是同样的文件。

| 命令 | 作用 |
|---|---|
| `bash scripts/mr.sh room` | 列出 `config/` 下存着的站点，并说机器人上是哪张地图 |
| `bash scripts/mr.sh room new <名字>` | 开始一间还没建图的屋子：建 `config/<名字>/`（里面不许已经有地图），机器人上的地图、禁入区、状态被挪成 `<文件>.bak_<时间戳>` |
| `bash scripts/mr.sh room save <名字>` | 把机器人上现在这一份拷进 `config/<名字>/`（只读机器人，不改机器人） |
| `bash scripts/mr.sh room use <名字>` | 把存着的站点 `<名字>` 换到机器人上 |

这四条都不让机器人动。

- `room use` 先在笔记本上查 `config/<名字>/` 里 `map.npz`、`map.json`、`state.json` 都在，再把整套文件拷到机器人上暂存，全部到齐才换：**要么整套换，要么一点不动**。机器人上原来的文件留成 `<文件>.bak_<时间戳>`。
- 站点可以没有 `nogo.json`（没有禁入区）：这时机器人上原来的 `nogo.json` 会被删掉（留成 `nogo.json.bak_<时间戳>`），并打印一行说明。
- `room save` 在目标目录里已经有地图或 `state.json` 时拒绝，不覆盖；机器人上没有 `nogo.json` 就不存这个文件。
- `room use` 之后、以及机器人断过电之后：用 `here <某个点位的名字>` 把机器人放到地图上（见"给点位起名"）。

## 自己把图建出来

**桌高。** 用卷尺量桌面离地多少米，用 `site table_h M` 设进去。工作升降会按它算出来；`site` 打印 `table_h … | work_lift … | gap …` 供核对。**要在第一次 `survey` 之前设**——雷达只在 `table_h − 0.09 … + 0.05` 的高度带里找桌面，桌高不对，地图里就"没有桌子"，`stops make` 直接失败。不要用立体视觉量桌高。

**清场。** 人离开机器人要扫的范围；椅子摆成干活时的样子；桌上人手摆的东西先拿走或放好（`survey` 会把人和东西存进地图）。

**开一个空站点。** `bash scripts/mr.sh room new <名字>`：之后机器人上没有地图、没有点位、没有禁入区（原来的留成 `.bak_<时间戳>`）。

**多站位扫描。** 先站在能看见整张桌子的地方发一次 `survey new`。再开到四个桌角外、两条长边中间各发一次 `survey`（第一张图建好后 `go X Y` 就能用；`stops` 报某条边 `INFERRED`，就从那条边两端再扫）。建图期间不发 `survey fresh` / `survey room`（那是同一间屋子重扫用的）。

**看地图里有什么。** `stops` 打印桌子轮廓、每条桌边的中点、椅子之间口子前的那个点、四个桌角外的观测点、雷达看到的每个垃圾桶前的位置，以及每个已存点位和它那里的余量；图 `stops` 把这些都画在地图上。`stops make` 把从地图算出来的站位存成点位，名字由地图自己给（`n_mid` / `e_mid` / `w_mid` / `s_mid`、`<边>_pre`、`ne` / `nw` / `sw` / `se`、`bin_a` … `bin_d`）。**同名已存点位会被覆盖**（结果行里会写旧点位离新的多远），只有垃圾桶点位例外：那个名字还没有时才写；地图不会产生的名字不受影响。所以你手存的名字如果地图也用（`n_mid`、`bin_a` 之类）会被换掉——`stops make` 之前先看一眼 `stops`。`bin_a` 是 `stops` 会点名要的四个名字之一（`charge`、`bin_a`、`water`、`acbox`）：`stops make` 能从雷达看到的垃圾桶大小的物体自己建出它，另外三个它只是点名要。`stops` 报 `NOT PLACED` 的站位不要用。

**墙上放遥控器的盒子。** 屋子里有的话，每个场地设一次它在哪：`site wall_box X Y RIM`（盒子开口的地图坐标，米；盒口离地高度，米；位置从地图或 `stops` 上读）。设了之后 `site` 打印 `wall_box map x … y …, rim … m`；`into 手 box` 就开到这个位置，没设时它拒绝（`no wall box stored for this site - set it with: site wall_box X Y RIM …`）；用 `into 手 p`、开口在最后一次 `point` 的那一点时不需要它。这项设置属于场地：`room save` 一起存，`room use` 一起放回去。

**禁入区。** `nogo <名字> X0 Y0 X1 Y1`（地图坐标，两个对角）圈出机器人不许开进去的地方——楼梯间、别的房间、走廊尽头。没有就不用加。

**垃圾桶。** 开到桶前，`floor` 出一张俯视图，`bin X Y [H]` 登记（坐标从图上读，H = 桶沿高度）。`drop` 要用它。

**只按存好的地图找路。** 这间屋子发一次 `site map_only 1`：之后 `go` 每一段都只按存好的地图规划，段前不再用雷达现看，所以人、三脚架站在路上它不绕也不停（本 skill 按"屋里清空、人会自己躲开"设计）。这时 `site` 的结果行末尾有 `map_only ON`。`site map_only 0` 恢复每段前用雷达现看。这项设置属于场地：`room save` 一起存，`room use` 一起放回去。

**给干活要用的点位起名。** 开到位置，发 `mark <名字>`（见下一节）。

**存下来。** `bash scripts/mr.sh room save <名字>` 把机器人上现在这一份存成 `config/<名字>/`（没有禁入区就是三个文件）。`bash scripts/mr.sh room use <名字>` 把存着的一份放回去（没有地图的目录会被拒绝）。`room use` 读的是 `scripts/deploy.sh` 推到机器人上的那份，所以 `room save` 之后要再跑一次 `bash scripts/deploy.sh`；不跑的话 `room use` 报 `ROOM FAILED` 并以 1 退出。

## 给点位起名

- `mark`（不带参数）列出全部点位；`mark <名字>` 把机器人现在站的地方存成点位，朝向就是它现在的朝向。`go <名字>` 开过去并转到存的时候的朝向。
- **名字由你定。** 起能说明"这是哪"的词。没有任何一页规定顺序或路线，也没有哪一页规定点位名：页面上写着"你标的垃圾桶那个点""门内那个点"的地方，现场用你 `mark` 时起的名字填进去；用到名字的是各件活的步骤和一趟的简报。
- 要有哪些点位，取决于你让机器人做什么。只在屋里整理的，每条桌边要有一个干活的站位；从走廊开进来的，门外、门内各要一个；补水要有水箱前的点位，遥控器要有墙上盒子前的点位，扔瓶要有垃圾桶前的点位。`stops make` 已经给桌边和垃圾桶各存了它自己的点位。`stops` / `stops make` 还会找本包所依据的那间屋子的四个点位——`charge`、`bin_a`、`water`、`acbox`——缺哪个就打印 `NOT SAVED YET: …`。`stops make` 从不替 `charge`、`water`、`acbox` 存（只是打印）；`bin_a` 是它能自己存的那一个——雷达看到的第一个垃圾桶大小的物体前面的位置，而且只在还没有 `bin_a` 时才写。名字在 `src/mr.py` 里写死，不这么用的屋子忽略那一行就行。
- 点位属于地图的坐标系。`survey new` 换一个坐标系，会丢掉全部点位；`survey fresh` 坐标系不变，点位保留。点位和现场差得多（超过 10 cm）或者屋子变了：重新建图（`survey`），不要手改 `state.json` 里的数。
- `here <名字>` = "机器人就站在点位 `<名字>` 上"：它把地图放到那里，再让雷达确认。机器人断过电或控制器重启之后的第一条命令就是它，因为里程计从零开始。单独发 `here` 是在地图上找机器人。

## 禁入区

`nogo`（不带参数）列出；`nogo <名字> X0 Y0 X1 Y1` 加一个矩形（地图坐标，两个对角）。`go` 不走进去、不穿过去。要过窄道时，先 `go` 到窄道前的点再 `squeeze`，不要用 `drive`。

## 属于机器人、不属于屋子的东西

下面这些数是本包所基于的那台机器人的。**换一台 R1-D 用之前，每一项都要对着那台机器自己的硬件核一遍。** 每一项是什么、怎么改，README 里讲换机器人、换屋子的那一节写了，这一页不重复。

- 手臂、腕部相机、头部的标定（`src/model.json`，由 `src/r1model.py` 读）；
- 双目深度比例 `STEREO_K`（`src/mrsee.py`）；
- 升降 0 时骨盆离地高度 `PELVIS_Z0`（`src/mrlib.py`、`src/mrsee.py`）；
- 夹爪读数换算成毫米 `GRIP_MM`（`src/mrlib.py`）；
- DDS 网卡名（`src/r1ctl_ff.py` 读 `R1CTL_IFACE`；`src/sc.py`、`src/temps.py` 里是写死的名字）；
- 头部相机内参（`src/cams.py`、`src/mrsee.py`；`$R1D_SELF_DATA/head_cam_robot.json` 可以覆盖）。

代码里有几样是按某一类屋子写死的，不从地图算出来：门扇宽和把手离铰链的距离（`src/mrdoor.py` 的 `C_LEAF` / `C_R`）、`stops` 报"还没存"时列的那几个点位名。换屋子时按那间屋子的值改。墙上遥控器盒子的位置和盒口高度则是一项场地设置：每个场地用 `site wall_box X Y RIM` 设一次（盒子开口的地图坐标，米；盒口离地高度，米）；设了之后 `site` 打印 `wall_box map x … y …, rim … m`，没设时 `into 手 box` 拒绝（`no wall box stored for this site - set it with: site wall_box X Y RIM`）。

离线检查 `tests/run_all.py` 检查包里的代码；新站点建好后，在机器人上按 `stops`、`go <名字>` 和每件活的伸手把点位确认一遍。
