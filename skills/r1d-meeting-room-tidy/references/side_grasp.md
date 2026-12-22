# Shared motion: grasping a standing bottle from the side (cap up)

English | [中文](side_grasp.zh.md)

Every small skill that picks up a bottle standing on the table grasps it as described on this page; what happens after the grasp (throwing away, placing, handing over) is in the respective skill. Open `references/base_rules.md` first.

Real-robot record (an earlier layout of the room): 11 attempts, 3 successful grasps (1 full bottle, 2 crushed empty bottles), 3 knocked over, 2 closed on nothing, 1 slipped out, 2 refused by the planner. **With the closed-loop centring below, 2 of 3 succeeded; every attempt that went in without centring failed.** The reason is numbers: the bottle body is about 55 mm, the gripper opens to 66 mm, so there is only about 5 mm on each side; and the position pointed out with the head camera is off by 9–25 mm sideways and up to 56 mm fore-and-aft.

## When it can be grasped

- The bottle is standing and within about 25 cm from the table edge.
- Best directly in front of one shoulder's side: 0.12–0.32 m sideways (left hand positive). It has been grasped at 0.40 m too, but that needs a waist turn and an oblique approach, and is more likely to be refused or to knock the bottle over.
- There is nothing else within 5 cm on either side of the bottle (the open hand has to pass on both sides).
- If not satisfied: if the station can be moved, move it first (`go X Y <heading>` along the table edge, changing only the coordinate along the table edge, see section 4 of the base rules; `down` first if nothing is in the hand); if it cannot, hand back and write "need a different station / a different hand".
- If there are other standing bottles or the pen holder next to the bottle (within 30 cm from the table edge and 45 cm left and right): do **not** register them with `thing` (only a fixed obstacle standing where the hands arrive is registered; a thing a person put on the table is not) - the hand passes beside them, so watch the picture and do not knock them over. Then point at the one to be grasped.

## Steps

**1. Look, point** (head aimed at the bottle)
`view 0.5 <yaw>` → `point U V <height>`: point at the **top of the cap**, and fill in the bottle's actual height (175 for a full one, about 160 for a crushed empty one).
If the height is unknown: point once more at the bottom of the bottle (height 0); if the x of the cap point is a few centimetres larger than that of the bottom point, the bottle is that many centimetres shorter than what you filled in; adjust until the two points differ by less than 1 cm. The bottom point lands on the edge nearest the robot (about 2.7 cm nearer than the axis); go by the cap point.
When the robot is still far from the table (table edge more than 0.5 m away): first `near p` to approach, **then `view` + `point` once more** (points taken before approaching are off by 3–5 cm).

**2. To the ready pose**: `pick p left|right`
The robot stands itself so that "the bottle is 0.535 m in front of the waist axis", opens the jaws (fully open, about 1 s), and the hand travels along a path that does not sweep through the bottle to stop 11 cm in front of the bottle. The result line is `PICK DONE WAITING …`, and `peek/wrist_pre.jpg` is saved at the same time.
- `pick go` is followed either by two numbers (the column numbers of the left and right edges) or by none; only one number is refused.
- `PICK FAILED: no side hold … / the hand would sweep through the bottle`: nothing was moved. Try the other hand once; if that fails too, hand back with "need a different station".

**3. Closed-loop centring (cannot be skipped; look at the picture every round)**
Open `peek/wrist_pre.jpg` (1280 wide, with a column-number scale along the top):
- There are two red crosses in the picture: **the upper one** is the grasp height, the lower one is the table top. The green vertical line is the centre of the gripper.
- On **the row of the upper red cross**, read the column numbers L and R of the bottle body's left and right edges (for a transparent bottle, look at the highlights on the wall / the label edge; reading to ±5 columns is enough).
- Send `pick go L R`. The hand moves to "11 cm straight in front of the bottle", takes `wrist_pre.jpg` again, and stops at `WAITING again …`. The result line contains: how many millimetres were corrected this round, and the **target column** (`the bottle's middle at column N`).

Go on only if it passes (both conditions):
- the bottle body's centre (L+R)/2 is less than about 10 columns from the target column (1 column ≈ 0.3 mm);
- the bottle body is about 200 columns wide on that row (R−L between 170 and 230. Wider = the hand is too close to the bottle, narrower = too far; do another round).

Usually two rounds. **Every time you send `pick go L R`, read the new picture it took back before sending the next one**; do not send two commands chained together (this was done on 11-20, and it grasped the bottle by luck). If it has not passed after three rounds, or the correction in some round keeps growing: `pick back`, and start again from step 1.
- `PICK FAILED: columns … put the bottle … too much`: the columns were read wrongly, or the bottle was moved. Read again; if it is still like this, `pick back` → step 1.

**4. Grasp**: `pick go` (no numbers)
Move in → close the jaws → lift 5 cm → return to the carry pose (fingertips at the INIT position, the hand keeps the heading it had when grasping, the bottle upright).
- Held: `PICK DONE held True … width NN mm` (32–38 for an empty bottle, about 42 for a full one). Open `peek/head.jpg` to confirm the bottle is in the hand and upright.
- `PICK FAILED: jaws closed on nothing` / `slipped out`: the hand returns to INIT by itself. `view` to look at the bottle: still standing → start again from step 1 **once**; knocked over / empty a second time → hand back, writing where the bottle is now and what it looks like.

After the grasp: this hand stays in the carry pose, and `go` carries it along (route planning uses a body radius of 0.40 m). No `park`, no `home`.

## How to pull back when giving up

- Giving up while stopped at `WAITING`: `pick back` (both hands return to INIT).
- Already holding it but the rest cannot be done: put it back standing on the table yourself, with the hand that holds it (the waist must be at 0, see "Known pitfalls"): `view 0.5 0` → `point U V 0` at an empty patch of table within 15 cm of the table edge → `place left p` / `place right p` (`place HAND p` = set the held bottle down upright, mouth up, at the last `point`); then look at one picture that it stands. If it cannot be put down, hand back holding it and say so clearly in `STATE`.

## Known pitfalls

| Pitfall | Explanation |
|---|---|
| Coordinates are wrong while the waist is turned | The odometry heading follows the waist turn (measured). `pick` handles it internally; before you send `point` / `place X Y` yourself the waist must be at 0 (it returns to 0 when `pick` / `place` ends; `status` shows it) |
| An empty bottle falls over at the slightest touch, and a full one falls when pushed 2.5 cm head-on | That is why you do not move in when centring has not passed |
| The fingertips are actually about 2 cm lower than commanded | Not compensated when the arms hang down. It does not affect grasping the bottle body; ignore it |
| The weight estimate is not trustworthy | Do not use the `weight about …` in the result line (a full bottle was reported as 220 g, an empty one as 82–105 g) |
| Head aimed at the bottle | Code changed on 11-23 (used in every run since): before reaching, the head is aimed at the bottle with `sc.head_to()` and waits until it gets there (about 3 seconds each time); while stopped at `WAITING` the head stays on the bottle, it is aimed again at `pick go`, and returns to centre after the grasp. Look at `head.jpg` the first time you use it: the bottle should be in the middle of the picture; if not, write it into `NEW` |
| A bottle at a table corner | If knocked over it rolls off the table. Before grasping a bottle at a table corner, state the risk in the brief / hand-back, and do not relax the centring standard |
