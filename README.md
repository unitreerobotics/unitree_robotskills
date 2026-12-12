<div align="center">
  <h1 align="center">Unitree RobotSkills</h1>
  <a href="https://www.unitree.com/" target="_blank">
    <img src="https://www.unitree.com/images/0079f8938336436e955ea3a98c4e1e59.svg" alt="Unitree LOGO" width="15%">
  </a>
  <p align="center"><b>The official skill library for Unitree robots · Plug into your agent and run</b></p>
  <p align="center">
    <a>English</a> | <a href="README.zh.md">中文</a>
  </p>
  <p align="center">
    <img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License">
    <img src="https://img.shields.io/badge/Robots-R1--D%20%7C%20R1--7a%20%7C%20G1--D%20%7C%20...-black" alt="Robots">
    <img src="https://img.shields.io/badge/Models-DeepSeek%20%7C%20Qwen%20%7C%20Claude%20%7C%20GPT%20%7C%20...-6A5ACD" alt="Models">
    <img src="https://img.shields.io/badge/Skills-17-2E8B57" alt="Skills">
  </p>
</div>

**Unitree RobotSkills** is Unitree's official open-source skill library for its robots. If you own a Unitree robot, connect these skills to an agent such as Codex or Claude Code and the robot can paint, play board games, tidy a desk and more, with no data collection and no model training.

## 1. Highlights

1. **Ready to use**: a skill consists of a `SKILL.md` and its code tools. Connect it to an agent and it runs.
2. **Tested on real robots**: see the [video demos](#demo) and the validation note below the [skill list](#skills).
3. **Several robots**: supports [R1-D](https://www.unitree.com/R1-D), [R1-7a](https://www.unitree.com/R1-7a), [G1-D](https://www.unitree.com/G1-D) and more; click a model to open its product page.
4. **Several models**: supports DeepSeek, Qwen, Claude, GPT and other model families.
5. **Several agent harnesses**: supports DeepSeek-Harness, Claude Code, Codex and other agent harnesses.
6. **Many tasks, with room for more**: 17 skills across 15 kinds of task, with more to come, for hands-on trials, embodied AI research and real-world validation.

<p align="center">
  <img src="assets/architecture.png" alt="RobotSkills architecture: agent harnesses and models on top, the Unitree RobotSkills library in the middle, and the R1-D, R1-7a and G1-D robots below" width="100%">
</p>

<a id="demo"></a>

## 2. Video Demo

<table>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_navigation.mp4"><img src="assets/preview_navigation.webp" alt="Navigation on R1-D" width="100%"></a>
      <p><b>Navigation</b><br>R1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw_r1d.mp4"><img src="assets/preview_draw_r1d.webp" alt="Painting on R1-D" width="100%"></a>
      <p><b>Painting</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomuku_r1d.mp4"><img src="assets/preview_gomoku_r1d.webp" alt="Gomoku on R1-D" width="100%"></a>
      <p><b>Gomoku</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess_r1d.mp4"><img src="assets/preview_chess_r1d.webp" alt="Chinese chess on R1-D" width="100%"></a>
      <p><b>Chinese chess</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_sandwich_r1d.mp4"><img src="assets/preview_sandwich_r1d.webp" alt="Sandwich making on R1-D" width="100%"></a>
      <p><b>Sandwich making</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_open_curtain_r1d.mp4"><img src="assets/preview_open_curtain_r1d.webp" alt="Open the curtain" width="100%"></a>
      <p><b>Open the curtain</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_put_empty_bottle_in_bin_r1d.mp4"><img src="assets/preview_put_empty_bottle_in_bin_r1d.webp" alt="Put an empty bottle in the bin" width="100%"></a>
      <p><b>Put an empty bottle in the bin</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_put_laundry_in_hamper_r1d.mp4"><img src="assets/preview_put_laundry_in_hamper_r1d.webp" alt="Put laundry in the hamper" width="100%"></a>
      <p><b>Put laundry in the hamper</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_put_shoes_on_rack_r1d.mp4"><img src="assets/preview_put_shoes_on_rack_r1d.webp" alt="Put shoes on the rack" width="100%"></a>
      <p><b>Put shoes on the rack</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_straighten_pillow_r1d.mp4"><img src="assets/preview_straighten_pillow_r1d.webp" alt="Straighten the pillow" width="100%"></a>
      <p><b>Straighten the pillow</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_tidy_quilt_r1d.mp4"><img src="assets/preview_tidy_quilt_r1d.webp" alt="Tidy the quilt" width="100%"></a>
      <p><b>Tidy the quilt</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_microwave_bread.mp4"><img src="assets/preview_microwave_bread.webp" alt="Microwave bread heating on R1-D" width="100%"></a>
      <p><b>Microwave bread heating</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_marker_sort.mp4"><img src="assets/preview_marker_sort.webp" alt="Marker sorting on R1-7a" width="100%"></a>
      <p><b>Marker sorting</b><br>R1-7a (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_bathroom_tidy.mp4"><img src="assets/preview_bathroom_tidy.webp" alt="Bathroom counter tidy on R1-7a" width="100%"></a>
      <p><b>Bathroom counter tidy</b><br>R1-7a (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw.mp4"><img src="assets/preview_draw.webp" alt="Painting on G1-D" width="100%"></a>
      <p><b>Painting</b><br>G1-D (GPT6-Astra)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomoku.mp4"><img src="assets/preview_gomoku.webp" alt="Gomoku on G1-D" width="100%"></a>
      <p><b>Gomoku</b><br>G1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess.mp4"><img src="assets/preview_chess.webp" alt="Chinese chess on G1-D" width="100%"></a>
      <p><b>Chinese chess</b><br>G1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_fold_cloth_g1d.mp4"><img src="assets/preview_fold_cloth_g1d.webp" alt="Shirt folding on G1-D" width="100%"></a>
      <p><b>Shirt folding</b><br>G1-D (Gemini4-Neon)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <p><b>More coming soon…</b></p>
    </td>
  </tr>
</table>

Click a preview to watch the full video. The demos are sped up, and part of the waiting time for model reasoning and network requests has been trimmed.

<a id="skills"></a>

## 3. Skills

<table>
  <tr><th>Task</th><th>Skill</th><th>Robot</th><th>Model</th></tr>
  <tr><td>Navigation</td><td><a href="skills/g1d-r1d-navigation/README.md">g1d-r1d-navigation</a></td><td>R1-D / G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Painting</td><td><a href="skills/r1d-draw/README.md">r1d-draw</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Chinese chess</td><td><a href="skills/r1d-chess/README.md">r1d-chess</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Sandwich making</td><td><a href="skills/r1d-sandwich/README.md">r1d-sandwich</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Open the curtain</td><td><a href="skills/r1d-open-curtain/README.md">r1d-open-curtain</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Put an empty bottle in the bin</td><td><a href="skills/r1d-put-empty-bottle-in-bin/README.md">r1d-put-empty-bottle-in-bin</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Put laundry in the hamper</td><td><a href="skills/r1d-put-laundry-in-hamper/README.md">r1d-put-laundry-in-hamper</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Put shoes on the rack</td><td><a href="skills/r1d-put-shoes-on-rack/README.md">r1d-put-shoes-on-rack</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Straighten the pillow</td><td><a href="skills/r1d-straighten-pillow/README.md">r1d-straighten-pillow</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Tidy the quilt</td><td><a href="skills/r1d-tidy-quilt/README.md">r1d-tidy-quilt</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Microwave bread heating</td><td><a href="skills/r1d-microwave-bread/README.md">r1d-microwave-bread</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Marker sorting</td><td><a href="skills/r17a-marker-sort/README.md">r17a-marker-sort</a></td><td>R1-7a</td><td>DeepSeek 4.1 Flash<br>Claude Fable 5.2<br>GPT-6.1 Terra</td></tr>
  <tr><td>Bathroom counter tidy</td><td><a href="skills/r17a-bathroom-tidy/README.md">r17a-bathroom-tidy</a></td><td>R1-7a</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Painting</td><td><a href="skills/g1d-draw/README.md">g1d-draw</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Chinese chess</td><td><a href="skills/g1d-chess/README.md">g1d-chess</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Gomoku</td><td><a href="skills/g1d-gomoku/README.md">g1d-gomoku</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Shirt folding</td><td><a href="skills/g1d-fold-cloth/README.md">g1d-fold-cloth</a></td><td>G1-D</td><td>Gemini4-Neon</td></tr>
  <tr><td colspan="4" align="center">More coming soon…</td></tr>
</table>

End-to-end hardware validation of the six R1-D household skills is pending.

## 4. Quick Start

1. **Get the skill**: clone the whole repository, or download the skill you need with a sparse checkout.

   ```bash
   # Clone the whole repository
   git clone https://github.com/unitreerobotics/unitree_robotskills.git

   # Or: download a single skill with a sparse checkout
   git clone --depth 1 --filter=blob:none --sparse https://github.com/unitreerobotics/unitree_robotskills.git
   cd unitree_robotskills
   git sparse-checkout set skills/r17a-marker-sort   # replace with the skill you need
   ```

2. **Hand it to an agent**: have the agent read the skill's directory, usually starting from `SKILL.md`.
3. **Run**: the agent operates the robot step by step, following the skill's instructions, until the task is done.

## 5. Repository Layout

```text
unitree_robotskills/
├── README.md / README.zh.md / LICENSE
├── assets/                   # demo videos, previews and architecture diagrams
├── docs/
│   └── skill-conventions.md  # skill requirements and conventions
└── skills/
    ├── g1d-r1d-navigation/   # navigation on R1-D / G1-D: follows natural-language instructions, saves and returns to places
    ├── r1d-draw/             # painting on R1-D: plans strokes from a reference image, measures the paper, then paints
    ├── r1d-chess/            # Chinese chess on R1-D: reads the board, picks a move with an engine, moves pieces with both arms
    ├── r1d-sandwich/         # sandwich making on R1-D: locates the ingredients from images and makes a sandwich with both arms
    ├── r1d-open-curtain/     # curtain opening on R1-D: grips a fold and pulls the curtain open
    ├── r1d-put-empty-bottle-in-bin/ # bottle disposal on R1-D: picks up an empty bottle and drops it into a bin
    ├── r1d-put-laundry-in-hamper/ # laundry collection on R1-D: picks up laundry and drops it into a hamper
    ├── r1d-put-shoes-on-rack/ # shoe storage on R1-D: picks up shoes and places them on a rack
    ├── r1d-straighten-pillow/ # pillow arrangement on R1-D: grips both sides and aligns the pillow
    ├── r1d-tidy-quilt/       # quilt tidying on R1-D: grips a loose corner and spreads it over the bed
    ├── r1d-microwave-bread/  # microwave bread heating on R1-D: drives to the microwave from camera images, heats the bread and serves the plate at the dining table
    ├── r17a-marker-sort/     # marker sorting on R1-7a: puts scattered markers back into the box in colour-number order
    ├── r17a-bathroom-tidy/   # bathroom counter tidy on R1-7a: with the wrist camera only, puts brushes into cups and stands bottles upright
    ├── g1d-draw/             # painting on G1-D: plans strokes from a reference image, measures the paper, then paints
    ├── g1d-chess/            # Chinese chess on G1-D: reads the board, picks a move with an engine, moves pieces with either hand
    ├── g1d-gomoku/           # Gomoku on G1-D: reads the board from four cameras, picks a point, then picks and places the stone
    ├── g1d-fold-cloth/       # shirt folding on G1-D: reads head and wrist images and folds a flat shirt in seven stages
    ├── ...                   # more coming soon…
    └── <robot>-<task>/       # layout of every skill
        ├── SKILL.md          # instructions for the agent
        ├── README.md         # install, calibration and usage for people
        └── ...               # the skill's own code, configuration and docs
```

> **Note:** This repository contains Unitree's implementation of Robot Skills for its robots, following the open Agent Skills standard. For more information about the standard, see [agentskills.io](https://agentskills.io/); for Unitree-specific conventions, see [skill-conventions.md](docs/skill-conventions.md).

<a id="safety"></a>

## 6. Safety

> [!WARNING]
> A moving robot can injure people and damage equipment. Know what the robot will do before you run it, stay next to it with a hardware emergency stop or a way to cut power within reach, and keep the workspace clear. You are responsible for the safe operation of your robot.

Each skill's own `safety.md` lists the specific limits of that skill.

## 7. License

This project is licensed under the [Apache License 2.0](LICENSE). Third-party components bundled with a skill keep their original licenses, which are stored alongside them.

Our goal is to give AI agents the ability to act in the physical world, achieved step by step, one robot skill at a time.
