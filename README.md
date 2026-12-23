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
    <a href="https://hengguo-boop.github.io/unitree_robotskills.github.io/" target="_blank"><img src="https://img.shields.io/badge/Project_Page-B31B1B" alt="Project Page"></a>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License"></a>
    <a href="#demo"><img src="https://img.shields.io/badge/Robots-R1--D%20%7C%20R1--7a%20%7C%20G1--D%20%7C%20...-black" alt="Robots"></a>
    <a href="#skills"><img src="https://img.shields.io/badge/Models-DeepSeek%20%7C%20Qwen%20%7C%20Claude%20%7C%20GPT%20%7C%20...-6A5ACD" alt="Models"></a>
    <a href="skills/"><img src="https://img.shields.io/badge/Skills-16-2E8B57" alt="Skills"></a>
  </p>
</div>

**Unitree RobotSkills** is Unitree's official open-source skill library for its robots. If you own a Unitree robot, connect these skills to an agent such as Codex or Claude Code and the robot can paint, play board games, tidy a desk and more, with no data collection and no model training.

## 1. Highlights

1. **Ready to use**: a skill consists of a `SKILL.md` and its code tools. Connect it to an agent and it runs.
2. **Tested on real robots**: see the [video demos](#demo) and the [skill list](#skills).
3. **Several robots**: supports [R1-D](https://www.unitree.com/R1-D), [R1-7a](https://www.unitree.com/R1-7a), [G1-D](https://www.unitree.com/G1-D) and more; click a model to open its product page.
4. **Several models**: supports DeepSeek, Qwen, Claude, GPT and other model families.
5. **Several agent harnesses**: supports DeepSeek-Harness, Claude Code, Codex and other agent harnesses.
6. **Many tasks, with room for more**: 16 skills across 13 kinds of task, with more to come, for hands-on trials, embodied AI research and real-world validation.

<p align="center">
  <img src="assets/shared/architecture.png" alt="RobotSkills architecture: agent harnesses and models on top, the Unitree RobotSkills library in the middle, and the R1-D, R1-7a and G1-D robots below" width="100%">
</p>

<a id="demo"></a>

## 2. Video Demo

<p align="center">
  <a href="https://www.youtube.com/watch?v=-fgTYV2K5ZQ" target="_blank">
    <img src="assets/shared/demo_cover.webp" alt="Unitree RobotSkills: Fully Open-Sourced, Continuously Updated" width="100%">
  </a>
</p>

<p align="center">
  <a href="https://www.youtube.com/watch?v=-fgTYV2K5ZQ" target="_blank"><b>▶ Watch the full demo on YouTube</b></a>
</p>

### Task Demos

<table>
  <tr>
    <td align="center" colspan="2" width="33%">
      <img src="assets/g1d-r1d-navigation/preview.webp" alt="Navigation on R1-D" width="100%">
      <p><b>Navigation</b><br>R1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r1d-draw/preview.webp" alt="Painting on R1-D" width="100%">
      <p><b>Painting</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r1d-gomoku/preview.webp" alt="Gomoku on R1-D" width="100%">
      <p><b>Gomoku</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r1d-chess/preview.webp" alt="Chinese chess on R1-D" width="100%">
      <p><b>Chinese chess</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r1d-sandwich/preview.webp" alt="Sandwich making on R1-D" width="100%">
      <p><b>Sandwich making</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/r1d-tidy-bedroom/demo.mp4"><img src="assets/r1d-tidy-bedroom/preview.webp" alt="Tidy the bedroom" width="100%"></a>
      <p><b>Tidy the bedroom</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r1d-microwave-bread/preview.webp" alt="Microwave bread heating on R1-D" width="100%">
      <p><b>Microwave bread heating</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r1d-fold-clothes/preview.webp" alt="Shirt folding on R1-D" width="100%">
      <p><b>Shirt folding</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r17a-marker-sort/preview.webp" alt="Marker sorting on R1-7a" width="100%">
      <p><b>Marker sorting</b><br>R1-7a (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r17a-bathroom-tidy/preview.webp" alt="Bathroom counter tidy on R1-7a" width="100%">
      <p><b>Bathroom counter tidy</b><br>R1-7a (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <img src="assets/g1d-draw/preview.webp" alt="Painting on G1-D" width="100%">
      <p><b>Painting</b><br>G1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <img src="assets/g1d-gomoku/preview.webp" alt="Gomoku on G1-D" width="100%">
      <p><b>Gomoku</b><br>G1-D (GPT6-Astra)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <img src="assets/g1d-chess/preview.webp" alt="Chinese chess on G1-D" width="100%">
      <p><b>Chinese chess</b><br>G1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <img src="assets/g1d-fold-cloth/preview.webp" alt="Shirt folding on G1-D" width="100%">
      <p><b>Shirt folding</b><br>G1-D (Gemini4-Neon)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/r1d-plates-to-counter/demo.mp4"><img src="assets/r1d-plates-to-counter/preview.webp" alt="Plates to counter on R1-D" width="100%"></a>
      <p><b>Plates to counter</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/r1d-meeting-room-tidy/demo.mp4"><img src="assets/r1d-meeting-room-tidy/preview.webp" alt="Meeting room tidy on R1-D" width="100%"></a>
      <p><b>Meeting room tidy</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="4" width="67%">
      <p><b>More coming soon…</b></p>
    </td>
  </tr>
</table>

Some demos are sped up or trimmed to shorten waits for model responses and network requests.

### Real-Time Robot Control

<table>
  <tr>
    <td align="center" colspan="2" width="33%">
      <img src="assets/r17a-three-cups/preview.webp" alt="Three-cup shell game" width="100%">
      <p><b>Three-cup shell game</b><br>R1-7a (GPT-6.1 Terra)</p>
    </td>
    <td align="center" colspan="4" width="67%">
      <p><b>More coming soon…</b></p>
    </td>
  </tr>
</table>

<a id="skills"></a>

## 3. Skills

### Task Skills

<table>
  <tr><th width="220">Task</th><th width="200">Skill</th><th width="130">Robot</th><th width="190">Model</th></tr>
  <tr><td>Navigation</td><td><a href="skills/g1d-r1d-navigation/README.md">g1d-r1d-navigation</a></td><td>R1-D / G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Painting</td><td><a href="skills/r1d-draw/README.md">r1d-draw</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Chinese chess</td><td><a href="skills/r1d-chess/README.md">r1d-chess</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Sandwich making</td><td><a href="skills/r1d-sandwich/README.md">r1d-sandwich</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Tidy the bedroom</td><td><a href="skills/r1d-tidy-bedroom/README.md">r1d-tidy-bedroom</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Microwave bread heating</td><td><a href="skills/r1d-microwave-bread/README.md">r1d-microwave-bread</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Shirt folding</td><td><a href="skills/r1d-fold-clothes/README.md">r1d-fold-clothes</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Plates to counter</td><td><a href="skills/r1d-plates-to-counter/README.md">r1d-plates-to-counter</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Meeting room tidy</td><td><a href="skills/r1d-meeting-room-tidy/README.md">r1d-meeting-room-tidy</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Marker sorting</td><td><a href="skills/r17a-marker-sort/README.md">r17a-marker-sort</a></td><td>R1-7a</td><td>DeepSeek 4.1 Flash<br>Claude Fable 5.2<br>GPT-6.1 Terra</td></tr>
  <tr><td>Bathroom counter tidy</td><td><a href="skills/r17a-bathroom-tidy/README.md">r17a-bathroom-tidy</a></td><td>R1-7a</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Painting</td><td><a href="skills/g1d-draw/README.md">g1d-draw</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Chinese chess</td><td><a href="skills/g1d-chess/README.md">g1d-chess</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Gomoku</td><td><a href="skills/g1d-gomoku/README.md">g1d-gomoku</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Shirt folding</td><td><a href="skills/g1d-fold-cloth/README.md">g1d-fold-cloth</a></td><td>G1-D</td><td>Gemini4-Neon</td></tr>
  <tr><td colspan="4" align="center">More coming soon…</td></tr>
</table>

### Real-Time Robot Control

<table>
  <tr><th width="220">Task</th><th width="200">Skill</th><th width="130">Robot</th><th width="190">Model</th></tr>
  <tr><td>Three-cup shell game</td><td><a href="skills/r17a-three-cups/README.md">r17a-three-cups</a></td><td>R1-7a</td><td>GPT-6.1 Terra</td></tr>
  <tr><td colspan="4" align="center">More coming soon…</td></tr>
</table>

## 4. Quick Start

1. **Get the skill**: clone the repository, or download the skill you need with a sparse checkout.

   ```bash
   # Clone the repository
   git clone --depth 1 https://github.com/unitreerobotics/unitree_robotskills.git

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
├── assets/
│   ├── shared/               # demo covers and architecture diagrams
│   └── <robot>-<task>/      # WebP previews and optional MP4 demos
├── docs/
│   └── skill-conventions.md  # skill requirements and conventions
└── skills/
    ├── g1d-r1d-navigation/   # navigation on R1-D / G1-D: follows natural-language instructions, saves and returns to places
    ├── r1d-draw/             # painting on R1-D: plans strokes from a reference image, measures the paper, then paints
    ├── r1d-chess/            # Chinese chess on R1-D: reads the board, picks a move with an engine, moves pieces with both arms
    ├── r1d-sandwich/         # sandwich making on R1-D: locates the ingredients from images and makes a sandwich with both arms
    ├── r1d-tidy-bedroom/     # bedroom tidying on R1-D: tidies the bed, shoes and laundry, opens the curtain and clears an empty bottle
    ├── r1d-microwave-bread/  # microwave bread heating on R1-D: drives to the microwave from camera images, heats the bread and serves the plate at the dining table
    ├── r1d-fold-clothes/     # shirt folding on R1-D: measures the cloth edges from head and wrist images and folds a flat T-shirt in four steps
    ├── r1d-plates-to-counter/ # plates to counter on R1-D: picks three plates off the table with a two-handed side pinch, turns 180° and lays each flat on the counter behind
    ├── r1d-meeting-room-tidy/ # meeting room tidy on R1-D: opens the door, patrols the table, puts pens, bottles, the remote and brochures in place, switches off the light and closes the door
    ├── r17a-marker-sort/     # marker sorting on R1-7a: puts scattered markers back into the box in colour-number order
    ├── r17a-bathroom-tidy/   # bathroom counter tidy on R1-7a: with the wrist camera only, puts brushes into cups and stands bottles upright
    ├── r17a-three-cups/      # R1-7a follows the shuffle and points to the cup hiding the ball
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
