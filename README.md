# Cooperative Scout Robots for Locating Survivors

[![License: MIT](https://img.shields.io/badge/License-MIT-brightgreen.svg)](LICENSE)
[![Status](https://img.shields.io/badge/Status-Complete-success.svg)](#results)
[![Python](https://img.shields.io/badge/Python-3.13-3776AB.svg?logo=python&logoColor=white)](https://www.python.org)
[![Webots](https://img.shields.io/badge/Webots-R2025a-D40000.svg)](https://cyberbotics.com)
[![uv](https://img.shields.io/badge/uv-managed-DE5FE9.svg?logo=uv&logoColor=white)](https://github.com/astral-sh/uv)

Two e-puck robots enter a custom maze (a damaged building) through two entrances, search it for survivors (red cylinders, camera), avoid hazards (dark floor, floor sensors), share what they find by radio, and finish at the other robot's entrance. Both follow the right wall. Simulated in **Webots R2025a**, programmed in **Python**, environment managed with **uv**.

![Two robots searching maze_a](media/demo.gif)

> **Platform:** Linux (any distribution). Commands assume `bash`.
> Using zsh? Replace `~/.bashrc` with `~/.zshrc` everywhere.

## Results

90 simulated runs: 3 mazes, 6 setups, 5 seeds each. The 75 realistic runs add sensor noise (encoders, compass, IR) and random start offsets. True positions are logged separately and used only to judge the runs.

| Question | Result |
| --- | --- |
| Does the full design work? | 74 of 75 realistic runs succeed, no collisions, no robot drives onto a hazard |
| Does a second robot help? | All survivors are found 41-61% sooner. With the radio "half done" rule the mission takes 46-48% less time and 49% less distance; without radio the mission time does not change |
| Smooth (PD) or simple (bang-bang) steering? | PD keeps the wall gap 5-6 times steadier (0.11 vs 0.58-0.65 cm), never comes closer than 2 cm to a wall and is 7-12% faster |
| What if one robot breaks down? | The other waits 30 s, then finishes alone: 14 of 15 runs, about 40 s extra |
| Does the robot know where it is? | Odometry with the compass stays within 8.6 cm. The error grows with the distance from the start, not with the distance driven |
| Where does it fail? | With survivors moved away from the wall only 3 of 15 runs succeed: the design needs survivors in the robot's lane |

Charts are in `results/charts/`, the numbers per run in `results/summary.csv` and per setup in `results/summary_by_setup.csv`.

## The mazes

Three mazes with 30 cm corridors and no loops. Red cylinders are survivors, black tiles are hazards, A and B are the entrances.

| maze_a: 3 survivors, 2 hazards | maze_b: 4 survivors, 2 hazards | maze_c: 5 survivors, 3 hazards |
| --- | --- | --- |
| ![maze_a](media/maze_a.jpg) | ![maze_b](media/maze_b.jpg) | ![maze_c](media/maze_c.jpg) |

## The robot

![The e-puck robot in Webots](media/epuck.jpg)

The e-puck, a small two-wheeled teaching robot (about 7 cm wide), with the sensors it uses here:

| Sensor | Used for |
| --- | --- |
| 8 infrared distance sensors | wall following, wall ahead, openings |
| Compass (added) | direction: turns, steering damping, odometry |
| Wheel encoders | odometry (distance driven) |
| 3 floor sensors (added) | dark hazard tiles |
| Camera | red survivors |
| Radio | sharing survivors, hazards and the "half done" status |

## Quick start (copy-paste)

Run **once** per computer, from top to bottom. Every step is explained below.

```bash
# 1. Install Webots R2025a (tar archive, no root needed)
mkdir -p ~/.local
curl -fL https://github.com/cyberbotics/webots/releases/download/R2025a/webots-R2025a-x86-64.tar.bz2 | tar -xj -C ~/.local
grep -q 'WEBOTS_HOME=' ~/.bashrc || cat >> ~/.bashrc << 'EOF'
export WEBOTS_HOME="$HOME/.local/webots"
export PATH="$WEBOTS_HOME:$PATH"
EOF
source ~/.bashrc

# 2. Install uv
curl -LsSf https://astral.sh/uv/install.sh | sh
source ~/.bashrc

# 3. Get the project and its Python environment
git clone https://github.com/saralall/maze-robots.git maze-robots
cd maze-robots
uv sync --all-groups

# 4. Link your Webots install into the project (editor autocomplete)
ln -sfn "$WEBOTS_HOME" .webots

# 5. Check that all Python packages work on your machine
uv run --all-groups python scripts/check_env.py

# 6. Print the Python path that Webots must use (copy the output)
uv run python -c "import sys; print(sys.executable)"

# 7. Open Webots, paste that path into
#    Tools → Preferences → General → Python command, then restart Webots
webots worlds/maze_test.wbt
```

Then do [§6 Verify Python inside Webots](#6-verify-python-inside-webots). Done.

## Contents

- [Cooperative Scout Robots for Locating Survivors](#cooperative-scout-robots-for-locating-survivors)
  - [Results](#results)
  - [The mazes](#the-mazes)
  - [The robot](#the-robot)
  - [Quick start (copy-paste)](#quick-start-copy-paste)
  - [Contents](#contents)
  - [1. Install Webots](#1-install-webots)
    - [Steps](#steps)
    - [Check](#check)
    - [Notes](#notes)
  - [2. Install and use uv](#2-install-and-use-uv)
    - [Install](#install)
    - [The commands you need](#the-commands-you-need)
    - [Rules](#rules)
    - [Package groups](#package-groups)
    - [Do not upgrade NumPy past 2.3](#do-not-upgrade-numpy-past-23)
  - [3. Set up the project](#3-set-up-the-project)
    - [Check that every package works on your CPU](#check-that-every-package-works-on-your-cpu)
  - [4. Link Webots for your editor (`.webots`)](#4-link-webots-for-your-editor-webots)
    - [Check the Link](#check-the-link)
    - [Editor (VSCodium / VS Code)](#editor-vscodium--vs-code)
  - [5. Connect Webots to the project's Python](#5-connect-webots-to-the-projects-python)
  - [6. Verify Python inside Webots](#6-verify-python-inside-webots)
  - [7. Open or generate a world](#7-open-or-generate-a-world)
    - [Open a world](#open-a-world)
    - [Generate a world](#generate-a-world)
    - [Rules for world files](#rules-for-world-files)
  - [8. Run the scouts](#8-run-the-scouts)
    - [In the Webots window](#in-the-webots-window)
    - [Demo (what the window shows)](#demo-what-the-window-shows)
    - [Experiments (headless)](#experiments-headless)
  - [9. Project structure](#9-project-structure)
    - [Git-ignored (local only)](#git-ignored-local-only)
  - [10. Troubleshooting](#10-troubleshooting)

## 1. Install Webots

Install from the official **tar archive**: it works on any Linux distribution, needs no root access, and keeps the version fixed (**R2025a**). World files saved by another Webots version may not open correctly, so don't mix versions.

### Steps

```bash
# Download and unpack into ~/.local/webots
mkdir -p ~/.local
curl -fL https://github.com/cyberbotics/webots/releases/download/R2025a/webots-R2025a-x86-64.tar.bz2 | tar -xj -C ~/.local
```

Add Webots to your shell (safe to re-run, it only adds the lines once):

```bash
grep -q 'WEBOTS_HOME=' ~/.bashrc || cat >> ~/.bashrc << 'EOF'
export WEBOTS_HOME="$HOME/.local/webots"
export PATH="$WEBOTS_HOME:$PATH"
EOF
source ~/.bashrc
```

### Check

```bash
echo "$WEBOTS_HOME"  # → /home/<you>/.local/webots
webots --version     # → Webots R2025a
```

### Notes

- `tar -xj` needs `bzip2` (usually preinstalled; otherwise install it with your
  package manager).
- If Webots doesn't start because of a missing system library, the error names it.
  Install it with your distribution's package manager (`dnf`, `pacman`, `zypper`, `apt`, …).
- **Reinstall:** delete `~/.local/webots` and repeat the download step.
- **Uninstall:** `rm -rf ~/.local/webots ~/.config/Cyberbotics ~/.cache/Cyberbotics`, delete the two
  `WEBOTS_HOME` lines from `~/.bashrc`, and `rm .webots` in the project.

## 2. Install and use uv

**uv** installs Python itself and all project packages into a local folder (`.venv/`). Every install gets exactly the same versions: packages are listed in `pyproject.toml` and locked in `uv.lock`. The Python version is set by the project, and uv downloads it automatically. You don't need to install Python yourself.

### Install

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
source ~/.bashrc
uv --version
```

### The commands you need

| Task | Command |
| --- | --- |
| Install / update everything (all groups) | `uv sync --all-groups` |
| Run a script with the project's Python | `uv run python path/to/script.py` |
| Run something that needs analysis packages | `uv run --all-groups python ...` |
| Add a runtime package | `uv add <package>` |
| Add a dev-only package | `uv add --dev <package>` |
| Add an analysis package | `uv add --group analysis <package>` |
| Remove a package | `uv remove <package>` |
| Run tests | `uv run pytest` |
| Lint | `uv run ruff check .` |
| Type check | `uv run basedpyright` |

### Rules

- **Never use `pip install`.** Use `uv add`, so `pyproject.toml` and `uv.lock` stay correct.
- Commit `pyproject.toml` **and** `uv.lock` together.
- After pulling changes to `uv.lock`, run `uv sync --all-groups`.
- Plain `uv run` includes the `dev` group but **not** `analysis`. Add
  `--all-groups` when you need pandas/matplotlib.

### Package groups

| Group | Contents | Purpose |
| --- | --- | --- |
| *(regular)* | `numpy` | Robot controllers (camera processing) |
| `dev` | `pytest`, `ruff`, `basedpyright`, … | Testing, linting, type checking |
| `analysis` | `pandas`, `matplotlib`, `seaborn` | Test result analysis, report charts |

### Do not upgrade NumPy past 2.3

`numpy` is pinned to `<2.4` on purpose. NumPy 2.4+ requires newer CPU instructions and crashes with **exit code 132 ("illegal instruction")** on older processors. Keep the pin.

> The Webots `controller` module is **not** a pip package. It ships with Webots.
> Don't install `controller` from PyPI (an unrelated package has that name).

## 3. Set up the project

```bash
git clone https://github.com/saralall/maze-robots.git maze-robots
cd maze-robots
uv sync --all-groups
```

This creates `.venv/` with the correct Python version and all packages.

### Check that every package works on your CPU

```bash
uv run --all-groups python scripts/check_env.py
```

Each package is tested in a separate process doing real work (not just an import), so one crashing package can't hide the others. Expected result:

```text
OK       numpy: 2.3.x
OK       pandas: ...
...
7/7 checks passed
```

| Result | Meaning | Fix |
| --- | --- | --- |
| `OK` | Works | - |
| `MISSING` | Tool not installed | `uv sync --all-groups` |
| `CPU` | Illegal instruction: CPU too old for that build | Pin an older version (`uv add "<pkg><X>"`), or skip that tool on your machine |
| `FAIL` | Other error | Read the printed message |

Run it again after any `uv sync` that changes package versions.

## 4. Link Webots for your editor (`.webots`)

Your editor and `basedpyright` need to find the Webots `controller` module. Its location differs per computer, so the project config uses a **fixed relative path** (`.webots/lib/controller/python`), and each developer creates a symlink to their own Webots install. Run from the project root:

```bash
ln -sfn "$WEBOTS_HOME" .webots
```

- `-sfn` is safe to re-run (it replaces an existing link).
- `.webots` is git-ignored, so the link is never committed.
- It won't slow down tools: pytest and basedpyright skip hidden folders by default, and ruff skips git-ignored paths.

### Check the Link

```bash
ls .webots/lib/controller/python/controller  # should list files
uv run basedpyright controllers/             # no "import could not be resolved"
```

### Editor (VSCodium / VS Code)

1. Install the **basedpyright** extension (publisher: *detachhead*).
2. Disable other Python language servers in this workspace (Jedi, other Pyright extensions). Two at once conflict.
3. Command palette → **Python: Select Interpreter** → choose `.venv`.
4. Command palette → **Developer: Reload Window**.

> The symlink only helps the **editor and type checker**. Webots finds `controller`
> on its own when it runs a controller.

## 5. Connect Webots to the project's Python

By default Webots uses the system `python`, which doesn't have our packages. Point it at the project's `.venv` Python. **Per-computer setting**, done once; nothing is committed.

1. Print your path (from the project root):

   ```bash
   uv run python -c "import sys; print(sys.executable)"
   ```

   Example: `/home/<you>/maze-robots/.venv/bin/python`. It **must** contain `.venv`.

2. Open Webots → **Tools → Preferences → General**.
3. Paste the path into **Python command** → **OK**.
4. **Restart Webots.**

> Alternative (not recommended): a `runtime.ini` file in a controller folder with
> `[python]` and `COMMAND = <path>`. It overrides Preferences for that controller
> only. The path is machine-specific, so `runtime.ini` is git-ignored.

## 6. Verify Python inside Webots

The `check_python` controller prints which Python Webots uses and whether NumPy loads.

1. Open the test world: `webots worlds/maze_test.wbt`
2. If the world has no e-puck: click **+** (Add node) → **PROTO nodes (Webots Projects) → robots → gctronic → e-puck → E-puck** → **Add**.
3. In the scene tree (left panel), select the e-puck → **controller** field → **Select…** → `check_python`.
4. Press **Play ▶**.
5. Read the **Console** (bottom panel):

```text
Python executable: /home/<you>/maze-robots/.venv/bin/python
Python version: 3.x.x ...
numpy OK: 2.3.x
```

All three correct → setup done. Close the world **without saving**.

## 7. Open or generate a world

The repository **already is a Webots project** (it has `worlds/` and `controllers/`). **Don't** use *File → New → New Project Directory*.

### Open a world

```bash
webots worlds/maze_test.wbt  # run from the project root
```

Or in Webots: **File → Open World…** → pick a file in `worlds/`.

### Generate a world

The maze worlds are generated from text drawings in `worlds/layouts/` (`#` wall, `.` floor, `S` entrance A, `<` entrance B, `R` survivor, `H` hazard):

```bash
uv run python scripts/gen_maze.py worlds/layouts/maze_a.txt worlds/maze_a.wbt
```

### Rules for world files

- Don't save a world after testing in it: change the layout and generate it again instead.
- Webots creates hidden helper files next to worlds (`.<name>.wbproj`, `.<name>.png`/`.jpg`). They're git-ignored, so don't commit them.

## 8. Run the scouts

### In the Webots window

1. `webots worlds/maze_a.wbt` (or `maze_b`, `maze_c`) from the project root.
2. Both robots already run the `scout` controller; each takes its id from its name (`robot_1` / `robot_2`).
3. Press **Run** (▶). Expected behaviour:
   - Each robot follows the right wall from its own entrance.
   - The green body LED lights at each survivor.
   - It turns around in front of each dark hazard tile.
   - The first robot to reach the other entrance waits there, and both stop when the second one arrives.
4. The console prints each robot's state changes. The window runs in real time, so it takes about 1.5 min (maze_a) to 2 min (maze_c) until both stop. Logs go to `results/scout_dev_r1.csv` and `_r2.csv`, the survivor and hazard reports to `results/reports_dev_r1.csv` and `_r2.csv` (overwritten each run); the supervisor writes `results/true_<world>.csv` with run id `dev` (also overwritten).
5. **Close without saving** (*File → Revert World* or quit → *Don't save*): world files are only made by `scripts/gen_maze.py`.

Settings can be changed for one run with `controllerArgs` entries of the form `NAME=VALUE`, for example `RADIO_ENABLED=0` or `MODE=bang_bang` (names from `controllers/scout/config.py`).

### Demo (what the window shows)

- **Visuals are on by default.** The supervisor draws a trail behind each robot (robot 1 blue, robot 2 magenta), shows an overlay at the top left on a light panel (time, each robot's route and state from its radio status in its trail colour, so the overlay is the legend, survivors reported, coverage and the last 2 radio events) and puts a green ball above each survivor once it is reported by radio. Like a base station, it pauses the simulation 1 s after it has heard every robot report DONE by radio (▶ runs on; `PAUSE_WHEN_DONE=0` switches it off). The robots never see any of it: the trails and balls are hidden from their cameras and have no physics. Off: add `"VISUALS=0"` to the supervisor's `controllerArgs` (names from `controllers/supervisor_logger/supervisor_config.py`). Nothing appears in the robots' own logs.
- **Partner failure in the window:** add `controllerArgs [ "ROBOT_2_FAIL_AT_S=40" ]` to `ROBOT_2`. At 40 s robot 2 stops and goes silent; robot 1 waits 30 s at B, then drives robot 2's half too.
- **The robot's camera view:** *Overlays → Camera Devices → camera* (per robot) shows what the survivor detection sees.

### Experiments (headless)

```bash
uv run python scripts/run_experiments.py --seeds 5               # the 5 realistic setups on all mazes (75 runs), about 12 min
uv run python scripts/run_experiments.py --setups SV --seeds 5   # survivors off the wall
uv run python analysis/experiments.py                            # results/summary.csv, summary_by_setup.csv
uv run python analysis/plots.py                                  # results/charts/*.png
uv run python analysis/rescue_map.py                             # results/charts/rescue_map_*.png
```

The setups are in `SETUPS` in `scripts/run_experiments.py`: `T1R`, `T2R`, `T3R`, `T4R` and `T8R` (with sensor noise level 1 and random start offsets) and `SV` (survivors moved away from the wall, not in the default run; its failures print as `FAIL (allowed)`). The results are summarised in [Results](#results). Codes and their plain names: `T1R` one robot, `T2R` two robots without radio, `T3R` two robots with radio (the full design), `T4R` simple (bang-bang) steering, `T8R` partner breakdown, `SV` survivors off the wall.

The runner prints PASS or FAIL per run (PASS: every robot DONE before 300 s and knowing every survivor; in T8R only robot 1 must finish). Headless runs switch the demo visuals off; `--visuals` keeps them on.

**Parallel runs.** Each headless Webots still connects to the desktop's display to draw the robot cameras. The default is 6 runs in parallel (fewer on small machines); 15 crashed the desktop's X server (Xwayland). `--xvfb` gives the batch its own virtual display instead: it never touches the desktop and allows more workers (`--workers N`), with identical results, but the cameras are then drawn by the CPU and runs are about 2.5 times slower. Smaller runs: `--layouts maze_a --setups T3R --seeds 1`.

## 9. Project structure

```text
.
├── analysis/              # Judging runs from the logs: metrics, summary CSVs, charts, rescue map
├── controllers/           # Robot programs, one folder per controller
│   ├── scout/             #   The scout robot (state machine, wall follower, vision, radio, logs)
│   ├── supervisor_logger/ #  Logs the true robot poses (analysis only); demo visuals; scenario variation (survivors, start offsets)
│   └── check_python/      #   Setup check: Python path + numpy status
├── media/                 # Demo GIF, maze and robot pictures
├── results/               # Summary CSVs and charts (raw per-run logs are git-ignored)
├── scripts/
│   ├── check_env.py         # Smoke-tests every Python package
│   ├── gen_maze.py          # World generator: worlds/layouts/*.txt -> worlds/*.wbt
│   └── run_experiments.py   # Headless scout experiments (T1R, T2R, T3R, T4R, T8R, SV)
├── tests/                   # pytest tests of the pure-logic modules
├── worlds/                  # Webots world files (.wbt), generated; layouts/ has the drawings
├── pyproject.toml           # Python version + package list
├── uv.lock                  # Exact locked versions (commit it!)
└── README.md
```

**Controller naming rule (Webots):** the folder and its main file share a name: `controllers/<name>/<name>.py`.

### Git-ignored (local only)

```gitignore
.venv/
__pycache__/
*.pyc
.webots             # symlink: NO trailing slash, or Git won't ignore it
worlds/.*.wbproj
worlds/.*.png
worlds/.*.jpg
results/true_*.csv  # raw per-run logs; only summaries and charts are committed
results/scout_*.csv
results/reports_*.csv
results/survivors_*.csv
```

## 10. Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| `webots: command not found` | PATH not set | `source ~/.bashrc`; check `echo $WEBOTS_HOME` |
| Webots won't start, names a missing `.so` library | Missing system library | Install it with your package manager |
| Webots window black / crashes on Wayland | Graphics backend issue | Try `QT_QPA_PLATFORM=xcb webots` |
| Console: `numpy NOT found` / `ModuleNotFoundError` | Webots uses system Python | Redo [§5](#5-connect-webots-to-the-projects-python), restart Webots |
| Console shows a non-`.venv` Python path | Preferences not saved, or `runtime.ini` overrides | Recheck Preferences; delete stray `runtime.ini` |
| Exit code **132** / "illegal instruction" | CPU too old for a package build | Keep `numpy<2.4`; run `check_env.py` to find others |
| Editor: `controller` or `numpy` unresolved | Editor not using `.venv`, or symlink missing | Redo [§4](#4-link-webots-for-your-editor-webots); reload window |
| `uv run basedpyright` works, editor doesn't | Editor problem, not config | Disable competing Python extensions; select `.venv`; reload |
| Changed settings, nothing changed | Webots keeps old state | **File → Reload World** or restart Webots |
| Added a package, Webots can't find it | Installed with pip, or world not reloaded | `uv add <pkg>`, then reload the world |
