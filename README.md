# Maze Robots

Two e-puck robots enter a custom maze (a damaged building) through two entrances, search it for survivors (red cylinders, camera), avoid hazards (dark floor, floor sensors), share what they find by radio, and finish at the other robot's entrance. Both follow the right wall. Simulated in **Webots R2025a**, programmed in **Python**, environment managed with **uv**.

> **Platform:** Linux (any distribution). Commands assume `bash`.
> Using zsh? Replace `~/.bashrc` with `~/.zshrc` everywhere.

---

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
git clone <REPOSITORY_URL> maze-robots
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

---

## Contents

- [Maze Robots](#maze-robots)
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
    - [⚠️ Do not upgrade NumPy past 2.3](#️-do-not-upgrade-numpy-past-23)
  - [3. Set up the project](#3-set-up-the-project)
    - [Check that every package works on your CPU](#check-that-every-package-works-on-your-cpu)
  - [4. Link Webots for your editor (`.webots`)](#4-link-webots-for-your-editor-webots)
    - [Check](#check-1)
    - [Editor (VSCodium / VS Code)](#editor-vscodium--vs-code)
  - [5. Connect Webots to the project's Python](#5-connect-webots-to-the-projects-python)
  - [6. Verify Python inside Webots](#6-verify-python-inside-webots)
  - [7. Open or create a world](#7-open-or-create-a-world)
    - [Open a world](#open-a-world)
    - [Create a new world](#create-a-new-world)
    - [Rules for world files](#rules-for-world-files)
  - [8. Run the scouts](#8-run-the-scouts)
    - [In the Webots window](#in-the-webots-window)
    - [Screenshots (no window needed)](#screenshots-no-window-needed)
    - [Experiments (headless)](#experiments-headless)
  - [9. Project structure](#9-project-structure)
    - [Git-ignored (local only)](#git-ignored-local-only)
  - [10. Daily workflow](#10-daily-workflow)
  - [11. Troubleshooting](#11-troubleshooting)

---

## 1. Install Webots

We install from the official **tar archive**: it works on any Linux distribution, needs no root access, and keeps everyone on the **same version (R2025a)**. World files saved by another Webots version may not open correctly — don't mix versions.

### Steps

```bash
# Download and unpack into ~/.local/webots
mkdir -p ~/.local
curl -fL https://github.com/cyberbotics/webots/releases/download/R2025a/webots-R2025a-x86-64.tar.bz2 | tar -xj -C ~/.local
```

Add Webots to your shell (safe to re-run — it only adds the lines once):

```bash
grep -q 'WEBOTS_HOME=' ~/.bashrc || cat >> ~/.bashrc << 'EOF'
export WEBOTS_HOME="$HOME/.local/webots"
export PATH="$WEBOTS_HOME:$PATH"
EOF
source ~/.bashrc
```

### Check

```bash
echo "$WEBOTS_HOME"      # → /home/<you>/.local/webots
webots --version         # → Webots R2025a
```

### Notes

- `tar -xj` needs `bzip2` (usually preinstalled; otherwise install it with your
  package manager).
- If Webots doesn't start because of a missing system library, the error names it.
  Install it with your distribution's package manager (`dnf`, `pacman`, `zypper`, `apt`, …).
- **Reinstall / uninstall:** delete `~/.local/webots` and repeat the download step.

---

## 2. Install and use uv

**uv** installs Python itself and all project packages into a local folder (`.venv/`). Everyone gets exactly the same versions: packages are listed in `pyproject.toml` and locked in `uv.lock`. The Python version is set by the project, and uv downloads it automatically — you don't need to install Python yourself.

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
- Plain `uv run` includes the `dev` group but **not** `analysis` — add
  `--all-groups` when you need pandas/matplotlib.

### Package groups

| Group | Contents | Purpose |
| --- | --- | --- |
| *(regular)* | `numpy` | Robot controllers (camera processing) |
| `dev` | `pytest`, `ruff`, `basedpyright`, … | Testing, linting, type checking |
| `analysis` | `pandas`, `matplotlib`, `seaborn` | Test result analysis, report charts |

### ⚠️ Do not upgrade NumPy past 2.3

`numpy` is pinned to `<2.4` on purpose. NumPy 2.4+ requires newer CPU instructions and crashes with **exit code 132 ("illegal instruction")** on an older processor a team member uses. Keep the pin unless the whole team agrees.

> The Webots `controller` module is **not** a pip package — it ships with Webots.
> Don't install `controller` from PyPI (an unrelated package has that name).

---

## 3. Set up the project

```bash
git clone <REPOSITORY_URL> maze-robots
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
| `OK` | Works | — |
| `MISSING` | Tool not installed | `uv sync --all-groups` |
| `CPU` | Illegal instruction: CPU too old for that build | Tell the team, then pin an older version (`uv add "<pkg><X>"`), or skip that tool on your machine |
| `FAIL` | Other error | Read the printed message |

Run it again after any `uv sync` that changes package versions.

---

## 4. Link Webots for your editor (`.webots`)

Your editor and `basedpyright` need to find the Webots `controller` module. Its location differs per computer, so the project config uses a **fixed relative path** (`.webots/lib/controller/python`), and each developer creates a symlink to their own Webots install. Run from the project root:

```bash
ln -sfn "$WEBOTS_HOME" .webots
```

- `-sfn` is safe to re-run (it replaces an existing link).
- `.webots` is git-ignored, so the link is never committed.
- It won't slow down tools: pytest and basedpyright skip hidden folders by default, and ruff skips git-ignored paths.

### Check

```bash
ls .webots/lib/controller/python/controller   # should list files
uv run basedpyright controllers/              # no "import could not be resolved"
```

### Editor (VSCodium / VS Code)

1. Install the **basedpyright** extension (publisher: *detachhead*).
2. Disable other Python language servers in this workspace (Jedi, other Pyright extensions) — two at once conflict.
3. Command palette → **Python: Select Interpreter** → choose `.venv`.
4. Command palette → **Developer: Reload Window**.

> The symlink only helps the **editor and type checker**. Webots finds `controller`
> on its own when it runs a controller.

---

## 5. Connect Webots to the project's Python

By default Webots uses the system `python`, which doesn't have our packages. Point it at the project's `.venv` Python. **Per-computer setting** — each person does it once; nothing is committed.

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

---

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

All three correct → setup done. Close the world **without saving** unless you own
it (see [world rules](#rules-for-world-files)).

---

## 7. Open or create a world

The repository **already is a Webots project** (it has `worlds/`, `controllers/`, `protos/`, …). **Don't** use *File → New → New Project Directory*.

### Open a world

```bash
webots worlds/maze_test.wbt      # run from the project root
```

Or in Webots: **File → Open World…** → pick a file in `worlds/`.

### Create a new world

1. **File → New → New World File…**
2. Tick all four options:
   - ✅ Center view point
   - ✅ Add a textured background
   - ✅ Add a directional light
   - ✅ Add a rectangle arena (maze floor + outer walls)
3. Select **RectangleArena** in the scene tree and set:
   - `floorSize` → arena size, e.g. `2 2` (metres)
   - `wallHeight` → e.g. `0.1` (high enough for the e-puck's IR sensors)
4. **File → Save World As…** → save into `worlds/`, e.g. `worlds/maze_a.wbt`.

### Rules for world files

- `.wbt` files merge badly in Git. **Only the world's owner edits and saves it.** Ask before changing someone else's world; when testing in it, don't save.
- Webots creates hidden helper files next to worlds (`.<name>.wbproj`, `.<name>.png`/`.jpg`). They're git-ignored — don't commit them.
- For report screenshots, save images deliberately into a report folder.

---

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

### Screenshots (no window needed)

`scripts/capture.py` runs a maze with the demo visuals on and saves images of the 3D view to `results/screens/<maze>/` (git-ignored). It renders on a virtual screen (`xvfb-run`; package `xorg-server-xvfb` on Arch, `xorg-x11-server-Xvfb` on Fedora, `xvfb` on Debian/Ubuntu), on the CPU, so keep runs short:

```bash
uv run python scripts/capture.py --layouts maze_a maze_b maze_c --times 1 --worst-overlay  # framing + overlay, ~10 s per maze
uv run python scripts/capture.py --layouts maze_c --times 25        # trails after 25 s of driving
uv run python scripts/capture.py --layouts maze_a --times 9 --follow 1   # close-up of robot 1
```

`--worst-overlay` shows the longest overlay text of a real run (end of maze_c) already at t = 1 s. `--top 4` adds a straight-down view from 4 m, `--window` uses the real display. The mazes run one after another; the run's logs are deleted afterwards. The script exits with code 1 if a maze gave no images (rerun with `--window` to see Webots' errors).

**Image size.** The images are as large as Webots' 3D view, and Webots reuses the window layout it saved last time (`~/.config/Cyberbotics/Webots-R2025a.conf`), side panels included. `--screen` (default 1280x720) only sets the virtual screen, which must be at least that large. For large report images: open Webots once, maximise the window, close the scene tree, text editor and console, then quit; later captures use that layout.

### Experiments (headless)

```bash
uv run python scripts/run_experiments.py --seeds 5   # T1R-T8R on all mazes (75 runs), about 12 min
uv run python scripts/run_experiments.py --setups SV --seeds 5   # survivors off the wall
uv run python analysis/experiments.py                # results/summary.csv, summary_by_setup.csv
uv run python analysis/plots.py                      # results/charts/*.png
uv run python analysis/rescue_map.py                 # results/charts/rescue_map_*.png
```

The setups are listed in the docstring of `scripts/run_experiments.py`: `T1R`, `T2R`, `T3R`, `T4R` and `T8R` (with sensor noise level 1 and random start offsets) and `SV` (survivors moved away from the wall, not in the default run; its failures print as `FAIL (allowed)`). `docs/experiments.md` describes the five experiments.

The runner prints PASS or FAIL per run (PASS: every robot DONE before 300 s and knowing every survivor; in T8R only robot 1 must finish). Headless runs switch the demo visuals off; `--visuals` keeps them on.

**Parallel runs.** Each headless Webots still connects to the desktop's display to draw the robot cameras. The default is 6 runs in parallel (fewer on small machines); 15 crashed the desktop's X server (Xwayland). `--xvfb` gives the batch its own virtual display instead: it never touches the desktop and allows more workers (`--workers N`), with identical results, but the cameras are then drawn by the CPU and runs are about 2.5 times slower. Smaller runs: `--layouts maze_a --setups T3R --seeds 1`. What the setups mean and what the results show: `docs/experiments.md`.

---

## 9. Project structure

```text
.
├── analysis/             # Judging runs from the logs: metrics, summary CSVs, charts, rescue map
├── controllers/          # Robot programs, one folder per controller
│   ├── scout/            #   The scout robot (state machine, wall follower, vision, radio, logs)
│   ├── supervisor_logger/ #  Logs the true robot poses (analysis only); demo visuals; scenario variation (survivors, start offsets)
│   ├── capture/          #   Screenshots of the 3D view (used by scripts/capture.py only)
│   └── check_python/     #   Setup check: Python path + numpy status
├── libraries/            # Webots project folder (shared libraries; unused for now)
├── plugins/              # Webots project folder (physics, remote control, robot windows)
├── protos/               # Custom Webots objects (PROTO files)
├── docs/                 # Experiment write-up, images
├── results/              # Summary CSVs and charts (raw per-run logs are git-ignored)
├── scripts/
│   ├── capture.py        # Screenshots of a run with the demo visuals (virtual screen)
│   ├── check_env.py      # Smoke-tests every Python package
│   ├── gen_maze.py       # World generator: worlds/layouts/*.txt -> worlds/*.wbt
│   └── run_experiments.py   # Headless scout experiments (T1R-T8R, SV)
├── tests/                # pytest tests of the pure-logic modules
├── worlds/               # Webots world files (.wbt), generated; layouts/ has the drawings
├── pyproject.toml        # Python version + package list
├── uv.lock               # Exact locked versions (commit it!)
└── README.md
```

**Controller naming rule (Webots):** the folder and its main file share a name — `controllers/<name>/<name>.py`.

### Git-ignored (local only)

```gitignore
.venv/
__pycache__/
*.pyc
.webots            # symlink: NO trailing slash, or Git won't ignore it
worlds/.*.wbproj
worlds/.*.png
worlds/.*.jpg
results/true_*.csv       # raw per-run logs; only summaries and charts are committed
results/scout_*.csv
results/reports_*.csv
results/survivors_*.csv
results/screens/         # screenshots from scripts/capture.py
```

---

## 10. Daily workflow

```bash
git pull
uv sync --all-groups               # in case dependencies changed
git switch -c feat/<short-name>    # one branch per task

# ... work, test in Webots ...

uv run pytest
uv run ruff check .
uv run basedpyright
git add -A && git commit -m "feat: short description"
git push -u origin feat/<short-name>
```

- Keep `main` always runnable.
- **Every PR is squash-merged** (GitHub: *Squash and merge*), so `main` gets one commit per PR. Never use *Create a merge commit* or *Rebase and merge*.
- **After a squash merge, update your own branches.** A branch that started from the merged branch (a stacked PR) still contains the old, unsquashed commits. Move it onto the new `main`:
  ```bash
  git fetch origin
  git rebase --onto origin/main <old tip of the merged branch> <your branch>
  git push --force-with-lease
  ```
  A branch that started from `main` only needs `git rebase origin/main` (and a force push if it was pushed before). Delete local copies of merged branches (`git branch -D <branch>`), and never merge them into new work.
- Merge small changes often (at least daily).
- Test robot behaviour in Webots before merging — passing `pytest` doesn't mean the robot drives correctly.

---

## 11. Troubleshooting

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
| Merge conflict in a `.wbt` file | Two people edited a world | Keep one version, redo the other change in Webots; respect ownership |
| Added a package, Webots can't find it | Installed with pip, or world not reloaded | `uv add <pkg>`, then reload the world |
| `uv run pytest` exits with code 5 | No tests exist yet | Normal — add tests in `tests/` |
