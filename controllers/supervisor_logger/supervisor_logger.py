"""Supervisor controller that logs the true pose of every robot to a CSV file.

Purpose: gives the experiments (SPEC section 11, T4 and T5) the ground truth to
compare the robots' own estimates against. It never sends anything to the robots.

Devices used: its own radio receiver, only for the demo visuals (visuals.py);
it is a Supervisor and reads the position and orientation of the nodes named
ROBOT_1 and ROBOT_2 (DEF names set by scripts/gen_maze.py). Checked in Webots R2025a batch mode: the logged start
poses match the layouts; used in every headless motion test and experiment run.

Output: results/true_<world name>.csv, appended to if it already exists. Runs
started from the Webots window all use the run id "dev", so they can't be told
apart in that file; the experiments use the batch runner, which gives each run its own id.
Logging stops at the run time limit (SPEC section 1); the simulation itself keeps going.

Demo visuals (trails, overlay, survivors turning green) are on by default
(visuals_config.VISUALS); controller arguments of the form NAME=VALUE after the run id
override visuals_config.py, e.g. VISUALS=0 in the batch runs.
"""

import csv
import sys
from pathlib import Path

import visuals_config
from controller import Supervisor  # pyright: ignore[reportMissingImports]  # ships with Webots
from log_rows import CSV_COLUMNS, make_row, next_log_time, run_id_from_args
from visuals import Visuals, layout_file

# Reuse the scouts' NAME=VALUE override parser. motion.py imports no config of its
# own, so it does not clash with this folder's visuals_config.py.
sys.path.append(str(Path(__file__).resolve().parent.parent / "scout"))
from motion import apply_overrides  # pyright: ignore[reportMissingImports]  # found via sys.path

# How often a row per robot is written, in simulated seconds. Every step would
# create very large files; 0.1 s is fine enough to see drift and turns.
LOG_PERIOD_S = 0.1
# SPEC section 1: a run ends at the time limit (default 5 simulated minutes).
# Logging stops there so a run left open, or run in fast mode, can't fill the disk.
RUN_TIME_LIMIT_S = 300.0
# DEF name of each robot node (set by scripts/gen_maze.py) and the robot id
# written in the log. The ids match the scout controllers' own logs (1 and 2),
# so the two logs can be joined on the robot column.
ROBOT_IDS = {"ROBOT_1": 1, "ROBOT_2": 2}
RESULTS_DIR = Path(__file__).resolve().parents[2] / "results"


def main() -> None:
    """Run the logging loop until the simulation ends."""
    supervisor = Supervisor()
    # The time step comes from the world file (WorldInfo.basicTimeStep, written
    # by gen_maze.py), so it is defined in one place only.
    time_step_ms = int(supervisor.getBasicTimeStep())
    world_name = Path(supervisor.getWorldPath()).stem
    # The batch runner passes the shared run id (SPEC section 8) as the first
    # controller argument, so this log can be joined with the scouts' logs.
    run_id = run_id_from_args(sys.argv)
    apply_overrides(visuals_config, sys.argv[1:])

    # A world may contain only one robot, so keep just the DEF names that exist.
    nodes = {robot_id: supervisor.getFromDef(name) for name, robot_id in ROBOT_IDS.items()}
    nodes = {robot_id: node for robot_id, node in nodes.items() if node is not None}

    visuals = None
    # The dev worlds have no layout file in worlds/layouts/, so they get no visuals.
    if visuals_config.VISUALS and layout_file(world_name).exists():
        visuals = Visuals(supervisor, nodes, world_name, time_step_ms)

    RESULTS_DIR.mkdir(exist_ok=True)
    out_path = RESULTS_DIR / f"true_{world_name}.csv"
    is_new_file = not out_path.exists()
    with out_path.open("a", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        if is_new_file:
            writer.writerow(CSV_COLUMNS)
        next_log_s = 0.0
        step_count = 0
        # robot.step() returns -1 when Webots stops the simulation.
        while supervisor.step(time_step_ms) != -1:
            t_s = supervisor.getTime()
            if t_s > RUN_TIME_LIMIT_S:
                print(f"supervisor_logger: time limit of {RUN_TIME_LIMIT_S:.0f} s reached, logging stopped")
                break
            if visuals is not None:
                visuals.update(t_s, step_count)
            step_count += 1
            if t_s < next_log_s:
                continue
            next_log_s = next_log_time(next_log_s, t_s, LOG_PERIOD_S)
            for robot_id, node in nodes.items():
                writer.writerow(make_row(run_id, t_s, robot_id, node.getPosition(), node.getOrientation()))
            file.flush()  # so a crash or a stopped run still leaves usable data


if __name__ == "__main__":
    main()
