"""Supervisor controller: logs the true pose of every robot, for the analysis only.

It reads the nodes ROBOT_1 and ROBOT_2 (DEF names from scripts/gen_maze.py) and never
sends anything to the robots. Optionally it moves the survivors (SV) or the robots'
start poses (SO) once at t = 0, and draws the demo visuals (visuals.py).
NAME=VALUE controller arguments override supervisor_config.py, e.g. RUN_ID=... VISUALS=0.
Output: results/true_<world name>.csv (overwritten each run).
"""

import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.append(str(ROOT / "scripts"))
sys.path.append(str(ROOT / "controllers" / "scout"))  # for the scout's NAME=VALUE override parser

import gen_maze  # pyright: ignore[reportMissingImports]  # found via sys.path
import supervisor_config
from controller import Supervisor  # pyright: ignore[reportMissingImports]
from helpers import CSV_COLUMNS, heading_from_matrix, make_row, next_log_time, start_offset, survivor_positions
from visuals import Visuals, layout_file

from config import apply_overrides  # pyright: ignore[reportMissingImports]  # found via sys.path

LOG_PERIOD_S = 0.1  # fine enough to see drift and turns; every step would make huge files
RUN_TIME_LIMIT_S = 300.0  # logging stops here, so a run left open can't fill the disk
ROBOT_IDS = {"ROBOT_1": 1, "ROBOT_2": 2}
RESULTS_DIR = ROOT / "results"


def apply_scenario(supervisor, nodes: dict, layout_path: Path, run_id: str) -> list[tuple[float, float]] | None:
    """Move the survivors (SV) and/or the robots (SO) at t = 0; return the new survivor positions if moved."""
    seed = supervisor_config.SEED
    moved = None
    if supervisor_config.VARY_SURVIVORS:
        layout = gen_maze.parse_layout(layout_path.read_text(encoding="utf-8"))
        moved = survivor_positions(
            layout, seed, supervisor_config.SURVIVOR_LANE_MIN_M, supervisor_config.SURVIVOR_LANE_MAX_M
        )
        root = supervisor.getRoot().getField("children")
        solids = [root.getMFNode(i) for i in range(root.getCount())]
        by_name = {n.getField("name").getSFString(): n for n in solids if n.getTypeName() == "Solid"}
        # The analysis judges the survivor reports against these true positions.
        with (RESULTS_DIR / f"survivors_true_{run_id}.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["run_id", "x", "y"])
            for i, (x_m, y_m) in enumerate(moved):
                node = by_name[f"survivor_{i}"]
                z_m = node.getField("translation").getSFVec3f()[2]
                node.getField("translation").setSFVec3f([x_m, y_m, z_m])
                node.resetPhysics()  # start the moved node at rest
                writer.writerow([run_id, round(x_m, 4), round(y_m, 4)])
    if supervisor_config.START_OFFSET_MAX_M > 0 or supervisor_config.START_OFFSET_MAX_RAD > 0:
        for robot_id, node in nodes.items():
            dx_m, dy_m, dheading_rad = start_offset(
                seed, robot_id, supervisor_config.START_OFFSET_MAX_M, supervisor_config.START_OFFSET_MAX_RAD
            )
            x_m, y_m, z_m = node.getField("translation").getSFVec3f()
            heading_rad = heading_from_matrix(node.getOrientation())
            node.getField("translation").setSFVec3f([x_m + dx_m, y_m + dy_m, z_m])
            node.getField("rotation").setSFRotation([0.0, 0.0, 1.0, heading_rad + dheading_rad])
            node.resetPhysics()
    return moved


def main() -> None:
    supervisor = Supervisor()
    time_step_ms = int(supervisor.getBasicTimeStep())
    world_name = Path(supervisor.getWorldPath()).stem
    apply_overrides(supervisor_config, sys.argv[1:])
    run_id = supervisor_config.RUN_ID

    # A solo setup has only robot 1.
    nodes = {robot_id: supervisor.getFromDef(name) for name, robot_id in ROBOT_IDS.items()}
    nodes = {robot_id: node for robot_id, node in nodes.items() if node is not None}

    RESULTS_DIR.mkdir(exist_ok=True)
    moved = apply_scenario(supervisor, nodes, layout_file(world_name), run_id)
    visuals = Visuals(supervisor, nodes, world_name, time_step_ms, moved) if supervisor_config.VISUALS else None

    with (RESULTS_DIR / f"true_{world_name}.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(CSV_COLUMNS)
        next_log_s = 0.0
        step_count = 0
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
            file.flush()  # a stopped run still leaves usable data


if __name__ == "__main__":
    main()
