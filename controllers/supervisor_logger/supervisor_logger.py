import csv
import sys
from pathlib import Path

# project root folder
ROOT = Path(__file__).resolve().parents[2]
# gen_maze is in scripts/, the NAME=VALUE override parser in the scout's config.py
sys.path.append(str(ROOT / "scripts"))
sys.path.append(str(ROOT / "controllers" / "scout"))

from controller import Supervisor

import gen_maze
import supervisor_config
from config import apply_overrides
from helpers import CSV_COLUMNS, heading_from_matrix, make_row, next_log_time, start_offset, survivor_positions
from visuals import Visuals, layout_file

# fine enough to see drift and turns, every step would make huge files
LOG_PERIOD_S = 0.1
# logging stops here, so a run left open can't fill the disk
RUN_TIME_LIMIT_S = 300.0
# robot node names in the world file and their robot ids
ROBOT_IDS = {"ROBOT_1": 1, "ROBOT_2": 2}
# folder for the log files
RESULTS_DIR = ROOT / "results"


def apply_scenario(supervisor, nodes, layout_path, run_id):
    """
    Move the survivors and/or the robots at t = 0, return the new survivor positions if moved.

    The moved survivors' true positions are logged, because the analysis judges the survivor
    reports against them. Every moved node starts at rest.
    """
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
        with (RESULTS_DIR / f"survivors_true_{run_id}.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["run_id", "x", "y"])
            for i, (x_m, y_m) in enumerate(moved):
                node = by_name[f"survivor_{i}"]
                z_m = node.getField("translation").getSFVec3f()[2]
                node.getField("translation").setSFVec3f([x_m, y_m, z_m])
                node.resetPhysics()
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


def main():
    """
    Log the true pose of nodes ROBOT_1 and ROBOT_2 to results/true_<world>.csv, for the analysis only.

    The supervisor never sends anything to the robots. A solo setup has only robot 1.
    NAME=VALUE arguments override supervisor_config.py. Every row is flushed, so a stopped
    run still leaves usable data.
    """
    supervisor = Supervisor()
    time_step_ms = int(supervisor.getBasicTimeStep())
    world_name = Path(supervisor.getWorldPath()).stem
    apply_overrides(supervisor_config, sys.argv[1:])
    run_id = supervisor_config.RUN_ID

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
            file.flush()


if __name__ == "__main__":
    main()
