"""Print the gap between a robot and its right (or left) wall over time.

Purpose: tuning a wall follower needs a number for "how close to the wall is the
robot, and does it wobble?". The supervisor logger (controllers/supervisor_logger)
records the TRUE pose of every robot, and the layout file says where the walls
are, so the gap can be computed afterwards without any robot sensor. True poses
are for analysis only; robots never navigate with them.

Gap = distance from the robot's body surface to the wall, measured sideways
(perpendicular to the robot's heading), in metres. A robot driving straight
along a wall at a constant gap is what a good wall follower produces.

Devices used: none. Pure Python; reads results/true_<world>.csv and a layout .txt.

Usage:
    uv run python analysis/wall_distance.py results/true_dev_corners_30.csv \\
        worlds/layouts/dev/corners.txt --cell-size 0.30 --robot 1 --every 1.0

The cell size must be the one the world was built with (30 cm worlds: 0.30,
12.5 cm worlds: 0.125; the final mazes use the default, 0.30).
"""

import argparse
import csv
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

# e-puck body radius, from the PROTO's collision cylinder.
BODY_RADIUS_M = 0.037
# The e-puck IR sensors only see a wall up to about this far from the body
# (measured in Webots; beyond it the reading is the "nothing there" level).
IR_RANGE_M = 0.03
# The ray that looks for the wall is advanced in steps of this length; the gap is
# therefore accurate to about this much.
RAY_STEP_M = 0.002
# Give up when no wall is found this far from the robot's centre.
MAX_RANGE_M = 0.6


def is_wall(layout: "gen_maze.Layout", x_m: float, y_m: float) -> bool:
    """Tell whether a world point lies inside a wall cell (or outside the maze).

    Args:
        layout: The maze drawing, with its cell size.
        x_m: World x of the point in metres (east).
        y_m: World y of the point in metres (north).

    Returns:
        True if the point is in a ``#`` cell or outside the layout.
    """
    # Inverse of gen_maze.cell_center_m: cell (row, col) spans one cell around its centre.
    col = math.floor(x_m / layout.cell_size_m + layout.n_cols / 2)
    row = math.floor(layout.n_rows / 2 - y_m / layout.cell_size_m)
    if not (0 <= row < layout.n_rows and 0 <= col < layout.n_cols):
        return True
    return layout.rows[row][col] == gen_maze.WALL_CHAR


def wall_gap_m(
    layout: "gen_maze.Layout", x_m: float, y_m: float, heading_rad: float, side: str = "right"
) -> float | None:
    """Gap between the robot's body and the wall on one side of it.

    Args:
        layout: The maze drawing, with its cell size.
        x_m: Robot centre x in metres.
        y_m: Robot centre y in metres.
        heading_rad: Robot heading in radians, counter-clockwise from east.
        side: "right" or "left", relative to the heading.

    Returns:
        The gap in metres (negative if the body is inside the wall), or None if
        there is no wall within MAX_RANGE_M on that side.
    """
    angle = heading_rad + (-math.pi / 2 if side == "right" else math.pi / 2)
    for step in range(int(MAX_RANGE_M / RAY_STEP_M) + 1):
        distance_m = step * RAY_STEP_M
        if is_wall(layout, x_m + distance_m * math.cos(angle), y_m + distance_m * math.sin(angle)):
            return distance_m - BODY_RADIUS_M
    return None


def load_poses(csv_path: Path, robot: int, run_id: str | None) -> list[tuple[float, float, float, float]]:
    """Read one robot's true poses of one run from a supervisor log.

    Args:
        csv_path: results/true_<world>.csv (columns run_id, t, robot, true_x, true_y, true_heading).
        robot: Robot id, 1 or 2.
        run_id: Which run to read; None takes the last run in the file.

    Returns:
        (t_s, x_m, y_m, heading_rad) rows in time order.
    """
    with csv_path.open(newline="", encoding="utf-8") as file:
        rows = [row for row in csv.DictReader(file) if int(row["robot"]) == robot]
    if not rows:
        return []
    chosen = run_id if run_id is not None else rows[-1]["run_id"]
    return [
        (float(r["t"]), float(r["true_x"]), float(r["true_y"]), float(r["true_heading"]))
        for r in rows
        if r["run_id"] == chosen
    ]


def summarise(gaps_m: list[float]) -> dict[str, float]:
    """Summarise a series of gaps.

    Args:
        gaps_m: Gaps in metres (only samples where a wall was found).

    Returns:
        mean_cm, std_cm, min_cm and max_cm, plus ``touching_pct`` (share of samples with
        the body at or inside the wall) and ``out_of_ir_range_pct`` (share with the wall
        farther than IR_RANGE_M, where the right IR sensor reads "nothing").
    """
    n = len(gaps_m)
    return {
        "mean_cm": statistics.fmean(gaps_m) * 100,
        "std_cm": statistics.pstdev(gaps_m) * 100,
        "min_cm": min(gaps_m) * 100,
        "max_cm": max(gaps_m) * 100,
        "touching_pct": 100 * sum(g <= 0 for g in gaps_m) / n,
        "out_of_ir_range_pct": 100 * sum(g > IR_RANGE_M for g in gaps_m) / n,
    }


def main(argv: list[str]) -> int:
    """Command line entry point: print the gap over time and a summary.

    Args:
        argv: See the module docstring.

    Returns:
        Process exit code: 0 on success, 1 if the log has no rows for the robot.
    """
    parser = argparse.ArgumentParser(description="Gap between a robot and its wall over time.")
    parser.add_argument("log", type=Path, help="results/true_<world>.csv from the supervisor logger")
    parser.add_argument("layout", type=Path, help="layout .txt the world was built from")
    parser.add_argument("--cell-size", type=float, default=gen_maze.CELL_SIZE_M, metavar="METRES")
    parser.add_argument("--robot", type=int, default=1, choices=(1, 2))
    parser.add_argument("--side", default="right", choices=("right", "left"))
    parser.add_argument("--run", default=None, help="run_id to use (default: the last run in the file)")
    parser.add_argument("--every", type=float, default=1.0, metavar="SECONDS", help="print one row per this many seconds")
    args = parser.parse_args(argv)

    layout = gen_maze.parse_layout(args.layout.read_text(encoding="utf-8"), args.cell_size)
    poses = load_poses(args.log, args.robot, args.run)
    if not poses:
        print(f"no rows for robot {args.robot} in {args.log}", file=sys.stderr)
        return 1

    gaps_m: list[float] = []
    next_print_s = 0.0
    print(f"{'t (s)':>8} {'x (m)':>8} {'y (m)':>8} {f'{args.side} gap (cm)':>16}")
    for t_s, x_m, y_m, heading_rad in poses:
        gap_m = wall_gap_m(layout, x_m, y_m, heading_rad, args.side)
        if gap_m is not None:
            gaps_m.append(gap_m)
        if t_s >= next_print_s:
            next_print_s = t_s + args.every
            shown = "no wall" if gap_m is None else f"{gap_m * 100:.1f}"
            print(f"{t_s:8.2f} {x_m:8.3f} {y_m:8.3f} {shown:>16}")
    if gaps_m:
        summary = summarise(gaps_m)
        print(
            f"\nrun {args.run or 'last'}: robot {args.robot}, {args.side} wall, {len(gaps_m)} samples: "
            f"mean {summary['mean_cm']:.1f} cm, std {summary['std_cm']:.1f} cm, "
            f"min {summary['min_cm']:.1f} cm, max {summary['max_cm']:.1f} cm, "
            f"touching {summary['touching_pct']:.0f}% of the time, "
            f"farther than the IR range ({IR_RANGE_M * 100:g} cm) {summary['out_of_ir_range_pct']:.0f}%"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
