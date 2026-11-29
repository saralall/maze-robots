"""Pure helpers for the scenario variation: new survivor positions and start offsets.

Purpose: the seeds alone change only the sensor noise, so every run of a setup
sees the same scenario. For the experiments SV and SO the supervisor changes the
scenario once at t = 0, chosen at random from the run's seed:
  * SV: each survivor moves sideways inside its dead end (not always in the lane
    of the robot that hugs the right wall), so the camera must find it elsewhere.
  * SO: each robot starts a little shifted and turned, so its odometry starts
    with a known error.

Kept free of any Webots import so that it can be tested with pytest; the
supervisor applies the result (supervisor_logger.py). Devices used: none.
"""

import random
import sys
from pathlib import Path

# gen_maze (a pure module in scripts/) knows where survivors stand in a dead end.
sys.path.append(str(Path(__file__).resolve().parents[2] / "scripts"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path line above


def survivor_positions(
    layout: "gen_maze.Layout", seed: int, lane_min_m: float, lane_max_m: float
) -> list[tuple[float, float]]:
    """Pick a new position for every survivor of a layout.

    Each survivor stays against the end wall of its dead end; only its distance
    from the right wall is drawn uniformly from [lane_min_m, lane_max_m].

    Args:
        layout: The maze.
        seed: The run's seed; the same seed gives the same positions.
        lane_min_m: Smallest distance from the right wall in metres.
        lane_max_m: Largest distance from the right wall in metres.

    Returns:
        (x_m, y_m) per survivor, in the order of gen_maze.cells_with (the order of the
        "survivor_<n>" nodes in the world).
    """
    rng = random.Random(seed)
    return [
        gen_maze.survivor_position_m(layout, row, col, rng.uniform(lane_min_m, lane_max_m))
        for row, col in gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR)
    ]


def start_offset(seed: int, robot_id: int, max_m: float, max_rad: float) -> tuple[float, float, float]:
    """Pick a random start offset for one robot.

    Args:
        seed: The run's seed.
        robot_id: 1 or 2; each robot gets its own offset.
        max_m: Largest shift in x and in y, in metres.
        max_rad: Largest turn, in radians.

    Returns:
        (dx_m, dy_m, dheading_rad), each uniform in [-max, +max].
    """
    rng = random.Random(seed * 10 + robot_id)  # as the scouts' noise seed: one stream per robot
    return rng.uniform(-max_m, max_m), rng.uniform(-max_m, max_m), rng.uniform(-max_rad, max_rad)
