"""Tests for controllers/supervisor_logger/scenario.py (pure Python, no Webots needed)."""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "controllers" / "supervisor_logger"))

import scenario  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

ROOT = Path(__file__).resolve().parent.parent


def _maze_a():
    """The final maze_a layout."""
    return scenario.gen_maze.parse_layout((ROOT / "worlds" / "layouts" / "maze_a.txt").read_text(encoding="utf-8"))


def test_default_lane_gives_the_generated_positions() -> None:
    """With the range fixed at gen_maze's lane offset, nothing moves."""
    layout = _maze_a()
    lane = scenario.gen_maze.SURVIVOR_LANE_OFFSET_M
    cells = scenario.gen_maze.cells_with(layout, scenario.gen_maze.SURVIVOR_CHAR)
    expected = [scenario.gen_maze.survivor_position_m(layout, *c) for c in cells]
    assert scenario.survivor_positions(layout, 3, lane, lane) == expected


def test_moved_survivors_stay_in_their_cell_and_repeat_with_the_seed() -> None:
    """Moved survivors stay within their dead-end cell; the same seed gives the same positions."""
    layout = _maze_a()
    cells = scenario.gen_maze.cells_with(layout, scenario.gen_maze.SURVIVOR_CHAR)
    moved = scenario.survivor_positions(layout, 4, 0.045, 0.15)
    assert moved == scenario.survivor_positions(layout, 4, 0.045, 0.15)
    assert moved != scenario.survivor_positions(layout, 5, 0.045, 0.15)
    for (x_m, y_m), cell in zip(moved, cells, strict=True):
        cx, cy = scenario.gen_maze.cell_center_m(layout, *cell)
        assert abs(x_m - cx) <= 0.15 and abs(y_m - cy) <= 0.15


def test_start_offset_within_limits_and_per_robot() -> None:
    """Offsets stay within the limits, differ between the robots and repeat with the seed."""
    one = scenario.start_offset(2, 1, 0.03, 0.1)
    assert one == scenario.start_offset(2, 1, 0.03, 0.1)
    assert one != scenario.start_offset(2, 2, 0.03, 0.1)
    assert abs(one[0]) <= 0.03 and abs(one[1]) <= 0.03 and abs(one[2]) <= 0.1
    assert scenario.start_offset(2, 1, 0.0, 0.0) == (0.0, 0.0, 0.0)
    assert math.isfinite(sum(one))
