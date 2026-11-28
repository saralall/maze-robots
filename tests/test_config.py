"""Checks that the scout's known start poses match the maze worlds.

Pure Python (no Webots). The start poses in controllers/scout/config.py are
copied from the world layouts; if a layout changes and the config does not,
odometry would start from the wrong place. These tests recompute every start
pose from worlds/layouts/*.txt with the same function the world generator uses.
"""

import sys
from pathlib import Path

import pytest

import config

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

LAYOUT_DIR = Path(__file__).resolve().parent.parent / "worlds" / "layouts"
LAYOUTS = sorted(LAYOUT_DIR.glob("*.txt"))


def test_every_layout_has_start_poses() -> None:
    """Each generated world has an entry, so the scout can start in any of them."""
    assert {path.stem for path in LAYOUTS} == set(config.START_POSES)


@pytest.mark.parametrize("path", LAYOUTS, ids=lambda p: p.stem)
def test_start_poses_match_layout(path: Path) -> None:
    """Every robot's start pose is the centre of its start cell, facing east (heading 0)."""
    layout = gen_maze.parse_layout(path.read_text(encoding="utf-8"))
    # Robot 1 starts on S, robot 2 (if the layout has one) on 2, as in gen_maze.
    start_cells = gen_maze.cells_with(layout, gen_maze.START_CHAR) + gen_maze.cells_with(
        layout, gen_maze.SECOND_START_CHAR
    )
    poses = config.START_POSES[path.stem]
    assert set(poses) == set(config.ROBOT_IDS[: len(start_cells)])
    for robot_id, (row, col) in zip(config.ROBOT_IDS, start_cells, strict=False):
        x_m, y_m = gen_maze.cell_center_m(layout, row, col)
        assert poses[robot_id] == pytest.approx((x_m, y_m, 0.0))
