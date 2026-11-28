"""Checks the motion-test worlds worlds/dev_*.wbt (pure Python, no Webots needed).

The dev worlds are small test beds for tuning the wall follower at two corridor
widths. These tests make sure the committed .wbt files are exactly what the
generator makes from the layouts, and that each scenario really has the shape
its name promises (corridor length, passing distance, hazard at the branch end).
They deliberately do not apply the final-maze rules of test_layouts.py.
"""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

import gen_dev_worlds  # pyright: ignore[reportMissingImports]  # found via the sys.path line above
import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

LAYOUT_DIR = Path(__file__).resolve().parent.parent / "worlds" / "layouts" / "dev"
WORLD_DIR = Path(__file__).resolve().parent.parent / "worlds"
WORLD_NAMES = [world for _, world, _ in gen_dev_worlds.DEV_WORLDS]


def _layout(name: str, cell_size_m: float) -> "gen_maze.Layout":
    """Parse a dev layout at the given corridor width."""
    return gen_maze.parse_layout((LAYOUT_DIR / f"{name}.txt").read_text(encoding="utf-8"), cell_size_m)


@pytest.mark.parametrize(("layout_name", "world_name", "cell_size_m"), gen_dev_worlds.DEV_WORLDS, ids=WORLD_NAMES)
def test_committed_world_matches_generator(layout_name: str, world_name: str, cell_size_m: float) -> None:
    """Someone edited a layout or the generator without rebuilding the world (or edited the world by hand)."""
    committed = (WORLD_DIR / f"{world_name}.wbt").read_text(encoding="utf-8")
    assert committed == gen_dev_worlds.build_dev_world(layout_name, cell_size_m)


def test_every_dev_layout_is_built_and_every_world_has_a_layout() -> None:
    """No layout is forgotten in DEV_WORLDS, and no world file is left over without one."""
    used = {layout for layout, _, _ in gen_dev_worlds.DEV_WORLDS}
    assert used == {path.stem for path in LAYOUT_DIR.glob("*.txt")}
    assert set(WORLD_NAMES) == {path.stem for path in WORLD_DIR.glob("dev_*.wbt")}


@pytest.mark.parametrize(("layout_name", "world_name"), [("corridor_30", "dev_corridor_30"), ("corridor_12", "dev_corridor_12")])
def test_straight_corridor_is_about_two_metres(layout_name: str, world_name: str) -> None:
    """The straight corridor is 1.9-2.2 m long (free cells x cell size) at both widths."""
    width_m = {c: size for _, c, size in gen_dev_worlds.DEV_WORLDS}[world_name]
    layout = _layout(layout_name, width_m)
    free_cells = sum(row.count(gen_maze.FLOOR_CHAR) + row.count(gen_maze.START_CHAR) for row in layout.rows)
    assert 1.9 <= free_cells * width_m <= 2.2


def test_passing_world_has_two_robots_facing_each_other() -> None:
    """Robots start at least 1.5 m apart; robot 1 faces east and robot 2 faces west (towards robot 1)."""
    layout = _layout("passing_30", gen_dev_worlds.WIDE_M)
    (row_1, col_1) = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    (row_2, col_2) = gen_maze.cells_with(layout, gen_maze.SECOND_START_WEST_CHAR)[0]
    assert row_1 == row_2 and col_2 > col_1
    assert (col_2 - col_1) * gen_dev_worlds.WIDE_M >= 1.5
    world = (WORLD_DIR / "dev_passing_30.wbt").read_text(encoding="utf-8")
    assert f"rotation 0 0 1 {math.pi:.4f}" in world.split("DEF ROBOT_2")[1]
    assert "rotation" not in world.split("DEF ROBOT_1")[1].split("DEF ROBOT_2")[0]


@pytest.mark.parametrize("name", ["corridor_30", "corridor_12", "corners", "deadend"])
def test_single_robot_worlds_have_one_robot_facing_east(name: str) -> None:
    """All other dev worlds have one robot, at a cell centre, facing east (no rotation line)."""
    world_name = {"corridor_30": "corridor_30", "corridor_12": "corridor_12", "corners": "corners_30", "deadend": "deadend_30"}[name]
    world = (WORLD_DIR / f"dev_{world_name}.wbt").read_text(encoding="utf-8")
    assert "DEF ROBOT_1" in world and "ROBOT_2" not in world
    assert "rotation" not in world.split("DEF ROBOT_1")[1].split("controller")[0]
    assert 'controller "supervisor_logger"' in world  # true poses are logged in every dev world


@pytest.mark.parametrize("cell_size_m", [gen_dev_worlds.WIDE_M, gen_dev_worlds.NARROW_M])
def test_deadend_has_a_full_width_hazard_at_the_end_of_a_branch(cell_size_m: float) -> None:
    """The hazard is a dead end of its own: walls on three sides, so the tile spans the whole corridor."""
    layout = _layout("deadend", cell_size_m)
    (row, col) = gen_maze.cells_with(layout, gen_maze.HAZARD_CHAR)[0]
    around = [layout.rows[row + 1][col], layout.rows[row][col - 1], layout.rows[row][col + 1]]
    assert around == [gen_maze.WALL_CHAR] * 3
    assert layout.rows[row - 1][col] == gen_maze.FLOOR_CHAR


def test_corners_has_a_left_turn_a_right_turn_and_an_opening_on_the_right() -> None:
    """Driving east from S: the corridor turns left (north), then right (east), then a branch opens to the south (right)."""
    layout = _layout("corners", gen_dev_worlds.WIDE_M)
    (row, col) = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    free = lambda r, c: layout.rows[r][c] != gen_maze.WALL_CHAR
    while free(row, col + 1):  # east until the wall: the left turn follows
        col += 1
    assert not free(row, col + 1) and free(row - 1, col)
    while free(row - 1, col):  # north until the wall: the right turn follows
        row -= 1
    assert not free(row - 1, col) and free(row, col + 1)
    openings = []
    while free(row, col + 1):  # east: remember where the right-hand (south) branch is
        col += 1
        if free(row + 1, col):
            openings.append(col)
    assert len(openings) == 1 and openings[0] < col  # the branch is before the end of the corridor
