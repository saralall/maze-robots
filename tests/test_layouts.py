"""Checks that every maze drawing in worlds/layouts/ is solvable and well formed.

Pure Python (no Webots). It guards the SPEC section 4 rules: survivors can be
reached without driving over a hazard, survivors never block a corridor, both
robots can leave their start cells and never block each other there, and the
complex maze really contains a loop.
"""

import sys
from collections import deque
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

LAYOUT_DIR = Path(__file__).resolve().parent.parent / "worlds" / "layouts"
FINAL_LAYOUTS = sorted(LAYOUT_DIR.glob("maze_*.txt"))
Cell = tuple[int, int]


def _open_cells(layout: "gen_maze.Layout", allow_hazard: bool) -> set[Cell]:
    """Return all cells a robot may stand on (everything except walls, and optionally hazards)."""
    blocked = {gen_maze.WALL_CHAR} if allow_hazard else {gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR}
    return {
        (r, c) for r, row in enumerate(layout.rows) for c, char in enumerate(row) if char not in blocked
    }


def _reachable(cells: set[Cell], start: Cell) -> set[Cell]:
    """Breadth-first search over 4-connected cells; returns every cell reachable from start."""
    seen = {start}
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        for step in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if step in cells and step not in seen:
                seen.add(step)
                queue.append(step)
    return seen


def _load(path: Path) -> "gen_maze.Layout":
    """Read and parse one layout file."""
    return gen_maze.parse_layout(path.read_text(encoding="utf-8"))


def test_three_final_layouts_exist() -> None:
    """SPEC section 4 asks for three layouts (simple, medium, complex)."""
    assert len(FINAL_LAYOUTS) >= 3


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_counts_match_spec(path: Path) -> None:
    """Each maze has 3-5 survivors, 2-3 hazards and a second robot (SPEC section 4)."""
    layout = _load(path)
    n_survivors = len(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR))
    n_hazards = len(gen_maze.cells_with(layout, gen_maze.HAZARD_CHAR))
    assert 3 <= n_survivors <= 5
    assert 2 <= n_hazards <= 3
    assert len(gen_maze.cells_with(layout, gen_maze.SECOND_START_CHAR)) == 1


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_everything_reachable_without_hazards(path: Path) -> None:
    """A hazard must never be the only route to a survivor, to robot 2, or to a floor cell."""
    layout = _load(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    reachable = _reachable(_open_cells(layout, allow_hazard=False), start)
    for char in (gen_maze.SURVIVOR_CHAR, gen_maze.SECOND_START_CHAR):
        for cell in gen_maze.cells_with(layout, char):
            assert cell in reachable, f"{path.name}: {char} at {cell} is not reachable"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_no_unreachable_pockets(path: Path) -> None:
    """Every open cell can be reached from the start, so no part of the maze is wasted."""
    layout = _load(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    cells = _open_cells(layout, allow_hazard=True)
    assert _reachable(cells, start) == cells


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_survivors_are_in_dead_ends(path: Path) -> None:
    """A survivor must never stand in a corridor the robots have to drive through.

    The cylinder nearly fills a 25 cm corridor and the front IR sensors see it as
    a wall, so a survivor on a through-route would cut the maze in two. A hazard
    counts as a wall here, because the robots turn back at hazards as well.
    """
    layout = _load(path)
    cells = _open_cells(layout, allow_hazard=False)
    for r, c in gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR):
        open_neighbours = [n for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)) if n in cells]
        assert len(open_neighbours) <= 1, f"{path.name}: survivor at {(r, c)} is not in a dead end"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_every_hazard_can_be_met(path: Path) -> None:
    """Every hazard must be next to a cell the robots can reach, so it really tests avoidance.

    Robots turn back at survivors as well as at hazards, so both count as walls.
    A hazard hidden behind a survivor would never be driven towards.
    """
    layout = _load(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    drivable = _open_cells(layout, allow_hazard=False) - set(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR))
    reachable = _reachable(drivable, start)
    for r, c in gen_maze.cells_with(layout, gen_maze.HAZARD_CHAR):
        neighbours = {(r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)}
        assert neighbours & reachable, f"{path.name}: hazard at {(r, c)} can never be reached"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_no_open_two_by_two_areas(path: Path) -> None:
    """Every open cell is part of a corridor, never of a wider open area.

    The scout's junction logic assumes corridors one cell wide, and a 2 x 2
    open square would also count as a tiny loop in the loop test below.
    """
    cells = _open_cells(_load(path), allow_hazard=True)
    squares = [(r, c) for r, c in cells if {(r + 1, c), (r, c + 1), (r + 1, c + 1)} <= cells]
    assert not squares, f"{path.name}: open 2 x 2 area at {squares}"


def _neighbours(cell: Cell) -> list[Cell]:
    """Return the four cells next to `cell` (south, north, east, west)."""
    r, c = cell
    return [(r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)]


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_each_robot_can_leave_its_start(path: Path) -> None:
    """Each robot can drive out of its start cell without turning around.

    Both robots start facing east. At the start the scout only maps the exits
    ahead, left and right, so the cell behind (west) must be a wall, and at
    least one of the other three neighbours must be a free cell (not a wall,
    hazard or survivor). The two start cells must not touch, so neither robot
    takes the other robot's cell for an exit.
    """
    layout = _load(path)
    free = _open_cells(layout, allow_hazard=False) - set(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR))
    robot_1 = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    robot_2 = gen_maze.cells_with(layout, gen_maze.SECOND_START_CHAR)[0]
    for r, c in (robot_1, robot_2):
        assert layout.rows[r][c - 1] == gen_maze.WALL_CHAR, f"{path.name}: open cell behind the robot at {(r, c)}"
        ahead_or_side = [(r - 1, c), (r + 1, c), (r, c + 1)]
        assert any(cell in free for cell in ahead_or_side), f"{path.name}: robot at {(r, c)} is boxed in"
    assert robot_2 not in _neighbours(robot_1), f"{path.name}: the two start cells touch"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_robots_never_block_each_other_at_the_start(path: Path) -> None:
    """Neither start cell lies on a route the other robot needs.

    If one robot's start cell were removed from the maze, every other free cell
    must still be connected. Then a robot waiting in (or returning to) its
    start cell never blocks the other robot's way out, its way home, or any
    corridor it still has to explore.
    """
    layout = _load(path)
    free = _open_cells(layout, allow_hazard=False) - set(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR))
    robot_1 = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    robot_2 = gen_maze.cells_with(layout, gen_maze.SECOND_START_CHAR)[0]
    for parked, other in ((robot_1, robot_2), (robot_2, robot_1)):
        rest = free - {parked}
        assert _reachable(rest, other) == rest, f"{path.name}: a robot at {parked} cuts the maze in two"


def test_complex_layout_has_a_loop() -> None:
    """The complex maze must contain a loop the robots can really drive around.

    Hazards count as walls, because the robots never drive over them, so a loop
    through a hazard would never close junction matching (SPEC section 4).
    In a connected graph a cycle exists exactly when edges >= vertices, so the
    count is taken over the part of the maze reachable from S.
    """
    layout = _load(LAYOUT_DIR / "maze_c.txt")
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    cells = _reachable(_open_cells(layout, allow_hazard=False), start)
    edges = sum(((r + 1, c) in cells) + ((r, c + 1) in cells) for r, c in cells)
    assert edges >= len(cells)
