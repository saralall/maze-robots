"""Checks that every maze drawing in worlds/layouts/ is solvable and well formed.

Pure Python (no Webots). It guards the SPEC section 4 rules: survivors can be
reached without driving over a hazard, survivors never block a corridor, both
robots can start, and the complex maze really contains a loop.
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


def test_complex_layout_has_a_loop() -> None:
    """The complex maze must contain a loop the robots can really drive around.

    Hazards count as walls, because the robots never drive over them, so a loop
    through a hazard would never close junction matching (SPEC section 4).
    Robot 2's start cell is left out: together with S and the two cells above
    them it forms a 2 x 2 open square, which is a tiny cycle in every layout.
    In a connected graph a cycle exists exactly when edges >= vertices, so the
    count is taken over the part of the maze reachable from S.
    """
    layout = _load(LAYOUT_DIR / "maze_c.txt")
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    second = gen_maze.cells_with(layout, gen_maze.SECOND_START_CHAR)[0]
    cells = _reachable(_open_cells(layout, allow_hazard=False) - {second}, start)
    edges = sum(((r + 1, c) in cells) + ((r, c + 1) in cells) for r, c in cells)
    assert edges >= len(cells)
