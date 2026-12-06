"""Checks that every final maze drawing in worlds/layouts/ fits the wall-hugging plan.

Pure Python (no Webots). It guards the SPEC section 4 rules: the mazes have no
loops, so the right-hand rule drives one round trip through every corridor; the
two entrances split that round trip fairly and it is short enough for the time
limit; survivors sit in dead ends; every hazard ends a short dead-end branch, so
turning back at it never cuts off part of the maze; both start cells are dead
ends with the robot facing the closed end.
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

# Longest allowed right-hand round trip, in cell steps (SPEC section 4: it must fit in
# 250 s). The first estimate was about 55 steps at 0.08 m/s, but in Webots the
# motion_test_30 controller needed 5.6-5.9 s per step including turns, dead ends and
# hazards (maze_b: 38 steps in 215 s, maze_c: 40 steps in 235 s), so 42 steps is the
# most that stays under 250 s.
MAX_ROUND_TRIP_STEPS = 42
# Entrance A to entrance B must be this share of the round trip, so both robots
# drive about the same distance (SPEC section 4).
MIN_SHARE_A_TO_B, MAX_SHARE_A_TO_B = 0.40, 0.60


def _open_cells(layout: "gen_maze.Layout", allow_hazard: bool) -> set[Cell]:
    """Return all cells a robot may stand on (everything except walls, and optionally hazards)."""
    blocked = {gen_maze.WALL_CHAR} if allow_hazard else {gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR}
    return {(r, c) for r, row in enumerate(layout.rows) for c, char in enumerate(row) if char not in blocked}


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
    assert len(gen_maze.start_cells(layout)) == 2


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_everything_reachable_without_hazards(path: Path) -> None:
    """A hazard must never be the only route to a survivor, to robot 2, or to a floor cell."""
    layout = _load(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    reachable = _reachable(_open_cells(layout, allow_hazard=False), start)
    targets = gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR) + [(r, c) for r, c, _ in gen_maze.start_cells(layout)]
    for cell in targets:
        assert cell in reachable, f"{path.name}: {cell} is not reachable"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_no_unreachable_pockets(path: Path) -> None:
    """Every open cell can be reached from the start, so no part of the maze is wasted."""
    layout = _load(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    cells = _open_cells(layout, allow_hazard=True)
    assert _reachable(cells, start) == cells


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_survivors_are_in_dead_ends(path: Path) -> None:
    """A survivor must stand in a dead end, never in a corridor the robots drive through.

    A hugging robot only comes within 15 cm of the camera's view of a survivor when
    the cylinder stands in its lane (gen_maze places it against the end wall of the
    dead end), and the front IR sees the cylinder as a wall: on a through-route it
    would turn the robot back and cut the maze in two. A hazard counts as a wall
    here, because the robots turn back at hazards as well.
    """
    layout = _load(path)
    cells = _open_cells(layout, allow_hazard=False)
    for r, c in gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR):
        open_neighbours = [n for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)) if n in cells]
        assert len(open_neighbours) <= 1, f"{path.name}: survivor at {(r, c)} is not in a dead end"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_every_hazard_ends_a_short_dead_end_branch(path: Path) -> None:
    """Each hazard is the far end of a straight dead-end branch, so turning back there cuts nothing off.

    The hazard has exactly one open neighbour, the branch cell. With the hazard counted
    as a wall that cell is a dead end, and the hazard lies straight ahead of a robot
    that drives in, so the robot really drives up to the tile before it turns back.
    """
    layout = _load(path)
    for r, c in gen_maze.cells_with(layout, gen_maze.HAZARD_CHAR):
        exits = gen_maze.open_neighbours(layout, r, c)
        assert len(exits) == 1, f"{path.name}: hazard at {(r, c)} is not at the end of a branch"
        d_row, d_col = gen_maze.DIRECTIONS[exits[0]]
        branch = (r + d_row, c + d_col)
        assert layout.rows[branch[0]][branch[1]] == gen_maze.FLOOR_CHAR, (
            f"{path.name}: {(r, c)} branch cell is not plain floor"
        )
        branch_exits = gen_maze.open_neighbours(layout, *branch, blocked=gen_maze.WALL_CHAR + gen_maze.HAZARD_CHAR)
        assert branch_exits == [exits[0]], f"{path.name}: the branch before the hazard at {(r, c)} is not straight"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_no_open_two_by_two_areas(path: Path) -> None:
    """Every open cell is part of a corridor, never of a wider open area.

    Wall following assumes corridors one cell wide, and a 2 x 2 open square is
    also a tiny loop, which the right-hand rule would not cover.
    """
    cells = _open_cells(_load(path), allow_hazard=True)
    squares = [(r, c) for r, c in cells if {(r + 1, c), (r, c + 1), (r + 1, c + 1)} <= cells]
    assert not squares, f"{path.name}: open 2 x 2 area at {squares}"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_start_cells_are_dead_ends_facing_the_closed_end(path: Path) -> None:
    """Each start cell is an alcove, and its robot faces the closed end.

    The robot then starts with the same two left turns as at any dead end and hugs
    the right wall on the way out, so it picks up its wall at once (tested with
    motion_test_30). The only way out is therefore straight behind the robot.
    """
    layout = _load(path)
    for r, c, direction in gen_maze.start_cells(layout):
        exits = gen_maze.open_neighbours(layout, r, c)
        assert exits == [(direction + 2) % 4], f"{path.name}: start cell {(r, c)} has exits {exits}"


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
    robot_1, robot_2 = [(r, c) for r, c, _ in gen_maze.start_cells(layout)]
    for parked, other in ((robot_1, robot_2), (robot_2, robot_1)):
        rest = free - {parked}
        assert _reachable(rest, other) == rest, f"{path.name}: a robot at {parked} cuts the maze in two"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_no_loops(path: Path) -> None:
    """No maze contains a loop, with hazards counted as walls.

    The right-hand rule only drives through every corridor in a maze without loops
    (SPEC section 4). A connected graph has no cycle exactly when it has one edge
    fewer than vertices, so the count is taken over the part reachable from S.
    """
    layout = _load(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    cells = _reachable(_open_cells(layout, allow_hazard=False), start)
    edges = sum(((r + 1, c) in cells) + ((r, c + 1) in cells) for r, c in cells)
    assert edges == len(cells) - 1


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_right_hand_round_trip_covers_the_maze_fairly(path: Path) -> None:
    """The right-hand round trip from S visits every cell, passes B, splits fairly and is short enough.

    Robot 1 drives A -> B and robot 2 B -> A; these are the two halves of the same
    round trip, so together they cover the maze once.
    """
    layout = _load(path)
    trip = gen_maze.right_hand_round_trip(layout)
    assert trip[0] == trip[-1] == gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    assert set(trip) == _open_cells(layout, allow_hazard=False)
    steps, a_to_b = gen_maze.round_trip_split(layout)
    assert a_to_b > 0, f"{path.name}: the round trip never passes entrance B"
    assert MIN_SHARE_A_TO_B <= a_to_b / steps <= MAX_SHARE_A_TO_B
    assert steps <= MAX_ROUND_TRIP_STEPS
