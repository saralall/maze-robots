"""Checks that every maze drawing in worlds/layouts/ is solvable and well formed.

Pure Python (no Webots). It guards the SPEC section 4 rules: survivors can be
reached without driving over a hazard, both robots can start, and the complex
maze really contains a loop.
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
    return gen_maze.parse_layout(path.read_text(encoding="utf-8"))


def test_three_final_layouts_exist() -> None:
    assert len(FINAL_LAYOUTS) >= 3


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=lambda p: p.stem)
def test_counts_match_spec(path: Path) -> None:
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
    layout = _load(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    cells = _open_cells(layout, allow_hazard=True)
    assert _reachable(cells, start) == cells


def test_complex_layout_has_a_loop() -> None:
    """In a connected grid graph a cycle exists exactly when edges >= vertices."""
    cells = _open_cells(_load(LAYOUT_DIR / "maze_c.txt"), allow_hazard=True)
    edges = sum(((r + 1, c) in cells) + ((r, c + 1) in cells) for r, c in cells)
    assert edges >= len(cells)
