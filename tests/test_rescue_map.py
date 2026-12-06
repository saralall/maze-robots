"""Tests for analysis/rescue_map.py: the BFS rescue routes (pure Python, no Webots needed)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "analysis"))

import rescue_map  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

# S and < are the entrances; H is a hazard, which blocks like a wall.
MAZE = """
#######
#S...R#
#.###.#
#..H..#
#.#####
#....<#
#######
"""


def _layout():
    """The test maze at 30 cm cells."""
    return rescue_map.gen_maze.parse_layout(MAZE)


def test_route_is_shortest_and_connected() -> None:
    """From S (1, 1) to R (1, 5) along the top row: 4 steps, each to a neighbour cell."""
    route = rescue_map.shortest_route(_layout(), (1, 1), (1, 5))
    assert route == [(1, 1), (1, 2), (1, 3), (1, 4), (1, 5)]


def test_hazard_blocks_the_route() -> None:
    """(3, 4) is only reachable past the hazard at (3, 3) from the left, so the route goes round via R."""
    route = rescue_map.shortest_route(_layout(), (3, 1), (3, 4))
    assert route is not None and (3, 3) not in route
    assert route[0] == (3, 1) and route[-1] == (3, 4)


def test_unreachable_goal_gives_none() -> None:
    """A wall cell can't be reached."""
    assert rescue_map.shortest_route(_layout(), (1, 1), (0, 0)) is None


def test_best_route_uses_the_nearer_entrance() -> None:
    """(5, 4) is one step from entrance B at (5, 5) and far from S."""
    route = rescue_map.best_route(_layout(), [(1, 1), (5, 5)], (5, 4))
    assert route == [(5, 5), (5, 4)]
