"""Tests for mapping.py: directions, junction matching, DFS, BFS and merging."""

import math

import pytest

from datatypes import Openings, Pose
from mapping import (
    JunctionGraph,
    direction_to_heading,
    heading_to_direction,
    is_junction,
    opposite,
    right_hand_exit,
    turn_left,
    turn_right,
)

MATCH_RADIUS_M = 0.10
SURVIVOR_RADIUS_M = 0.15


def make_graph() -> JunctionGraph:
    """Return an empty graph with the default radii."""
    return JunctionGraph(MATCH_RADIUS_M, SURVIVOR_RADIUS_M)


def add(graph: JunctionGraph, x: float, y: float, exits: dict[str, str]) -> int:
    """Add a junction at (x, y) with the given exits and return its id."""
    jid = graph.match_or_add(Pose(x, y, 0.0))
    for direction, status in exits.items():
        graph.mark_exit(jid, direction, status)
    return jid


# --- direction helpers -------------------------------------------------------


def test_turns_and_opposite() -> None:
    """Left, right and opposite follow the compass."""
    assert turn_left("N") == "W"
    assert turn_right("N") == "E"
    assert turn_left("S") == "E"
    assert turn_right("W") == "N"
    assert opposite("E") == "W"


@pytest.mark.parametrize(
    ("heading_rad", "direction"),
    [
        (0.0, "E"),
        (math.pi / 2, "N"),
        (math.pi, "W"),
        (-math.pi, "W"),
        (-math.pi / 2, "S"),
        (3 * math.pi / 2, "S"),
        (0.7, "E"),  # just under 45 degrees still counts as east
        (0.9, "N"),  # just over 45 degrees counts as north
    ],
)
def test_heading_to_direction(heading_rad: float, direction: str) -> None:
    """Headings snap to the nearest compass direction, also when negative."""
    assert heading_to_direction(heading_rad) == direction


def test_direction_heading_round_trip() -> None:
    """Converting a direction to a heading and back gives the same direction."""
    for direction in ("N", "E", "S", "W"):
        assert heading_to_direction(direction_to_heading(direction)) == direction


def test_is_junction() -> None:
    """A plain corridor is not a junction; side openings or a wall ahead are."""
    assert not is_junction(Openings(front=True, left=False, right=False))
    assert is_junction(Openings(front=True, left=True, right=False))
    assert is_junction(Openings(front=True, left=False, right=True))
    assert is_junction(Openings(front=False, left=False, right=False))


def test_right_hand_exit() -> None:
    """The right-hand rule prefers right, skips blocked exits, else turns back."""
    assert right_hand_exit({"E": "explored", "N": "explored"}, "N") == "E"
    assert right_hand_exit({"E": "blocked", "N": "explored"}, "N") == "N"
    assert right_hand_exit({}, "N") == "S"


# --- junction matching -------------------------------------------------------


def test_match_inside_radius_returns_same_junction() -> None:
    """A second sighting within the match radius is the same junction."""
    graph = make_graph()
    first = graph.match_or_add(Pose(1.0, 1.0, 0.0))
    second = graph.match_or_add(Pose(1.06, 0.95, 0.0))
    assert first == second
    assert len(graph.junctions) == 1


def test_match_outside_radius_adds_junction() -> None:
    """A sighting farther than the match radius is a new junction."""
    graph = make_graph()
    first = graph.match_or_add(Pose(1.0, 1.0, 0.0))
    second = graph.match_or_add(Pose(1.2, 1.0, 0.0))
    assert first != second
    assert len(graph.junctions) == 2


def test_match_picks_closest_junction() -> None:
    """If two junctions are in range, the closest one is chosen."""
    graph = make_graph()
    graph.match_or_add(Pose(0.0, 0.0, 0.0))
    near = graph.match_or_add(Pose(0.15, 0.0, 0.0))
    assert graph.match_or_add(Pose(0.10, 0.0, 0.0)) == near


# --- exit status -------------------------------------------------------------


def test_mark_exit_never_downgrades() -> None:
    """Explored or blocked exits stay that way when seen as open again."""
    graph = make_graph()
    jid = add(graph, 0.0, 0.0, {"N": "explored", "E": "blocked"})
    graph.mark_exit(jid, "N", "unexplored")
    graph.mark_exit(jid, "E", "explored")
    assert graph.junctions[jid].exits == {"N": "explored", "E": "blocked"}


def test_connect_marks_both_ends_explored() -> None:
    """Connecting two junctions records the corridor in both directions."""
    graph = make_graph()
    a = add(graph, 0.0, 0.0, {"N": "unexplored"})
    b = add(graph, 0.0, 0.5, {"E": "unexplored"})
    graph.connect(a, "N", b, "S")
    assert graph.junctions[a].exits["N"] == "explored"
    assert graph.junctions[b].exits["S"] == "explored"
    assert graph.direction_between(a, b) == "N"
    assert graph.direction_between(b, a) == "S"


def test_next_unexplored_order_right_straight_left_back() -> None:
    """Exits are chosen right first, then straight, then left, then back."""
    graph = make_graph()
    jid = add(graph, 0.0, 0.0, {d: "unexplored" for d in "NESW"})
    # Facing north: right = E, straight = N, left = W, back = S.
    expected_order = ["E", "N", "W", "S"]
    for direction in expected_order:
        assert graph.next_unexplored(jid, "N") == direction
        graph.mark_exit(jid, direction, "explored")
    assert graph.next_unexplored(jid, "N") is None


def test_next_unexplored_skips_blocked() -> None:
    """A blocked exit is never chosen."""
    graph = make_graph()
    jid = add(graph, 0.0, 0.0, {"E": "blocked", "N": "unexplored"})
    assert graph.next_unexplored(jid, "N") == "N"


# --- BFS ---------------------------------------------------------------------


def make_loop_graph() -> tuple[JunctionGraph, list[int]]:
    """Build a square loop a-b-c-d-a plus a dead end e behind c.

    Layout (north is up):

        d --- c --- e
        |     |
        a --- b
    """
    graph = make_graph()
    a = add(graph, 0.0, 0.0, {})
    b = add(graph, 0.5, 0.0, {})
    c = add(graph, 0.5, 0.5, {})
    d = add(graph, 0.0, 0.5, {})
    e = add(graph, 1.0, 0.5, {})
    graph.connect(a, "E", b, "W")
    graph.connect(b, "N", c, "S")
    graph.connect(c, "W", d, "E")
    graph.connect(d, "S", a, "N")
    graph.connect(c, "E", e, "W")
    return graph, [a, b, c, d, e]


def test_path_to_same_junction() -> None:
    """The path from a junction to itself is just that junction."""
    graph, (a, *_) = make_loop_graph()
    assert graph.path_to(a, a) == [a]


def test_path_to_takes_fewest_corridors() -> None:
    """BFS finds a shortest route, using either side of the loop."""
    graph, (a, b, c, d, e) = make_loop_graph()
    assert graph.path_to(a, e) in ([a, b, c, e], [a, d, c, e])
    assert graph.path_to(b, d) in ([b, a, d], [b, c, d])
    assert graph.path_to(e, b) == [e, c, b]


def test_path_to_unreachable_is_empty() -> None:
    """A junction with no known corridor to it cannot be reached."""
    graph, (a, *_) = make_loop_graph()
    lonely = add(graph, 3.0, 3.0, {})
    assert graph.path_to(a, lonely) == []


# --- DFS ---------------------------------------------------------------------


def test_dfs_explores_here_first() -> None:
    """With an unexplored exit at the current junction, DFS takes it."""
    graph = make_graph()
    jid = add(graph, 0.0, 0.0, {"N": "unexplored", "E": "unexplored"})
    assert graph.dfs_direction(jid, "N") == "E"
    assert graph.dfs_stack == [jid]


def test_dfs_backtracks_to_newest_unfinished_junction() -> None:
    """At a dead end, DFS heads back toward the newest junction with work left.

    Corridor a -> b -> c (dead end). a has another unexplored exit, b has one
    too, so from c the robot must go back to b, not to a.
    """
    graph = make_graph()
    a = add(graph, 0.0, 0.0, {"N": "unexplored", "W": "unexplored"})
    graph.dfs_direction(a, "N")
    b = add(graph, 0.0, 0.5, {"N": "unexplored", "E": "unexplored"})
    graph.connect(a, "N", b, "S")
    graph.dfs_direction(b, "N")
    c = add(graph, 0.5, 0.5, {})
    graph.connect(b, "E", c, "W")

    assert graph.dfs_direction(c, "E") == "W"  # back toward b
    assert graph.dfs_stack[-1] == b


def test_dfs_skips_junctions_finished_by_other_robot() -> None:
    """Junctions whose exits were explored meanwhile are dropped from the stack."""
    graph = make_graph()
    a = add(graph, 0.0, 0.0, {"N": "unexplored", "W": "unexplored"})
    graph.dfs_direction(a, "N")
    b = add(graph, 0.0, 0.5, {"N": "unexplored", "E": "unexplored"})
    graph.connect(a, "N", b, "S")
    graph.dfs_direction(b, "N")
    c = add(graph, 0.5, 0.5, {})
    graph.connect(b, "E", c, "W")
    # The other robot reports that b's north exit is explored.
    graph.mark_exit(b, "N", "explored")

    assert graph.dfs_direction(c, "E") == "W"  # through b on the way to a
    assert graph.dfs_stack[-1] == a


def test_dfs_returns_none_when_everything_explored() -> None:
    """When no visited junction has unexplored exits, exploration is done."""
    graph = make_graph()
    a = add(graph, 0.0, 0.0, {"N": "unexplored"})
    graph.dfs_direction(a, "N")
    b = add(graph, 0.0, 0.5, {})
    graph.connect(a, "N", b, "S")
    assert graph.dfs_direction(b, "N") is None
    assert graph.dfs_stack == []


# --- survivors ---------------------------------------------------------------


def test_add_survivor_ignores_duplicates() -> None:
    """A survivor seen twice nearby is only recorded once."""
    graph = make_graph()
    assert graph.add_survivor(1.0, 1.0)
    assert not graph.add_survivor(1.1, 1.0)
    assert graph.add_survivor(1.5, 1.0)
    assert len(graph.survivors) == 2


# --- merge -------------------------------------------------------------------


def junction_msg() -> dict:
    """Return a junction message that also reports the corridor used."""
    return {
        "v": 1, "type": "junction", "robot": 2, "t": 1.0,
        "pos": [0.0, 0.5], "exits": {"S": "explored", "E": "unexplored"},
        "from": [0.0, 0.0], "dir": "N",
    }


def test_merge_junction_adds_junctions_and_corridor() -> None:
    """A junction message adds both ends and the corridor between them."""
    graph = make_graph()
    graph.merge(junction_msg())
    a = graph.match_or_add(Pose(0.0, 0.0, 0.0))
    b = graph.match_or_add(Pose(0.0, 0.5, 0.0))
    assert len(graph.junctions) == 2
    assert graph.path_to(a, b) == [a, b]
    assert graph.junctions[b].exits == {"S": "explored", "E": "unexplored"}


def test_merge_matches_existing_junction_by_position() -> None:
    """A reported junction near a known one updates it instead of adding one."""
    graph = make_graph()
    jid = add(graph, 0.03, 0.52, {"E": "unexplored", "N": "unexplored"})
    graph.merge(junction_msg())
    assert graph.junctions[jid].exits["E"] == "unexplored"
    assert graph.junctions[jid].exits["N"] == "unexplored"
    assert graph.junctions[jid].exits["S"] == "explored"


def test_merge_never_downgrades_and_is_repeatable() -> None:
    """Merging an older message, or the same one twice, loses no information."""
    graph = make_graph()
    graph.merge(junction_msg())
    b = graph.match_or_add(Pose(0.0, 0.5, 0.0))
    graph.mark_exit(b, "E", "explored")
    graph.merge(junction_msg())
    assert graph.junctions[b].exits["E"] == "explored"
    assert len(graph.junctions) == 2


def test_merge_survivor_and_hazard() -> None:
    """Survivor messages add survivors; hazard messages block an exit."""
    graph = make_graph()
    jid = add(graph, 0.0, 0.0, {"N": "unexplored"})
    graph.merge({"v": 1, "type": "survivor", "robot": 2, "t": 1.0, "pos": [1.0, 1.0]})
    graph.merge({"v": 1, "type": "hazard", "robot": 2, "t": 2.0,
                 "pos": [0.0, 0.2], "jid_pos": [0.0, 0.0], "dir": "N"})
    assert graph.survivors == [(1.0, 1.0)]
    assert graph.junctions[jid].exits["N"] == "blocked"


def test_merge_ignores_status_messages() -> None:
    """Status messages do not change the map."""
    graph = make_graph()
    graph.merge({"v": 1, "type": "status", "robot": 2, "t": 1.0, "state": "DONE"})
    assert graph.junctions == []
