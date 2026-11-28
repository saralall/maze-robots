"""Junction map of the maze: exploration (DFS), return path (BFS) and merging.

The robot does not build a grid. It only remembers junctions (places where it
had to make a decision: crossings, corners and dead ends) and the corridors
between them. Each junction stores its world position, the status of each
exit and which junction lies behind each explored exit.

Directions are absolute compass directions "N", "E", "S", "W" with N = +y and
E = +x, so maps from both robots use the same names. Exit status is one of
"unexplored", "explored" or "blocked".

This module is pure Python: it uses no devices and does not import Webots,
so it can be tested with pytest.
"""

import math
from collections import deque
from dataclasses import dataclass, field

from datatypes import Openings, Pose

# Directions in counter-clockwise order. Turning left moves one step forward
# in this list, turning right one step back. This matches the heading
# convention (0 rad = east, angles grow counter-clockwise).
DIRECTIONS_CCW = ("E", "N", "W", "S")

# Exit statuses ranked by how much we know. Statuses only ever move up this
# ranking, so information received late (or twice) can never make an exit
# look less explored than it is. This also makes merging order-independent.
STATUS_RANK = {"unexplored": 0, "explored": 1, "blocked": 2}


def turn_left(direction: str) -> str:
    """Return the direction 90 degrees counter-clockwise of `direction`."""
    index = DIRECTIONS_CCW.index(direction)
    return DIRECTIONS_CCW[(index + 1) % 4]


def turn_right(direction: str) -> str:
    """Return the direction 90 degrees clockwise of `direction`."""
    index = DIRECTIONS_CCW.index(direction)
    return DIRECTIONS_CCW[(index - 1) % 4]


def opposite(direction: str) -> str:
    """Return the direction 180 degrees from `direction`."""
    index = DIRECTIONS_CCW.index(direction)
    return DIRECTIONS_CCW[(index + 2) % 4]


def heading_to_direction(heading_rad: float) -> str:
    """Return the compass direction closest to a heading.

    Args:
        heading_rad: Heading in radians, counter-clockwise from east.

    Returns:
        One of "N", "E", "S", "W".
    """
    # Each direction covers a 90-degree sector centred on its heading.
    quarter_turns = round(heading_rad / (math.pi / 2))
    return DIRECTIONS_CCW[quarter_turns % 4]


def direction_to_heading(direction: str) -> float:
    """Return the heading in radians (counter-clockwise from east) of a direction.

    Args:
        direction: One of "N", "E", "S", "W".

    Returns:
        Heading in radians in the range [0, 3*pi/2].
    """
    return DIRECTIONS_CCW.index(direction) * (math.pi / 2)


def is_junction(openings: Openings) -> bool:
    """Return True if the robot has reached a place where it must decide.

    That is any side opening (crossing, T-junction, corner) or a blocked
    front (corner or dead end). In a plain corridor both sides are walls and
    the front is open.
    """
    return openings.left or openings.right or not openings.front


def right_hand_exit(exits: dict[str, str], heading: str) -> str:
    """Choose an exit by the right-hand rule: right, straight, left, else back.

    Used only as a fallback when no route home is known. Blocked exits are
    skipped. Turning back is always possible, because that is where the
    robot came from.

    Args:
        exits: Exit statuses of the current junction.
        heading: Direction the robot faces ("N", "E", "S", "W").

    Returns:
        The absolute direction to leave in.
    """
    for direction in (turn_right(heading), heading, turn_left(heading)):
        if direction in exits and exits[direction] != "blocked":
            return direction
    return opposite(heading)


@dataclass
class Junction:
    """One junction of the map.

    Attributes:
        x: World x position in metres.
        y: World y position in metres.
        exits: Status of each open direction, for example {"N": "unexplored"}.
            Directions with a wall are not stored.
        neighbours: For each explored exit, the id of the junction behind it.
    """

    x: float
    y: float
    exits: dict[str, str] = field(default_factory=dict)
    neighbours: dict[str, int] = field(default_factory=dict)


class JunctionGraph:
    """The robot's map: junctions, corridors between them and found survivors."""

    def __init__(self, match_radius_m: float, survivor_radius_m: float) -> None:
        """Create an empty map.

        Args:
            match_radius_m: Two junction positions closer than this (in metres)
                are treated as the same junction.
            survivor_radius_m: Two survivor positions closer than this (in
                metres) are treated as the same survivor.
        """
        self.match_radius_m = match_radius_m
        self.survivor_radius_m = survivor_radius_m
        self.junctions: list[Junction] = []  # the list index is the junction id
        self.survivors: list[tuple[float, float]] = []
        # Junctions this robot has visited, in visiting order. Used as the DFS
        # stack: the newest junction that still has unexplored exits is where
        # the robot backtracks to.
        self.dfs_stack: list[int] = []

    def match_or_add(self, pose: Pose) -> int:
        """Return the id of the junction at `pose`, adding it if it is new.

        Odometry drifts, so the robot never comes back to exactly the same
        coordinates. A known junction within the match radius is therefore
        treated as the same one; if several are in range, the closest wins.
        Matching an old junction is how loops in the maze are recognised.

        Args:
            pose: Robot pose at the junction centre; only x and y are used.

        Returns:
            The junction id.
        """
        return self._match_or_add_xy(pose.x, pose.y)

    def _match_or_add_xy(self, x: float, y: float) -> int:
        """Return the id of the junction at (x, y) in metres, adding it if new."""
        best_id = -1
        best_dist = self.match_radius_m
        for jid, junction in enumerate(self.junctions):
            dist = math.hypot(junction.x - x, junction.y - y)
            if dist <= best_dist:
                best_id = jid
                best_dist = dist
        if best_id >= 0:
            return best_id
        self.junctions.append(Junction(x, y))
        return len(self.junctions) - 1

    def mark_exit(self, jid: int, direction: str, status: str) -> None:
        """Record the status of one exit of a junction.

        The status is only changed if the new one ranks higher (see
        STATUS_RANK), so for example seeing an opening again never turns an
        explored exit back into an unexplored one.

        Args:
            jid: Junction id.
            direction: Absolute direction of the exit ("N", "E", "S", "W").
            status: "unexplored", "explored" or "blocked".
        """
        exits = self.junctions[jid].exits
        old = exits.get(direction)
        if old is None or STATUS_RANK[status] > STATUS_RANK[old]:
            exits[direction] = status

    def connect(self, jid_a: int, dir_a: str, jid_b: int, dir_b: str) -> None:
        """Record that a corridor joins two junctions and mark it explored.

        Args:
            jid_a: Junction the robot left.
            dir_a: Direction in which it left `jid_a`.
            jid_b: Junction the robot arrived at.
            dir_b: Direction from `jid_b` back into the same corridor.
        """
        self.junctions[jid_a].neighbours[dir_a] = jid_b
        self.junctions[jid_b].neighbours[dir_b] = jid_a
        self.mark_exit(jid_a, dir_a, "explored")
        self.mark_exit(jid_b, dir_b, "explored")

    def has_unexplored(self, jid: int) -> bool:
        """Return True if junction `jid` has at least one unexplored exit."""
        return "unexplored" in self.junctions[jid].exits.values()

    def next_unexplored(self, jid: int, heading: str) -> str | None:
        """Choose an unexplored exit of a junction.

        Exits are tried in the order right, straight, left, back, relative to
        the direction the robot is facing (SPEC §7). A fixed order makes the
        robot's choice predictable and easy to check in tests.

        Args:
            jid: Junction id.
            heading: Direction the robot is facing ("N", "E", "S", "W").

        Returns:
            The absolute direction of the chosen exit, or None if every exit is
            explored or blocked.
        """
        exits = self.junctions[jid].exits
        candidates = (turn_right(heading), heading, turn_left(heading), opposite(heading))
        for direction in candidates:
            if exits.get(direction) == "unexplored":
                return direction
        return None

    def dfs_direction(self, jid: int, heading: str) -> str | None:
        """Choose where to go next when exploring (depth-first search).

        Depth-first search keeps going deeper while the current junction has
        an unexplored exit. At a junction with nothing left, it backtracks to
        the most recently visited junction that still has unexplored exits.
        Unlike a textbook DFS, the robot drives back along the shortest known
        route (BFS), not necessarily the way it came. This matters after a
        loop has been closed or after the other robot shared its map.

        Args:
            jid: Junction the robot is at.
            heading: Direction the robot is facing ("N", "E", "S", "W").

        Returns:
            The absolute direction to leave in, or None when this robot has
            nothing left to explore (it should then return to the start).
        """
        if jid not in self.dfs_stack:
            self.dfs_stack.append(jid)

        direction = self.next_unexplored(jid, heading)
        if direction is not None:
            return direction

        # Drop finished junctions from the top of the stack. Their exits may
        # also have been explored by the other robot, which is what saves
        # time when maps are shared.
        while self.dfs_stack and not self.has_unexplored(self.dfs_stack[-1]):
            self.dfs_stack.pop()
        if not self.dfs_stack:
            return None

        path = self.path_to(jid, self.dfs_stack[-1])
        if len(path) < 2:
            # The backtrack target is not reachable through known corridors.
            # This should not happen for junctions the robot visited itself.
            return None
        return self.direction_between(path[0], path[1])

    def path_to(self, start: int, goal: int) -> list[int]:
        """Find the shortest route between two junctions (breadth-first search).

        BFS visits junctions in order of the number of corridors from the
        start, so the first time it reaches the goal it has used the fewest
        corridors. Corridor lengths are ignored, which keeps the algorithm
        simple; in a maze of similar-length corridors this is close enough.

        Args:
            start: Junction id to start from.
            goal: Junction id to reach.

        Returns:
            Junction ids from start to goal, both included. [start] if they are
            the same, an empty list if the goal cannot be reached.
        """
        came_from: dict[int, int] = {start: start}
        queue = deque([start])
        while queue:
            current = queue.popleft()
            if current == goal:
                break
            for neighbour in self.junctions[current].neighbours.values():
                if neighbour not in came_from:
                    came_from[neighbour] = current
                    queue.append(neighbour)

        if goal not in came_from:
            return []
        # Walk back from the goal to the start, then reverse the result.
        path = [goal]
        while path[-1] != start:
            path.append(came_from[path[-1]])
        path.reverse()
        return path

    def direction_between(self, jid_a: int, jid_b: int) -> str | None:
        """Return the direction to leave `jid_a` to reach neighbour `jid_b`.

        Returns:
            The absolute direction, or None if the two are not connected.
        """
        for direction, neighbour in self.junctions[jid_a].neighbours.items():
            if neighbour == jid_b:
                return direction
        return None

    def is_known_survivor(self, x: float, y: float) -> bool:
        """Return True if a survivor is already recorded near (x, y) in metres."""
        return any(
            math.hypot(sx - x, sy - y) <= self.survivor_radius_m
            for sx, sy in self.survivors
        )

    def add_survivor(self, x: float, y: float) -> bool:
        """Record a survivor at (x, y) in metres unless it is already known.

        Returns:
            True if the survivor was new.
        """
        if self.is_known_survivor(x, y):
            return False
        self.survivors.append((x, y))
        return True

    def merge(self, msg: dict) -> None:
        """Add the information in a received radio message to this map.

        Junctions are matched by position (not by id), because each robot
        numbers its own junctions. Exit statuses only move up the ranking,
        so merging the same message twice, or in any order, gives the same map.

        Message types (see comms.py):
            junction: "pos", "exits", and optionally "from" + "dir" for the
                corridor the sender used to arrive.
            survivor: "pos" of the survivor.
            hazard: "jid_pos" of the junction and "dir" of the blocked exit.
            Other types are ignored.

        Args:
            msg: A decoded message dictionary.
        """
        msg_type = msg.get("type")
        if msg_type == "junction":
            x, y = msg["pos"]
            jid = self._match_or_add_xy(x, y)
            for direction, status in msg["exits"].items():
                self.mark_exit(jid, direction, status)
            if "from" in msg:
                from_x, from_y = msg["from"]
                from_jid = self._match_or_add_xy(from_x, from_y)
                if from_jid != jid:
                    self.connect(from_jid, msg["dir"], jid, opposite(msg["dir"]))
        elif msg_type == "survivor":
            x, y = msg["pos"]
            self.add_survivor(x, y)
        elif msg_type == "hazard":
            x, y = msg["jid_pos"]
            jid = self._match_or_add_xy(x, y)
            self.mark_exit(jid, msg["dir"], "blocked")
