"""Pure helpers for the supervisor's demo visuals: radio events, coverage and overlay text.

Kept free of any Webots import so that it can be tested with pytest. The Webots
side (trails, label, survivor colours) is in visuals.py.
Devices used: none.

The overlay shows what an observer of the rescue would like to see: the time,
each robot's state as it reports it by radio, how many survivors have been
reported, how much of the maze has been driven (from the true poses, so for
display only) and the last few radio events.
"""

import json
import math

# Shown instead of a state while no status message has arrived (e.g. radio off).
UNKNOWN_STATE = "?"


def decode(text: str) -> dict | None:
    """Turn a received radio packet into a message dict (SPEC §8 format).

    Args:
        text: The packet as text (JSON).

    Returns:
        The message, or None if it is not valid JSON with a "type" and a "robot".
        A broken packet must not crash the supervisor.
    """
    try:
        msg = json.loads(text)
    except ValueError:
        return None
    if not isinstance(msg, dict) or "type" not in msg or "robot" not in msg:
        return None
    return msg


def message_event(msg: dict, states: dict[int, str], half_done: dict[int, bool]) -> str | None:
    """Describe a radio message for the overlay, if it is worth showing.

    The robots send a status message every second; showing all of them would push
    everything else out of the overlay. So only news is shown: a survivor report,
    a changed state, or the "half done" flag turning on. The dicts are updated in place.

    Args:
        msg: A decoded message.
        states: Last known state per robot id.
        half_done: Last known "half done" flag per robot id.

    Returns:
        A short line such as "R2: half done", or None if there is no news.
    """
    robot = int(msg["robot"])
    if msg["type"] == "survivor":
        x_m, y_m = msg["pos"]
        return f"R{robot}: survivor at ({x_m:.2f}, {y_m:.2f})"
    if msg["type"] != "status":
        return None
    events = []
    if msg.get("half_done") and not half_done.get(robot, False):
        half_done[robot] = True
        events.append("half done")
    state = str(msg.get("state", UNKNOWN_STATE))
    if state != states.get(robot, UNKNOWN_STATE):
        states[robot] = state
        events.append(state)
    return f"R{robot}: {', '.join(events)}" if events else None


def nearest_survivor(pos: tuple[float, float], survivors: list[tuple[float, float]], radius_m: float) -> int | None:
    """Find the survivor cylinder closest to a reported position.

    Args:
        pos: Reported (x, y) in metres (the robot's odometry estimate).
        survivors: True (x, y) of each cylinder in metres.
        radius_m: Largest distance that still counts as a match.

    Returns:
        The index of the closest cylinder within radius_m, or None.
    """
    best = min(range(len(survivors)), key=lambda i: math.dist(pos, survivors[i]), default=None)
    if best is None or math.dist(pos, survivors[best]) > radius_m:
        return None
    return best


def cell_of(n_rows: int, n_cols: int, cell_size_m: float, x_m: float, y_m: float) -> tuple[int, int]:
    """Return the (row, col) of the layout cell that contains a point.

    The inverse of gen_maze.cell_center_m: the maze centre is at (0, 0), x points
    east (columns) and y north (rows count downwards).

    Args:
        n_rows: Rows of the layout.
        n_cols: Columns of the layout.
        cell_size_m: Cell size in metres.
        x_m: Point x in metres.
        y_m: Point y in metres.

    Returns:
        (row, col) of the cell.
    """
    col = round(x_m / cell_size_m + (n_cols - 1) / 2)
    row = round((n_rows - 1) / 2 - y_m / cell_size_m)
    return row, col


def overlay_text(
    t_s: float,
    states: dict[int, str],
    robot_ids: list[int],
    found: int,
    n_survivors: int,
    coverage_pct: float,
    events: list[str],
) -> str:
    """Build the text of the overlay label.

    Args:
        t_s: Simulation time in seconds.
        states: Last known state per robot id (from status messages).
        robot_ids: The robots in the world.
        found: Survivors reported by radio so far.
        n_survivors: Survivors in the maze.
        coverage_pct: Share of drivable cells visited, in percent.
        events: Recent radio events, oldest first.

    Returns:
        The label text, one item per line.
    """
    lines = [f"t = {t_s:5.1f} s"]
    lines += [f"R{r}: {states.get(r, UNKNOWN_STATE)}" for r in robot_ids]
    lines.append(f"survivors reported: {found}/{n_survivors}")
    lines.append(f"coverage: {coverage_pct:.0f} %")
    lines += events
    return "\n".join(lines)
