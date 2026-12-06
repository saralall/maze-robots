"""Pure helpers of the supervisor: true-pose log rows, scenario variation and overlay text.

No Webots import, so they are tested with pytest. True positions are for logging and
display only; the robots never get them.
"""

import math
import random
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[2] / "scripts"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

CSV_COLUMNS = ("run_id", "t", "robot", "true_x", "true_y", "true_heading")
UNKNOWN_STATE = "?"  # shown while no status message has arrived (e.g. radio off)
# Short words for the scout states, so the overlay lines stay short.
STATE_WORDS = {
    "EXPLORE": "exploring",
    "AVOID_HAZARD": "hazard, turning",
    "REPORT_SURVIVOR": "survivor found",
    "WAIT_PARTNER": "waiting",
    "DONE": "done",
}


def heading_from_matrix(orientation: list[float]) -> float:
    """Heading in radians from a Webots row-major 3x3 rotation matrix (Node.getOrientation())."""
    # The robot's forward x axis in world coordinates is the first column: (m[0], m[3]).
    return math.atan2(orientation[3], orientation[0])


def next_log_time(target_s: float, t_s: float, period_s: float) -> float:
    """Advance the logging time by whole periods past t_s."""
    # Advancing from the previous target, not from t_s: with 32 ms steps every row would
    # otherwise be up to 32 ms late and add up to a row every ~0.128 s instead of 0.1 s.
    while target_s <= t_s:
        target_s += period_s
    return target_s


def make_row(
    run_id: str, t_s: float, robot: int, position_m: list[float], orientation: list[float]
) -> tuple[str, float, int, float, float, float]:
    """One log row in the order of CSV_COLUMNS."""
    return (run_id, t_s, robot, position_m[0], position_m[1], heading_from_matrix(orientation))


def survivor_positions(
    layout: "gen_maze.Layout", seed: int, lane_min_m: float, lane_max_m: float
) -> list[tuple[float, float]]:
    """SV: a new (x_m, y_m) per survivor, at a random distance from the right wall of its dead end."""
    rng = random.Random(seed)
    return [
        gen_maze.survivor_position_m(layout, row, col, rng.uniform(lane_min_m, lane_max_m))
        for row, col in gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR)
    ]


def start_offset(seed: int, robot_id: int, max_m: float, max_rad: float) -> tuple[float, float, float]:
    """SO: a random (dx_m, dy_m, dheading_rad) for one robot, each within +-max."""
    rng = random.Random(seed * 10 + robot_id)  # one stream per robot, like the scouts' noise seed
    return rng.uniform(-max_m, max_m), rng.uniform(-max_m, max_m), rng.uniform(-max_rad, max_rad)


def state_word(state: str) -> str:
    return STATE_WORDS.get(state, state)


def message_event(msg: dict, states: dict[int, str], half_done: dict[int, bool]) -> str | None:
    """Overlay line for a radio message, or None if it brings no news. Updates the dicts in place."""
    # A status arrives every second; only a survivor, a hazard, a new state or "half done" is news.
    robot = int(msg["robot"])
    if msg["type"] in ("survivor", "hazard"):
        x_m, y_m = msg["pos"]
        return f"R{robot} {msg['type']} ({x_m:.2f}, {y_m:.2f})"
    events = []
    if msg.get("half_done") and not half_done.get(robot, False):
        half_done[robot] = True
        events.append("half done")
    state = str(msg.get("state", UNKNOWN_STATE))
    if state != states.get(robot, UNKNOWN_STATE):
        states[robot] = state
        events.append(state_word(state))
    return f"R{robot} {', '.join(events)}" if events else None


def all_done(states: dict[int, str], robot_ids: list[int]) -> bool:
    return all(states.get(robot_id) == "DONE" for robot_id in robot_ids)


def nearest_survivor(pos: tuple[float, float], survivors: list[tuple[float, float]], radius_m: float) -> int | None:
    """Index of the survivor closest to a reported position, if within radius_m."""
    best = min(range(len(survivors)), key=lambda i: math.dist(pos, survivors[i]), default=None)
    if best is None or math.dist(pos, survivors[best]) > radius_m:
        return None
    return best


def overlay_lines(
    t_s: float,
    states: dict[int, str],
    routes: dict[int, str],
    found: int,
    n_survivors: int,
    coverage_pct: float,
    events: list[str],
) -> list[tuple[str, int | None]]:
    """The overlay lines, each with the robot whose trail colour it is drawn in (None: plain text)."""
    lines: list[tuple[str, int | None]] = [(f"t = {t_s:5.1f} s", None)]
    lines += [(f"R{r} {route}: {state_word(states.get(r, UNKNOWN_STATE))}", r) for r, route in routes.items()]
    lines.append((f"survivors {found}/{n_survivors}, coverage {coverage_pct:.0f} %", None))
    lines += [(event, None) for event in events]
    return lines
