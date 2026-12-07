import math
import random

# found via supervisor_logger.py's sys.path lines
import gen_maze

# columns of the true-pose log
CSV_COLUMNS = ("run_id", "t", "robot", "true_x", "true_y", "true_heading")
# shown while no status message has arrived (e.g. radio off)
UNKNOWN_STATE = "?"
# short words for the scout states, so the overlay lines stay short
STATE_WORDS = {
    "EXPLORE": "exploring",
    "AVOID_HAZARD": "hazard, turning",
    "REPORT_SURVIVOR": "survivor found",
    "WAIT_PARTNER": "waiting",
    "DONE": "done",
}


def heading_from_matrix(orientation):
    """
    Heading in radians from a Webots row-major 3x3 rotation matrix (Node.getOrientation()).
    The robot's forward x axis in world coordinates is the first column: (m[0], m[3]).
    """
    return math.atan2(orientation[3], orientation[0])


def next_log_time(target_s, t_s, period_s):
    """
    Advance the logging time by whole periods past t_s.
    It counts on from the previous target, not from t_s, so small delays of each step do
    not add up and the rows stay 0.1 s apart.
    """
    while target_s <= t_s:
        target_s += period_s
    return target_s


def make_row(run_id, t_s, robot, position_m, orientation):
    """One log row in the order of CSV_COLUMNS"""
    return (run_id, t_s, robot, position_m[0], position_m[1], heading_from_matrix(orientation))


def survivor_positions(layout, seed, lane_min_m, lane_max_m):
    """SV: a new (x_m, y_m) per survivor, at a random distance from the right wall of its dead end"""
    rng = random.Random(seed)
    return [
        gen_maze.survivor_position_m(layout, row, col, rng.uniform(lane_min_m, lane_max_m))
        for row, col in gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR)
    ]


def start_offset(seed, robot_id, max_m, max_rad):
    """
    A random start offset (dx_m, dy_m, dheading_rad) for one robot, each within +-max.
    Each robot has its own random stream, seeded like the scouts' noise.
    """
    rng = random.Random(seed * 10 + robot_id)
    return rng.uniform(-max_m, max_m), rng.uniform(-max_m, max_m), rng.uniform(-max_rad, max_rad)


def state_word(state):
    return STATE_WORDS.get(state, state)


def message_event(msg, states, half_done):
    """
    Overlay line for a radio message, or None if it brings no news, updates the dicts in place.
    A status arrives every second, only a survivor, a hazard, a new state or "half done" is news.
    """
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


def all_done(states, robot_ids):
    return all(states.get(robot_id) == "DONE" for robot_id in robot_ids)


def nearest_survivor(pos, survivors, radius_m):
    """Index of the survivor closest to a reported position, if within radius_m"""
    best = None
    best_dist_m = 0.0
    for i, survivor in enumerate(survivors):
        dist_m = math.dist(pos, survivor)
        if dist_m <= radius_m and (best is None or dist_m < best_dist_m):
            best = i
            best_dist_m = dist_m
    return best


def overlay_lines(
    t_s,
    states,
    routes,
    found,
    n_survivors,
    coverage_pct,
    events,
):
    """The overlay lines, each with the robot whose trail colour it is drawn in (None: plain text)"""
    lines = [(f"t = {t_s:5.1f} s", None)]
    lines += [(f"R{r} {route}: {state_word(states.get(r, UNKNOWN_STATE))}", r) for r, route in routes.items()]
    lines.append((f"survivors {found}/{n_survivors}, coverage {coverage_pct:.0f} %", None))
    lines += [(event, None) for event in events]
    return lines
