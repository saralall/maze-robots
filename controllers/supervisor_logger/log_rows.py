"""Pure helpers for the supervisor logger: turn true poses into CSV rows.

Kept free of any Webots import so that it can be tested with pytest.
Devices used: none (the Supervisor reads positions in supervisor_logger.py).

The supervisor writes its own file, separate from the robots' logs. Its columns
are the SPEC section 8 key columns (run_id, t, robot), the true position
(true_x, true_y) and one extra column that section 8 does not list:
true_heading. The analysis joins these rows with the robots' own logs on
(run_id, robot) and the nearest t.
True positions are for logging only; robots must never navigate with them.
"""

import math

# The values only a Supervisor can know; true_heading is an extra column for
# measuring the robots' heading error (SPEC section 11, T5).
CSV_COLUMNS = ("run_id", "t", "robot", "true_x", "true_y", "true_heading")

# Run id used when no id is passed, e.g. a run started from the Webots window
# (SPEC section 8, "Run id").
DEFAULT_RUN_ID = "dev"


def run_id_from_args(argv: list[str]) -> str:
    """Get the shared run id from the controller's command-line arguments.

    The batch runner passes the same run id (e.g. "maze_b-T2-03") to the
    supervisor and to both scouts as the first controller argument, so their
    logs can be joined on run_id. Without an argument the id is "dev".

    Args:
        argv: The controller's sys.argv (program name first).

    Returns:
        The run id: the first argument if it is not empty and not a NAME=VALUE
        override, otherwise "dev".
    """
    # A NAME=VALUE argument is a config override, not a run id (a world opened in
    # the window may pass only overrides, e.g. VISUALS=0).
    if len(argv) > 1 and argv[1].strip() and "=" not in argv[1]:
        return argv[1].strip()
    return DEFAULT_RUN_ID


def heading_from_matrix(orientation: list[float]) -> float:
    """Get the heading (rotation about the vertical z axis) from a Webots rotation matrix.

    Webots returns ``Node.getOrientation()`` as 9 numbers, a 3x3 matrix in row-major
    order. The robot's forward x axis, expressed in world coordinates, is the first
    column: (m[0], m[3]). Its angle from the world x axis (east) is the heading.

    Args:
        orientation: The 9 matrix elements, row by row.

    Returns:
        Heading in radians in (-pi, pi]; 0 is east (+x), pi/2 is north (+y).
    """
    return math.atan2(orientation[3], orientation[0])


def next_log_time(target_s: float, t_s: float, period_s: float) -> float:
    """Move the next logging time forward by whole periods, past the current time.

    The target is advanced from the previous target, not from the current time.
    With 32 ms steps the first step at or after a 0.1 s target is up to 32 ms
    late; restarting the period from that late step (t + 0.1 s) would add the
    delay every time and give a row only every ~0.128 s. Advancing the target
    keeps the average spacing at exactly one period.

    Args:
        target_s: The logging time that has just been reached, in seconds.
        t_s: Current simulation time in seconds.
        period_s: Logging period in seconds.

    Returns:
        The next logging time in seconds, always later than t_s.
    """
    # A loop rather than one step, so a long pause (e.g. a slow step) never
    # makes the logger write several rows at once to catch up.
    while target_s <= t_s:
        target_s += period_s
    return target_s


def make_row(
    run_id: str,
    t_s: float,
    robot: int,
    position_m: list[float],
    orientation: list[float],
) -> tuple[str, float, int, float, float, float]:
    """Build one log row for one robot at one time.

    Args:
        run_id: Identifier of this simulation run.
        t_s: Simulation time in seconds.
        robot: Robot id, 1 or 2, the same number the scout controllers log.
        position_m: World position (x, y, z) in metres from ``Node.getPosition()``.
        orientation: The 9 rotation-matrix elements from ``Node.getOrientation()``.

    Returns:
        A tuple in the order of CSV_COLUMNS.
    """
    return (run_id, t_s, robot, position_m[0], position_m[1], heading_from_matrix(orientation))
