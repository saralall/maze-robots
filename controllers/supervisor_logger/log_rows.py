"""Pure helpers for the supervisor logger: turn true poses into CSV rows.

Kept free of any Webots import so that it can be tested with pytest.
Devices used: none (the Supervisor reads positions in supervisor_logger.py).

The column names are a subset of the SPEC section 8 log columns, so the analysis
can join these rows with the robots' own logs on (run_id, t, robot).
True positions are for logging only; robots must never navigate with them.
"""

import math

# Subset of the SPEC section 8 per-step columns that only a Supervisor can know.
CSV_COLUMNS = ("run_id", "t", "robot", "true_x", "true_y", "true_heading")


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


def make_row(
    run_id: str,
    t_s: float,
    robot: str,
    position_m: list[float],
    orientation: list[float],
) -> tuple[str, float, str, float, float, float]:
    """Build one log row for one robot at one time.

    Args:
        run_id: Identifier of this simulation run.
        t_s: Simulation time in seconds.
        robot: Robot name, e.g. "ROBOT_1".
        position_m: World position (x, y, z) in metres from ``Node.getPosition()``.
        orientation: The 9 rotation-matrix elements from ``Node.getOrientation()``.

    Returns:
        A tuple in the order of CSV_COLUMNS.
    """
    return (run_id, t_s, robot, position_m[0], position_m[1], heading_from_matrix(orientation))
