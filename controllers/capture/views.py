"""Pure helpers of the capture controller: camera poses and the worst-case overlay.

Kept free of any Webots import so that they can be tested with pytest.
Devices used: none.

The capture controller (capture.py) only takes screenshots for checking the demo
visuals and for the report. Nothing here is seen by the robots.
"""

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.append(str(ROOT / "scripts"))
sys.path.append(str(ROOT / "controllers" / "supervisor_logger"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above
import overlay  # pyright: ignore[reportMissingImports]
import visuals  # noqa: F401  # pyright: ignore[reportMissingImports]  # capture.py draws the overlay with it

# Close-up of one robot (to see the green body LED at a survivor report): the
# camera stays this far south of the robot and this high above the floor, looking
# north, so the view does not spin when the robot turns.
FOLLOW_BACK_M = 0.45
FOLLOW_HEIGHT_M = 0.40


def top_view(height_m: float) -> tuple[list[float], list[float]]:
    """Return the pose of a camera straight above the maze centre, north up.

    Args:
        height_m: Camera height above the floor in metres.

    Returns:
        ([x, y, z] position, [axis x, y, z, angle] rotation) for a Webots Viewpoint.
    """
    # Facing north (yaw pi/2) and looking straight down puts north at the top of the image.
    axis, angle_rad = gen_maze.view_rotation(math.pi / 2, math.pi / 2)
    return [0.0, 0.0, height_m], [*axis, angle_rad]


def follow_view(robot_xy_m: tuple[float, float]) -> tuple[list[float], list[float]]:
    """Return the pose of a camera that looks at a robot from the south and above.

    Args:
        robot_xy_m: The robot's true (x, y) in metres (display only).

    Returns:
        ([x, y, z] position, [axis x, y, z, angle] rotation) for a Webots Viewpoint.
    """
    x_m, y_m = robot_xy_m
    pitch_rad = math.atan2(FOLLOW_HEIGHT_M, FOLLOW_BACK_M)  # aims at the robot on the floor
    axis, angle_rad = gen_maze.view_rotation(math.pi / 2, pitch_rad)
    return [x_m, y_m - FOLLOW_BACK_M, FOLLOW_HEIGHT_M], [*axis, angle_rad]


def worst_overlay_lines() -> list[tuple[str, int | None]]:
    """Return the longest overlay a real run shows (end of a maze_c run).

    The overlay grows during a run, so checking its size and position at t = 1 s
    with these lines saves running the whole mission. Built with the supervisor's
    own overlay module, so a change of the overlay shows up here too.

    Returns:
        (text, robot id or None) per line, as overlay.overlay_lines() gives them.
    """
    events = ["128.3 s R2 survivor (-0.45, -0.75)", "129.2 s R2 half done, done"]
    states = {1: "WAIT_PARTNER", 2: "AVOID_HAZARD"}  # the longest state words
    return overlay.overlay_lines(129.2, states, {1: "A->B", 2: "B->A"}, 5, 5, 100.0, events)
