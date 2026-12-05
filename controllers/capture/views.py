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
import supervisor_config  # pyright: ignore[reportMissingImports]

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


def worst_overlay_text() -> str:
    """Return the longest overlay text a real run shows (end of a maze_c run).

    The overlay grows during a run, so checking its size and position at t = 1 s
    with this text saves running the whole mission. Built with the supervisor's
    own overlay module, so a change of the overlay shows up here too.

    Returns:
        The label text.
    """
    events = [
        "126.8 s R1: half done, WAIT_PARTNER",
        "128.3 s R2: survivor at (-0.45, -0.75)",
        "129.2 s R2: half done, DONE",
    ]
    return overlay.overlay_text(129.2, {1: "WAIT_PARTNER", 2: "DONE"}, [1, 2], 5, 5, 100.0, events)


def worst_overlay_label() -> tuple:
    """Return the Supervisor.setLabel() arguments that draw the worst-case overlay.

    Uses the supervisor's own label settings, so the check shows the real size and place.

    Returns:
        (id, text, x, y, size, colour, transparency, font).
    """
    s = supervisor_config
    return (s.LABEL_ID, worst_overlay_text(), s.LABEL_X, s.LABEL_Y, s.LABEL_SIZE, s.LABEL_COLOR, 0, s.LABEL_FONT)
