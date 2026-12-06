"""Pure helpers of the capture controller: camera poses and the worst-case overlay."""

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.append(str(ROOT / "scripts"))
sys.path.append(str(ROOT / "controllers" / "supervisor_logger"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above
import helpers  # pyright: ignore[reportMissingImports]
import visuals  # noqa: F401  # pyright: ignore[reportMissingImports]  # capture.py draws the overlay with it

# The close-up camera stays south of the robot looking north, so the view doesn't spin when the robot turns.
FOLLOW_BACK_M = 0.45
FOLLOW_HEIGHT_M = 0.40


def top_view(height_m: float) -> tuple[list[float], list[float]]:
    """(position, rotation) of a camera straight above the maze centre, north up."""
    axis, angle_rad = gen_maze.view_rotation(math.pi / 2, math.pi / 2)
    return [0.0, 0.0, height_m], [*axis, angle_rad]


def follow_view(robot_xy_m: tuple[float, float]) -> tuple[list[float], list[float]]:
    """(position, rotation) of a camera south of and above the robot, aimed at it."""
    x_m, y_m = robot_xy_m
    pitch_rad = math.atan2(FOLLOW_HEIGHT_M, FOLLOW_BACK_M)
    axis, angle_rad = gen_maze.view_rotation(math.pi / 2, pitch_rad)
    return [x_m, y_m - FOLLOW_BACK_M, FOLLOW_HEIGHT_M], [*axis, angle_rad]


def worst_overlay_lines() -> list[tuple[str, int | None]]:
    """The longest overlay a real run shows (end of a maze_c run), to check its size at t = 1 s."""
    events = ["128.3 s R2 survivor (-0.45, -0.75)", "129.2 s R2 half done, done"]
    states = {1: "WAIT_PARTNER", 2: "AVOID_HAZARD"}  # the longest state words
    return helpers.overlay_lines(129.2, states, {1: "A->B", 2: "B->A"}, 5, 5, 100.0, events)
