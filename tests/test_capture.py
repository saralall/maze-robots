"""Tests for the screenshot tool: scripts/capture.py and controllers/capture/views.py (no Webots needed)."""

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
# scripts/ goes first: both folders have a capture.py, and the test wants the script's.
sys.path.insert(0, str(ROOT / "controllers" / "capture"))
sys.path.insert(0, str(ROOT / "scripts"))

import capture  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above
import gen_maze  # pyright: ignore[reportMissingImports]
import views  # pyright: ignore[reportMissingImports]


def rotate(axis: tuple[float, float, float], angle_rad: float, v: tuple[float, float, float]) -> list[float]:
    """Rotate a vector about a unit axis (Rodrigues' formula)."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    dot = sum(a * b for a, b in zip(axis, v, strict=True))
    cross = (axis[1] * v[2] - axis[2] * v[1], axis[2] * v[0] - axis[0] * v[2], axis[0] * v[1] - axis[1] * v[0])
    return [v[i] * c + cross[i] * s + axis[i] * dot * (1 - c) for i in range(3)]


def test_view_rotation_looks_where_asked() -> None:
    """The camera's forward axis (local x) points along the yaw, tilted down by the pitch."""
    axis, angle_rad = gen_maze.view_rotation(math.pi / 2, 0.5)
    forward = rotate(axis, angle_rad, (1.0, 0.0, 0.0))
    assert math.isclose(forward[0], 0.0, abs_tol=1e-9)
    assert math.isclose(forward[1], math.cos(0.5))
    assert math.isclose(forward[2], -math.sin(0.5))


def test_view_rotation_without_turn() -> None:
    """No yaw and no pitch is no rotation (and no division by zero)."""
    assert gen_maze.view_rotation(0.0, 0.0) == ((0.0, 0.0, 1.0), 0.0)


def test_top_view_has_north_up() -> None:
    """Straight down, with the top of the image (camera z) pointing north (+y)."""
    position, rotation = views.top_view(3.0)
    assert position == [0.0, 0.0, 3.0]
    axis, angle_rad = tuple(rotation[:3]), rotation[3]
    assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(rotate(axis, angle_rad, (1, 0, 0)), (0, 0, -1)))
    assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(rotate(axis, angle_rad, (0, 0, 1)), (0, 1, 0)))


def test_follow_view_aims_at_the_robot() -> None:
    """The close-up camera sits south of and above the robot and looks at it."""
    position, rotation = views.follow_view((0.3, -0.6))
    assert position == [0.3, -0.6 - views.FOLLOW_BACK_M, views.FOLLOW_HEIGHT_M]
    forward = rotate(tuple(rotation[:3]), rotation[3], (1, 0, 0))
    to_robot = (0.0, views.FOLLOW_BACK_M, -views.FOLLOW_HEIGHT_M)
    norm = math.hypot(*to_robot)
    assert all(math.isclose(f, t / norm, abs_tol=1e-9) for f, t in zip(forward, to_robot))


def test_worst_overlay_is_the_end_of_a_full_run() -> None:
    """The worst case shows every survivor, full coverage and as many events as the overlay keeps."""
    lines = views.worst_overlay_lines()
    assert len(lines) == views.visuals.supervisor_config.MAX_LINES
    assert any("5/5" in text for text, _ in lines)


def test_capture_world_sets_the_supervisor_arguments() -> None:
    """The end-of-run pause is always off; the worst-case overlay also moves the supervisor's label away."""
    world = 'controller "supervisor_logger"\n  controllerArgs [\n    "maze_a-T3-99"\n  ]\n'
    robot = capture.capture_robot(Path("/out"), "1,20", 0.0, 0, True)
    text = capture.capture_world(world, robot, worst=True)
    assert f'"LABEL_Y={capture.OFF_SCREEN_Y}"' in text
    assert text.endswith(robot)
    assert '"/out" "1,20" "0.0" "0" "1"' in robot
    assert '"PAUSE_WHEN_DONE=0"' in text
    normal = capture.capture_world(world, robot, worst=False)
    assert "LABEL_Y" not in normal
    assert '"PAUSE_WHEN_DONE=0"' in normal


def test_webots_runs_on_a_virtual_screen_unless_asked() -> None:
    """By default Webots runs under xvfb-run with the requested screen size."""
    command = capture.webots_command(Path("w.wbt"), "1920x1080", window=False)
    assert command[:4] == ["xvfb-run", "-a", "-s", "-screen 0 1920x1080x24"]
    assert command[-1] == "w.wbt"
    assert capture.webots_command(Path("w.wbt"), "1920x1080", window=True)[0] != "xvfb-run"
