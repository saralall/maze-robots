"""Tests for controllers/supervisor_logger/log_rows.py (pure Python, no Webots needed)."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "controllers" / "supervisor_logger"))

import log_rows  # pyright: ignore[reportMissingImports]  # found via the sys.path line above


def _rotation_about_z(angle_rad: float) -> list[float]:
    """Row-major 3x3 matrix for a rotation about the z axis."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return [c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0]


@pytest.mark.parametrize("angle", [0.0, math.pi / 2, -math.pi / 2, 1.0, -2.5])
def test_heading_matches_rotation(angle: float) -> None:
    """The heading read from a rotation matrix equals the rotation angle about z."""
    assert log_rows.heading_from_matrix(_rotation_about_z(angle)) == pytest.approx(angle)


def test_heading_wraps_at_pi() -> None:
    """Headings stay in (-pi, pi], so equal directions give equal numbers."""
    # A rotation of 3*pi/2 is the same direction as -pi/2.
    assert log_rows.heading_from_matrix(_rotation_about_z(3 * math.pi / 2)) == pytest.approx(-math.pi / 2)


def test_make_row_follows_column_order() -> None:
    """A log row has one value per CSV column, in the column order."""
    row = log_rows.make_row("run1", 1.5, 1, [0.25, -0.5, 0.0], _rotation_about_z(0.0))
    assert len(row) == len(log_rows.CSV_COLUMNS)
    assert row[:5] == ("run1", 1.5, 1, 0.25, -0.5)
    assert row[5] == pytest.approx(0.0)


def _logged_times(step_s: float, period_s: float, end_s: float) -> list[float]:
    """Simulate the supervisor loop and return the times at which rows are written."""
    times: list[float] = []
    next_log_s = 0.0
    for step in range(1, round(end_s / step_s) + 1):
        t_s = step * step_s
        if t_s >= next_log_s:
            times.append(t_s)
            next_log_s = log_rows.next_log_time(next_log_s, t_s, period_s)
    return times


def test_log_period_averages_one_period_with_32_ms_steps() -> None:
    """With 32 ms steps, rows come on average every 0.1 s, not every ~0.128 s."""
    times = _logged_times(step_s=0.032, period_s=0.1, end_s=100.0)
    mean_gap_s = (times[-1] - times[0]) / (len(times) - 1)
    assert mean_gap_s == pytest.approx(0.1, abs=0.001)


def test_next_log_time_skips_missed_periods() -> None:
    """After a long gap the next target lies in the future, so no burst of catch-up rows."""
    assert log_rows.next_log_time(0.1, 0.55, 0.1) == pytest.approx(0.6)


def test_run_id_from_first_argument() -> None:
    """The batch runner's run id is taken from the first controller argument."""
    assert log_rows.run_id_from_args(["supervisor_logger.py", "maze_b-T2-03"]) == "maze_b-T2-03"


@pytest.mark.parametrize(
    "argv",
    [["supervisor_logger.py"], ["supervisor_logger.py", ""], ["supervisor_logger.py", "  "],
     ["supervisor_logger.py", "VISUALS=0"]],
)
def test_run_id_falls_back_to_dev(argv: list[str]) -> None:
    """Without a usable argument (run from the Webots window, or only overrides) the run id is "dev"."""
    assert log_rows.run_id_from_args(argv) == "dev"
