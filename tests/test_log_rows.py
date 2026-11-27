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
    row = log_rows.make_row("run1", 1.5, "ROBOT_1", [0.25, -0.5, 0.0], _rotation_about_z(0.0))
    assert len(row) == len(log_rows.CSV_COLUMNS)
    assert row[:5] == ("run1", 1.5, "ROBOT_1", 0.25, -0.5)
    assert row[5] == pytest.approx(0.0)
