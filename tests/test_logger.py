"""Tests for logger.py: CSV header and rows follow the SPEC §8 columns."""

import csv
from pathlib import Path

import pytest

from logger import LOG_COLUMNS, StepLogger


def test_header_and_row(tmp_path: Path) -> None:
    """The file has the §8 header, and missing columns are left empty."""
    path = tmp_path / "results" / "run_robot1.csv"
    log = StepLogger(path)
    log.write({"run_id": "r1", "robot": 1, "state": "EXPLORE", "est_x": "0.5"})
    log.close()

    with path.open(encoding="utf-8") as f:
        rows = list(csv.reader(f))
    assert tuple(rows[0]) == LOG_COLUMNS
    row = dict(zip(rows[0], rows[1], strict=True))
    assert row["run_id"] == "r1"
    assert row["state"] == "EXPLORE"
    assert row["true_x"] == ""


def test_unknown_column_is_rejected(tmp_path: Path) -> None:
    """A misspelt column name raises an error instead of being lost."""
    log = StepLogger(tmp_path / "log.csv")
    with pytest.raises(ValueError, match="est_xx"):
        log.write({"est_xx": 1.0})
    log.close()


def test_columns_match_spec() -> None:
    """The column list is exactly the one in SPEC §8, in that order."""
    assert LOG_COLUMNS == (
        "run_id", "setup", "layout", "seed", "t", "robot", "state",
        "est_x", "est_y", "est_heading", "true_x", "true_y",
        "survivors_found", "hazard_entries", "collisions", "distance_m",
    )
