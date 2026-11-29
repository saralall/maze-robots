"""CSV logs of one robot: the per-step log (SPEC §8) and the survivor reports.

The robot only knows its own estimated pose. The true position columns
(true_x, true_y) are left empty here and filled from the supervisor's log,
which is the only place the true position may be read (SPEC §5). The two
files are joined on the run id, robot and time.

This module is pure Python: it uses no devices and does not import Webots.
"""

import csv
from pathlib import Path

# Column order is part of the contract (SPEC §8); analysis scripts rely on it.
LOG_COLUMNS = (
    "run_id", "setup", "layout", "seed", "t", "robot", "state",
    "est_x", "est_y", "est_heading", "true_x", "true_y",
    "survivors_found", "hazard_entries", "collisions", "distance_m",
)


# Extra file (not part of the SPEC §8 step log): one row per survivor this robot
# knows, with where the knowledge came from ("own" camera report or "partner"
# radio message). The analysis uses it for "time until all survivors are reported"
# and for the error of the survivor positions.
SURVIVOR_COLUMNS = ("run_id", "robot", "t", "x", "y", "source")


class StepLogger:
    """Writes CSV rows to a file, one call of write() per row."""

    def __init__(self, path: Path, columns: tuple[str, ...] = LOG_COLUMNS) -> None:
        """Create the CSV file (and its folder) and write the header row.

        Args:
            path: Where to write the log. An existing file is overwritten.
            columns: Column names in order (default: the SPEC §8 step log).
        """
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=columns)
        self._writer.writeheader()

    def write(self, row: dict) -> None:
        """Write one row.

        Args:
            row: Values keyed by column name. Missing columns are left empty;
                unknown keys raise ValueError, so typos are caught early.
        """
        self._writer.writerow(row)
        # Flush every row so the log survives if Webots stops the controller.
        self._file.flush()

    def close(self) -> None:
        """Close the file."""
        self._file.close()
