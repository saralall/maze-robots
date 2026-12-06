"""CSV logs of one robot: the per-step log and the reports (survivors, hazards). No devices.

The robot logs only what it knows (its estimated pose); the true pose is in the
supervisor's log, joined on run id, robot and time by the analysis.
"""

import csv
from pathlib import Path

LOG_COLUMNS = (
    "run_id",
    "t",
    "robot",
    "state",
    "est_x",
    "est_y",
    "est_heading",
    "survivors_found",
    "distance_m",
)
# One row per survivor or hazard place the robot knows; type is "survivor" or "hazard",
# source is "own" (camera, floor sensors) or "partner" (radio).
REPORT_COLUMNS = ("run_id", "robot", "t", "type", "x", "y", "source")


class StepLogger:
    """Writes CSV rows to a new file (an existing one is overwritten)."""

    def __init__(self, path: Path, columns: tuple[str, ...] = LOG_COLUMNS) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=columns)
        self._writer.writeheader()

    def write(self, row: dict) -> None:
        self._writer.writerow(row)
        # Flush every row so the log survives when Webots kills the controller.
        self._file.flush()

    def close(self) -> None:
        self._file.close()
