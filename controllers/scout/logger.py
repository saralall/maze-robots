import csv

# columns of the step log: what the robot believes at each logged step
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
# one row per known place, type survivor or hazard, source own or partner
REPORT_COLUMNS = ("run_id", "robot", "t", "type", "x", "y", "source")


class StepLogger:
    """
    Writes CSV rows to a new file (an existing one is overwritten).

    The robot logs only what it knows (its estimated pose), the true pose is in the
    supervisor's log. Every row is flushed, so the log survives when Webots kills the controller.
    """

    def __init__(self, path, columns=LOG_COLUMNS):
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=columns)
        self._writer.writeheader()

    def write(self, row):
        self._writer.writerow(row)
        self._file.flush()

    def close(self):
        self._file.close()
