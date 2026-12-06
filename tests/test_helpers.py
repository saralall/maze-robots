"""Tests for controllers/supervisor_logger/helpers.py."""

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "controllers" / "supervisor_logger"))

import helpers  # pyright: ignore[reportMissingImports]  # found via the sys.path line above


def _rotation_about_z(angle_rad: float) -> list[float]:
    """Row-major 3x3 matrix for a rotation about the z axis."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return [c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0]


@pytest.mark.parametrize("angle", [0.0, math.pi / 2, -math.pi / 2, 1.0, -2.5])
def test_heading_matches_rotation(angle: float) -> None:
    """The heading read from a rotation matrix equals the rotation angle about z."""
    assert helpers.heading_from_matrix(_rotation_about_z(angle)) == pytest.approx(angle)


def test_heading_wraps_at_pi() -> None:
    """Headings stay in (-pi, pi], so equal directions give equal numbers."""
    # A rotation of 3*pi/2 is the same direction as -pi/2.
    assert helpers.heading_from_matrix(_rotation_about_z(3 * math.pi / 2)) == pytest.approx(-math.pi / 2)


def test_make_row_follows_column_order() -> None:
    """A log row has one value per CSV column, in the column order."""
    row = helpers.make_row("run1", 1.5, 1, [0.25, -0.5, 0.0], _rotation_about_z(0.0))
    assert len(row) == len(helpers.CSV_COLUMNS)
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
            next_log_s = helpers.next_log_time(next_log_s, t_s, period_s)
    return times


def test_log_period_averages_one_period_with_32_ms_steps() -> None:
    """With 32 ms steps, rows come on average every 0.1 s, not every ~0.128 s."""
    times = _logged_times(step_s=0.032, period_s=0.1, end_s=100.0)
    mean_gap_s = (times[-1] - times[0]) / (len(times) - 1)
    assert mean_gap_s == pytest.approx(0.1, abs=0.001)


def test_next_log_time_skips_missed_periods() -> None:
    """After a long gap the next target lies in the future, so no burst of catch-up rows."""
    assert helpers.next_log_time(0.1, 0.55, 0.1) == pytest.approx(0.6)


def _maze_a():
    """The final maze_a layout."""
    return helpers.gen_maze.parse_layout((ROOT / "worlds" / "layouts" / "maze_a.txt").read_text(encoding="utf-8"))


def test_default_lane_gives_the_generated_positions() -> None:
    """With the range fixed at gen_maze's lane offset, nothing moves."""
    layout = _maze_a()
    lane = helpers.gen_maze.SURVIVOR_LANE_OFFSET_M
    cells = helpers.gen_maze.cells_with(layout, helpers.gen_maze.SURVIVOR_CHAR)
    expected = [helpers.gen_maze.survivor_position_m(layout, *c) for c in cells]
    assert helpers.survivor_positions(layout, 3, lane, lane) == expected


def test_moved_survivors_stay_in_their_cell_and_repeat_with_the_seed() -> None:
    """Moved survivors stay within their dead-end cell; the same seed gives the same positions."""
    layout = _maze_a()
    cells = helpers.gen_maze.cells_with(layout, helpers.gen_maze.SURVIVOR_CHAR)
    moved = helpers.survivor_positions(layout, 4, 0.045, 0.15)
    assert moved == helpers.survivor_positions(layout, 4, 0.045, 0.15)
    assert moved != helpers.survivor_positions(layout, 5, 0.045, 0.15)
    for (x_m, y_m), cell in zip(moved, cells, strict=True):
        cx, cy = helpers.gen_maze.cell_center_m(layout, *cell)
        assert abs(x_m - cx) <= 0.15 and abs(y_m - cy) <= 0.15


def test_start_offset_within_limits_and_per_robot() -> None:
    """Offsets stay within the limits, differ between the robots and repeat with the seed."""
    one = helpers.start_offset(2, 1, 0.03, 0.1)
    assert one == helpers.start_offset(2, 1, 0.03, 0.1)
    assert one != helpers.start_offset(2, 2, 0.03, 0.1)
    assert abs(one[0]) <= 0.03 and abs(one[1]) <= 0.03 and abs(one[2]) <= 0.1
    assert helpers.start_offset(2, 1, 0.0, 0.0) == (0.0, 0.0, 0.0)
    assert math.isfinite(sum(one))


def test_status_events_only_on_news() -> None:
    """A repeated status is no news; a new state and the half-done flag are shown once."""
    states: dict[int, str] = {}
    half: dict[int, bool] = {}
    msg = {"type": "status", "robot": 2, "state": "EXPLORE", "half_done": False}
    assert helpers.message_event(msg, states, half) == "R2 exploring"
    assert helpers.message_event(msg, states, half) is None
    msg = {"type": "status", "robot": 2, "state": "WAIT_PARTNER", "half_done": True}
    assert helpers.message_event(msg, states, half) == "R2 half done, waiting"
    assert helpers.message_event(msg, states, half) is None


def test_survivor_event() -> None:
    """A survivor report is always shown, with its position."""
    msg = {"type": "survivor", "robot": 1, "pos": [0.52, -1.1]}
    assert helpers.message_event(msg, {}, {}) == "R1 survivor (0.52, -1.10)"


def test_hazard_event() -> None:
    """A hazard report is shown like a survivor report."""
    msg = {"type": "hazard", "robot": 2, "pos": [-0.3, 0.6]}
    assert helpers.message_event(msg, {}, {}) == "R2 hazard (-0.30, 0.60)"


def test_nearest_survivor() -> None:
    """The closest cylinder within the radius matches; too far or no cylinders gives None."""
    survivors = [(0.0, 0.0), (1.0, 0.0)]
    assert helpers.nearest_survivor((0.9, 0.05), survivors, 0.3) == 1
    assert helpers.nearest_survivor((0.5, 0.5), survivors, 0.3) is None
    assert helpers.nearest_survivor((0.0, 0.0), [], 0.3) is None


def test_overlay_lines() -> None:
    """Time, each robot's route and state (unknown as ?) in its colour, survivors, coverage, events."""
    lines = helpers.overlay_lines(12.34, {1: "EXPLORE"}, {1: "A->B", 2: "B->A"}, 1, 4, 37.6, ["  3.0 s R1 exploring"])
    assert lines == [
        ("t =  12.3 s", None),
        ("R1 A->B: exploring", 1),
        ("R2 B->A: ?", 2),
        ("survivors 1/4, coverage 38 %", None),
        ("  3.0 s R1 exploring", None),
    ]


def test_every_state_has_a_short_word() -> None:
    """Every scout state has an overlay word; an unknown state is shown as it is."""
    from states import State  # pyright: ignore[reportMissingImports]  # controllers/scout is on the pytest path

    assert set(helpers.STATE_WORDS) == {state.value for state in State}
    assert helpers.state_word("NEW_STATE") == "NEW_STATE"


def test_all_done_needs_every_robot() -> None:
    assert not helpers.all_done({}, [1, 2])
    assert not helpers.all_done({1: "DONE", 2: "WAIT_PARTNER"}, [1, 2])
    assert helpers.all_done({1: "DONE", 2: "DONE"}, [1, 2])
    assert helpers.all_done({1: "DONE"}, [1])
