"""Tests for analysis/motion_runs.py and scripts/run_motion_tests.py (pure Python, no Webots).

The go/no-go decision between the two corridor widths rests on the pass/fail verdicts
and numbers of these two files, so they are checked on small synthetic runs.
"""

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "analysis"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above
import motion_runs  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above
import run_motion_tests  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above

BODY_R = motion_runs.BODY_RADIUS_M


def corridor(cell_size_m: float) -> "gen_maze.Layout":
    """The dev corridor layout at a given width."""
    text = (ROOT / "worlds" / "layouts" / "dev" / "corridor_30.txt").read_text(encoding="utf-8")
    return gen_maze.parse_layout(text, cell_size_m)


def test_clearance_is_the_gap_between_body_and_nearest_wall() -> None:
    """In the middle of a 30 cm corridor the body is 15 cm - 3.7 cm from each wall; closer means less."""
    layout = corridor(0.30)
    assert motion_runs.clearance_m(layout, 0.0, 0.0) == pytest.approx(0.15 - BODY_R)
    assert motion_runs.clearance_m(layout, 0.0, -0.10) == pytest.approx(0.05 - BODY_R)
    assert motion_runs.clearance_m(layout, 0.0, -0.12) < 0.02  # 3.7 cm from a wall face: the body touches it


def test_clearance_sees_the_wall_ahead_and_the_corner() -> None:
    """Clearance is the distance to the nearest wall in any direction, also diagonally past a corner."""
    layout = corridor(0.30)
    last_free_x = gen_maze.cell_center_m(layout, 1, 7)[0]
    end_face = last_free_x + 0.15
    assert motion_runs.clearance_m(layout, end_face - 0.05, 0.0) == pytest.approx(0.05 - BODY_R)


def test_waypoints_must_be_reached_in_order() -> None:
    """Passing the second waypoint first does not count; the first and then the second does."""
    layout = corridor(0.30)
    a = gen_maze.cell_center_m(layout, 1, 2)
    b = gen_maze.cell_center_m(layout, 1, 5)
    wrong_order = [(0.0, *b, 0.0), (1.0, *a, 0.0)]
    right_order = [(0.0, *a, 0.0), (1.0, *b, 0.0)]
    assert motion_runs.reach_waypoints(layout, wrong_order, ((1, 2), (1, 5))) == (1, None)
    assert motion_runs.reach_waypoints(layout, right_order, ((1, 2), (1, 5))) == (2, 1.0)


def test_hazard_entry_means_the_centre_is_on_the_tile() -> None:
    """Standing next to the tile is fine; the centre on the tile is an entry."""
    layout = gen_maze.parse_layout((ROOT / "worlds" / "layouts" / "dev" / "deadend.txt").read_text(encoding="utf-8"), 0.30)
    hx, hy = gen_maze.cell_center_m(layout, 4, 5)
    assert not motion_runs.entered_hazard(layout, [(0.0, hx, hy + 0.20, 0.0)], (4, 5))
    assert motion_runs.entered_hazard(layout, [(0.0, hx, hy + 0.10, 0.0)], (4, 5))


def test_aligned_headings_are_multiples_of_ninety_degrees() -> None:
    """Driving along a corridor means a heading within 6 degrees of east, north, west or south."""
    assert motion_runs.is_aligned(math.radians(4)) and motion_runs.is_aligned(math.radians(-87))
    assert motion_runs.is_aligned(math.pi - 0.05)
    assert not motion_runs.is_aligned(math.radians(30))


def test_stuck_robot_is_reported_with_its_position() -> None:
    """A robot that did not move over the last 15 s is stuck; one that kept moving is not."""
    still = [(t / 10, 1.0, 2.0, 0.0) for t in range(300)]
    moving = [(t / 10, t / 100, 2.0, 0.0) for t in range(300)]
    assert "stuck at (1.00, 2.00)" in (motion_runs.stuck_report(still) or "")
    assert motion_runs.stuck_report(moving) is None
    assert motion_runs.stuck_report(still[:50]) is None  # too short to say


def drive_straight(layout: "gen_maze.Layout", col_from: int, col_to: int, y_offset: float = 0.0) -> list[motion_runs.Pose]:
    """Poses of a robot driving east along the corridor, 10 samples per second at 6 cm/s."""
    x0, y0 = gen_maze.cell_center_m(layout, 1, col_from)
    x1, _ = gen_maze.cell_center_m(layout, 1, col_to)
    n = int((x1 - x0) / 0.006)
    return [(i / 10, x0 + 0.006 * i, y0 + y_offset, 0.0) for i in range(n + 1)]


def test_judge_passes_a_clean_run_to_the_end() -> None:
    """Driving the whole corridor 2.4 cm from the right wall: pass, no touching, gap about 2.4 cm."""
    layout = corridor(0.30)
    poses = drive_straight(layout, 1, 7, y_offset=-(0.15 - BODY_R - 0.024))
    result = motion_runs.judge("dev_corridor_30", poses)
    assert result.passed and result.reason == "ok"
    assert result.touching_pct == 0 and result.gap_mean_cm == pytest.approx(2.4, abs=0.3)
    assert result.finish_s is not None


def test_judge_fails_a_run_that_touches_a_wall() -> None:
    """The same run 1 mm from the wall reaches the end but fails for touching."""
    layout = corridor(0.30)
    poses = drive_straight(layout, 1, 7, y_offset=-(0.15 - BODY_R - 0.001))
    result = motion_runs.judge("dev_corridor_30", poses)
    assert not result.passed and "touched a wall" in result.reason


def test_judge_fails_a_run_that_stops_halfway() -> None:
    """A robot that stops in the middle of the corridor fails, and the reason says where."""
    layout = corridor(0.30)
    poses = drive_straight(layout, 1, 4) + [(30 + i / 10, *gen_maze.cell_center_m(layout, 1, 4), 0.0) for i in range(300)]
    result = motion_runs.judge("dev_corridor_30", poses)
    assert not result.passed and "stuck at" in result.reason


def test_judge_passing_world_needs_a_swap_without_contact() -> None:
    """Two robots swap sides 18.6 cm apart: pass. At 5 cm apart their bodies overlap: fail."""
    spec = motion_runs.WORLD_SPECS["dev_passing_30"]
    layout = gen_maze.parse_layout((ROOT / "worlds" / "layouts" / "dev" / "passing_30.txt").read_text(encoding="utf-8"), spec.cell_size_m)
    x_start = gen_maze.cell_center_m(layout, 1, 1)[0]
    x_end = gen_maze.cell_center_m(layout, 1, 9)[0]
    xs = [x_start + (x_end - x_start) * i / 100 for i in range(101)]

    def swap(distance: float) -> motion_runs.RunResult:
        half = distance / 2
        first = [(i / 10, x, -half, 0.0) for i, x in enumerate(xs)]
        second = [(i / 10, x_end + x_start - x, half, math.pi) for i, x in enumerate(xs)]
        return motion_runs.judge("dev_passing_30", first, second)

    assert swap(0.186).passed
    assert "touched each other" in swap(0.05).reason


def test_world_specs_name_cells_that_exist_in_the_layouts() -> None:
    """Every waypoint and hazard in WORLD_SPECS is a floor cell of its layout (a typo would make a run unpassable)."""
    for name, spec in motion_runs.WORLD_SPECS.items():
        layout = gen_maze.parse_layout((ROOT / "worlds" / "layouts" / "dev" / f"{spec.layout}.txt").read_text(encoding="utf-8"), spec.cell_size_m)
        for row, col in spec.waypoints:
            assert layout.rows[row][col] != gen_maze.WALL_CHAR, f"{name}: waypoint {(row, col)} is a wall"
        if spec.hazard:
            assert layout.rows[spec.hazard[0]][spec.hazard[1]] == gen_maze.HAZARD_CHAR


def test_harness_patches_the_world_for_the_test_controller(tmp_path: Path) -> None:
    """The temporary world gets the controller, the robot id plus overrides, and a random seed; worlds/ is untouched."""
    (tmp_path / "worlds").mkdir()
    before = (ROOT / "worlds" / "dev_passing_30.wbt").read_text(encoding="utf-8")
    path = run_motion_tests.build_world("dev_passing_30", "motion_test_30", ["MODE=p"], 7, "run_x", tmp_path)
    text = path.read_text(encoding="utf-8")
    assert text.count('controller "motion_test_30"') == 2  # both robots
    assert '    "1"\n    "MODE=p"\n' in text and '    "2"\n    "MODE=p"\n' in text
    assert "randomSeed 7" in text and 'controller "supervisor_logger"' in text
    assert (ROOT / "worlds" / "dev_passing_30.wbt").read_text(encoding="utf-8") == before


def test_last_logged_time_reads_the_last_row_of_a_growing_log(tmp_path: Path) -> None:
    """The harness stops a run when the log reaches the planned simulated time; a missing or empty log is 0."""
    log = tmp_path / "true_x.csv"
    assert run_motion_tests.last_logged_time(log) == 0.0
    log.write_text("run_id,t,robot,true_x,true_y,true_heading\n", encoding="utf-8")
    assert run_motion_tests.last_logged_time(log) == 0.0
    rows = "".join(f"r,{t / 10:.3f},1,0,0,0\nr,{t / 10:.3f},2,0,0,0\n" for t in range(3000))
    log.write_text("run_id,t,robot,true_x,true_y,true_heading\n" + rows, encoding="utf-8")
    assert run_motion_tests.last_logged_time(log) == pytest.approx(299.9)
