"""Tests for analysis/experiments.py (pure Python, no Webots needed)."""

import io
import math
import sys
from pathlib import Path

import pandas as pd
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "analysis"))

import experiments  # pyright: ignore[reportMissingImports]  # found via the sys.path line above


def test_count_episodes_counts_runs() -> None:
    """Several touching samples in a row are one collision."""
    assert experiments.count_episodes([False, True, True, False, True]) == 2
    assert experiments.count_episodes([]) == 0


def test_path_length() -> None:
    """Path length adds the straight pieces between samples."""
    poses = [(0.0, 0.0, 0.0, 0.0), (1.0, 0.3, 0.0, 0.0), (2.0, 0.3, 0.4, 0.0)]
    assert experiments.path_length_m(poses) == pytest.approx(0.7)


def test_pose_errors_interpolate_true_pose() -> None:
    """The true position at the estimate's time is interpolated between true samples."""
    true = [(0.0, 0.0, 0.0, 0.0), (0.1, 1.0, 0.0, 0.0), (0.2, 2.0, 0.0, 0.0)]
    scout = pd.DataFrame({"t": [0.16, 0.5], "est_x": [1.6, 2.0], "est_y": [0.1, 0.0]})
    errors = experiments.pose_errors(scout, true)
    assert errors[0] == (0.16, pytest.approx(0.1))
    assert errors[1] == (0.5, pytest.approx(0.0))  # after the last sample: the last true pose


def test_match_survivors_first_time_and_error() -> None:
    """Reports near a true survivor match it; the first time counts; far reports are ignored."""
    true = [(0.0, 0.0), (1.0, 1.0)]
    reports = [(20.0, 0.05, 0.0), (10.0, 0.0, 0.02), (30.0, 5.0, 5.0)]
    first, errors = experiments.match_survivors(reports, true)
    assert first == {0: 10.0}
    assert errors == [pytest.approx(0.05), pytest.approx(0.02)]


def test_done_time() -> None:
    """The mission time of a robot is its first DONE row."""
    scout = pd.DataFrame({"t": [1.0, 2.5, 3.0], "state": ["EXPLORE", "DONE", "DONE"]})
    assert experiments.done_time(scout) == 2.5
    assert experiments.done_time(scout.head(1)) is None


def test_wait_time() -> None:
    """The wait is the time between the first and the last WAIT_PARTNER row."""
    scout = pd.DataFrame({"t": [80.0, 86.0, 94.0, 94.1], "state": ["EXPLORE", "WAIT_PARTNER", "WAIT_PARTNER", "DONE"]})
    assert experiments.wait_time(scout) == 8.0
    assert experiments.wait_time(scout.head(1)) is None


def as_read(rows: list[dict[str, str]]) -> pd.DataFrame:
    """The rows as pandas reads them back from summary.csv (numbers, booleans, NaN for blanks)."""
    text = ",".join(rows[0]) + "\n" + "\n".join(",".join(r[k] for k in rows[0]) for r in rows)
    return pd.read_csv(io.StringIO(text))


def test_aggregate_means_and_success_rate() -> None:
    """Means skip blank cells and the success rate counts "True" rows."""
    base = {
        "layout": "maze_a",
        "setup": "T1",
        "kind": "verification",
        "collisions": "0",
        "hazard_entries": "0",
        "hazards_reported": "2",
        "n_hazards": "2",
        "time_all_survivors_s": "",
        "time_full_coverage_s": "",
        "distance_total_m": "1",
        "mean_pose_error_m": "0.1",
        "final_pose_error_m": "0.1",
        "survivor_pos_error_m": "",
        "min_clearance_cm": "2",
        "gap_mean_cm": "2.4",
        "gap_std_cm": "0.2",
        "wait_partner_s": "",
        "robot2_delay_s": "0.0",
    }
    rows = [{**base, "success": "True", "time_s": "100"}, {**base, "success": "False", "time_s": ""}]
    (row,) = experiments.aggregate(as_read(rows)).to_dict("records")
    assert row["success_rate"] == 0.5
    assert row["time_s_mean"] == 100.0
    assert row["time_s_std"] == ""


def test_aggregate_keeps_each_start_delay_apart() -> None:
    """T7 runs with different start delays are separate groups, not one mean with a big std."""
    base = {
        "layout": "maze_a",
        "setup": "T7",
        "kind": "verification",
        "collisions": "0",
        "hazard_entries": "0",
        "hazards_reported": "2",
        "n_hazards": "2",
        "success": "True",
        "time_all_survivors_s": "",
        "time_full_coverage_s": "",
        "distance_total_m": "1",
        "mean_pose_error_m": "0.1",
        "final_pose_error_m": "0.1",
        "survivor_pos_error_m": "",
        "min_clearance_cm": "2",
        "gap_mean_cm": "2.4",
        "gap_std_cm": "0.2",
        "wait_partner_s": "",
    }
    rows = [{**base, "robot2_delay_s": "12.0", "time_s": "106"}, {**base, "robot2_delay_s": "6.0", "time_s": "100"}]
    groups = experiments.aggregate(as_read(rows)).to_dict("records")
    assert [(g["robot2_delay_s"], g["time_s_mean"], g["runs"]) for g in groups] == [(6.0, 100.0, 1), (12.0, 106.0, 1)]


def test_hazards_reported_counts_tiles_with_an_own_report(tmp_path: Path) -> None:
    """An own hazard report near a hazard tile counts; a received one and a far one don't."""
    run_id = "maze_a-T3-01"
    layout = experiments.load_maze_layout("maze_a")
    tiles = [experiments.gen_maze.cell_center_m(layout, *c) for c in experiments.gen_maze.cells_with(layout, "H")]
    (x0, y0), (x1, y1) = tiles
    (tmp_path / f"true_{run_id}.csv").write_text(
        f"run_id,t,robot,true_x,true_y,true_heading\n{run_id},0.0,1,0.9,-0.3,0.0\n{run_id},10.0,1,0.9,-0.3,0.0\n"
    )
    (tmp_path / f"scout_{run_id}_r1.csv").write_text(
        f"run_id,t,robot,state,est_x,est_y,est_heading,survivors_found,distance_m\n"
        f"{run_id},0.0,1,EXPLORE,0.9,-0.3,0.0,0,0.0\n{run_id},10.0,1,DONE,0.9,-0.3,0.0,0,0.0\n"
    )
    (tmp_path / f"reports_{run_id}_r1.csv").write_text(
        f"run_id,robot,t,type,x,y,source\n"
        f"{run_id},1,5.0,hazard,{x0 + 0.2},{y0},own\n"
        f"{run_id},1,6.0,hazard,{x1},{y1},partner\n"
        f"{run_id},1,7.0,survivor,{x1},{y1},own\n"
    )
    row = experiments.summarize_run(run_id, tmp_path)
    assert row is not None
    assert (row["n_hazards"], row["hazards_reported"]) == (2, 1)


def test_cut_times_end_at_done_or_mission_end() -> None:
    """Each robot's log ends at its own DONE, or at the mission end if it never finishes."""
    cuts, end = experiments.cut_times({1: 86.0, 2: 94.0}, [1, 2])
    assert end == 94.0 and cuts == {1: 86.0, 2: 94.0}
    # T8: robot 2 broke down and never finishes; only robot 1 must.
    cuts, end = experiments.cut_times({1: 214.0, 2: None}, [1])
    assert end == 214.0 and cuts == {1: 214.0, 2: 214.0}
    # A failed run (DONE only at the time limit, or never): everything up to 300 s.
    cuts, end = experiments.cut_times({1: 300.0, 2: None}, [1, 2])
    assert end == experiments.TIME_LIMIT_S and cuts == {1: 300.0, 2: experiments.TIME_LIMIT_S}


# A 30 cm corridor running east-west: walls at y = +0.15 and y = -0.15.
CORRIDOR = "#########\n#S......#\n#########"
BODY_R = experiments.BODY_RADIUS_M


def test_wall_gap_is_measured_to_the_right_of_the_heading() -> None:
    layout = experiments.gen_maze.parse_layout(CORRIDOR)
    assert experiments.wall_gap_m(layout, 0.0, 0.0, 0.0) == pytest.approx(0.15 - BODY_R, abs=0.003)
    assert experiments.wall_gap_m(layout, 0.0, -0.05, 0.0) == pytest.approx(0.10 - BODY_R, abs=0.003)
    assert experiments.wall_gap_m(layout, 0.0, 0.05, math.pi) == pytest.approx(0.10 - BODY_R, abs=0.003)
    gap = experiments.wall_gap_m(layout, 0.0, -0.12, 0.0)
    assert gap is not None and gap < 0  # body inside the wall


def test_no_wall_within_range_gives_none_and_outside_counts_as_wall() -> None:
    rows = "\n".join(["#" * 9] + ["#" + "." * 7 + "#"] * 7 + ["#" * 9])
    layout = experiments.gen_maze.parse_layout(rows.replace(".", "S", 1))
    assert experiments.wall_gap_m(layout, 0.0, 0.0, 0.0) is None
    assert experiments.is_wall(layout, 5.0, 5.0)


def test_clearance_is_the_gap_to_the_nearest_wall() -> None:
    layout = experiments.gen_maze.parse_layout(CORRIDOR)
    assert experiments.clearance_m(layout, 0.0, 0.0) == pytest.approx(0.15 - BODY_R)
    assert experiments.clearance_m(layout, 0.0, -0.10) == pytest.approx(0.05 - BODY_R)


def test_aligned_headings_are_multiples_of_ninety_degrees() -> None:
    assert experiments.is_aligned(math.radians(4)) and experiments.is_aligned(math.radians(-87))
    assert not experiments.is_aligned(math.radians(30))


def test_load_run_takes_the_last_run_and_the_requested_robot(tmp_path: Path) -> None:
    log = tmp_path / "true_x.csv"
    log.write_text(
        "run_id,t,robot,true_x,true_y,true_heading\na,0.0,1,0,0,0\nb,0.0,1,1,2,0.5\nb,0.0,2,9,9,9\nb,0.1,1,1.1,2,0.5\n",
        encoding="utf-8",
    )
    assert experiments.load_run(log, 1) == [(0.0, 1.0, 2.0, 0.5), (0.1, 1.1, 2.0, 0.5)]
    assert experiments.load_run(tmp_path / "missing.csv", 1) == []
