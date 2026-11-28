"""Tests for analysis/wall_distance.py (pure Python, no Webots needed)."""

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "analysis"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above
import wall_distance  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above

# A 30 cm corridor running east-west, one cell wide: walls at y = +0.15 and y = -0.15.
CORRIDOR = "#####\n#S..#\n#####"
BODY_R = wall_distance.BODY_RADIUS_M


def _layout(cell_size_m: float = 0.30) -> "gen_maze.Layout":
    """The straight test corridor at the given width."""
    return gen_maze.parse_layout(CORRIDOR, cell_size_m)


def test_centred_robot_has_equal_gaps_on_both_sides() -> None:
    """In the middle of a 30 cm corridor each gap is half the width minus the body radius."""
    layout = _layout()
    expected = 0.15 - BODY_R
    assert wall_distance.wall_gap_m(layout, 0.0, 0.0, 0.0, "right") == pytest.approx(expected, abs=0.003)
    assert wall_distance.wall_gap_m(layout, 0.0, 0.0, 0.0, "left") == pytest.approx(expected, abs=0.003)


def test_right_wall_is_the_south_wall_when_facing_east() -> None:
    """Moving the robot 5 cm towards the south (right) wall shrinks the right gap by 5 cm."""
    layout = _layout()
    gap = wall_distance.wall_gap_m(layout, 0.0, -0.05, 0.0, "right")
    assert gap == pytest.approx(0.15 - 0.05 - BODY_R, abs=0.003)


def test_right_wall_turns_with_the_heading() -> None:
    """Facing west, the right-hand side is north, so the roles of the two walls swap."""
    layout = _layout()
    gap = wall_distance.wall_gap_m(layout, 0.0, 0.05, math.pi, "right")  # near the north wall
    assert gap == pytest.approx(0.15 - 0.05 - BODY_R, abs=0.003)


def test_gap_scales_with_the_cell_size() -> None:
    """The 12.5 cm corridor leaves only 2.55 cm per side when centred."""
    gap = wall_distance.wall_gap_m(_layout(0.125), 0.0, 0.0, 0.0, "right")
    assert gap == pytest.approx(0.0625 - BODY_R, abs=0.003)


def test_body_inside_the_wall_gives_a_negative_gap() -> None:
    """A robot 12 cm south of the axis is 3 cm into the wall (its centre is 3 cm from the wall face)."""
    gap = wall_distance.wall_gap_m(_layout(), 0.0, -0.12, 0.0, "right")
    assert gap is not None and gap < 0


def test_outside_the_layout_counts_as_wall() -> None:
    """Looking out of the maze finds the edge instead of running forever."""
    layout = gen_maze.parse_layout("###\n#S#\n###", 0.30)
    assert wall_distance.is_wall(layout, 5.0, 5.0)
    assert wall_distance.wall_gap_m(layout, 0.0, 0.0, 0.0, "right") == pytest.approx(0.15 - BODY_R, abs=0.003)


def test_no_wall_within_range_gives_none() -> None:
    """A wall beyond MAX_RANGE_M is not reported (here the nearest wall is 1.05 m to the right)."""
    rows = "\n".join(["#" * 9] + ["#" + "." * 7 + "#"] * 7 + ["#" * 9])
    layout = gen_maze.parse_layout(rows.replace(".", "S", 1), 0.30)
    assert wall_distance.wall_gap_m(layout, 0.0, 0.0, 0.0, "right") is None


def test_load_poses_takes_the_last_run_and_the_requested_robot(tmp_path: Path) -> None:
    """With two runs in one file the last run is used; other robots' rows are skipped."""
    log = tmp_path / "true_x.csv"
    log.write_text(
        "run_id,t,robot,true_x,true_y,true_heading\n"
        "a,0.0,1,0,0,0\n"
        "b,0.0,1,1,2,0.5\n"
        "b,0.0,2,9,9,9\n"
        "b,0.1,1,1.1,2,0.5\n",
        encoding="utf-8",
    )
    assert wall_distance.load_poses(log, 1, None) == [(0.0, 1.0, 2.0, 0.5), (0.1, 1.1, 2.0, 0.5)]
    assert wall_distance.load_poses(log, 1, "a") == [(0.0, 0.0, 0.0, 0.0)]
    assert wall_distance.load_poses(log, 2, "a") == []


def test_summarise_reports_touching_and_lost_wall_shares() -> None:
    """One of four samples touches the wall and one is out of IR range."""
    result = wall_distance.summarise([-0.001, 0.01, 0.02, 0.05])
    assert result["touching_pct"] == pytest.approx(25.0)
    assert result["out_of_ir_range_pct"] == pytest.approx(25.0)
    assert result["min_cm"] == pytest.approx(-0.1)
    assert result["max_cm"] == pytest.approx(5.0)


def test_main_prints_a_table_and_a_summary(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """End to end: log + layout in, table and summary line out."""
    layout_file = tmp_path / "corridor.txt"
    layout_file.write_text(CORRIDOR, encoding="utf-8")
    log = tmp_path / "true_x.csv"
    log.write_text(
        "run_id,t,robot,true_x,true_y,true_heading\n" + "".join(f"r,{t / 10},1,0.0,-0.05,0.0\n" for t in range(30)),
        encoding="utf-8",
    )
    assert wall_distance.main([str(log), str(layout_file), "--cell-size", "0.30", "--every", "1.0"]) == 0
    printed = capsys.readouterr().out
    assert "right gap (cm)" in printed and "mean 6.3 cm" in printed and "touching 0%" in printed
    assert wall_distance.main([str(log), str(layout_file), "--robot", "2"]) == 1
