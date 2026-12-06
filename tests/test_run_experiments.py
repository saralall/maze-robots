"""Tests for scripts/run_experiments.py: world building, setups and the PASS/FAIL verdict."""

from pathlib import Path

import pytest

import run_experiments


def row(t: str, state: str, survivors: str) -> dict[str, str]:
    """A scout log row with only t, state and survivors_found."""
    return {"t": t, "state": state, "survivors_found": survivors}


def test_all_done_with_every_survivor_passes() -> None:
    """Both robots DONE before the limit and knowing all 3 survivors is a pass."""
    assert run_experiments.verdict([[row("94.1", "DONE", "3")], [row("94.1", "DONE", "3")]], 3) == "PASS"


def test_time_of_the_first_done_row_counts() -> None:
    """Rows logged after DONE (until Webots is stopped) don't make a run look late."""
    rows = [row("298.5", "DONE", "3"), row("299.6", "DONE", "3")]
    assert run_experiments.verdict([rows], 3) == "PASS"


def test_failures_name_the_reason() -> None:
    """Not DONE, DONE only at the time limit, a missing survivor or an empty log each fail."""
    assert run_experiments.verdict([[row("120", "EXPLORE", "3")]], 3) == "FAIL robot 1 not DONE"
    assert run_experiments.verdict([[row("299.5", "DONE", "3")]], 3) == "FAIL robot 1 hit the time limit"
    two = [[row("90", "DONE", "3")], [row("90", "DONE", "2")]]
    assert run_experiments.verdict(two, 3).startswith("FAIL robot 2 knows")
    assert run_experiments.verdict([[]], 3) == "FAIL robot 1 not DONE"
    # Stopped at the limit before the DONE row was logged: same verdict as DONE at the limit.
    assert run_experiments.verdict([[row("298.8", "EXPLORE", "2")]], 3) == "FAIL robot 1 hit the time limit"


def test_robot_2_fails_only_in_the_breakdown_setup() -> None:
    """Robot 2 breaks down at 40 s in T8R; then only robot 1 has to finish."""
    assert run_experiments.robot2_fail_s("T8R") == 40.0
    assert run_experiments.robot2_fail_s("T3R") == 0.0
    assert run_experiments.finishers("T8R") == [1]
    assert run_experiments.finishers("T1R") == [1]
    assert run_experiments.finishers("T3R") == [1, 2]


def test_realistic_setups_add_noise_and_start_offsets() -> None:
    """Every R setup has noise level 1 and start offsets; SV has neither and is an experiment."""
    for name in ("T1R", "T2R", "T3R", "T4R", "T8R"):
        spec = run_experiments.SETUPS[name]
        assert spec["overrides"][2:] == run_experiments.NOISE
        assert spec["supervisor_overrides"] == run_experiments.START_OFFSETS
        assert run_experiments.kind(name) == "verification"
    assert run_experiments.SETUPS["SV"]["supervisor_overrides"] == ["VARY_SURVIVORS=1"]
    assert run_experiments.kind("SV") == "experiment"
    assert all("-" not in name for name in run_experiments.SETUPS)  # the run id is split on "-"


def test_default_workers_respects_cores_and_the_desktop_limit() -> None:
    """The default leaves one core free, never drops below one, and stays low on the desktop display."""
    import os

    workers = run_experiments.default_workers(own_display=True)
    assert 1 <= workers <= max(1, (os.cpu_count() or 2) - 1)
    assert run_experiments.default_workers(own_display=False) <= run_experiments.DESKTOP_MAX_WORKERS


def test_build_world_passes_settings_to_both_robots_and_the_supervisor(tmp_path: Path) -> None:
    (tmp_path / "worlds").mkdir()
    text = run_experiments.build_world("maze_a", "T3R", 4, tmp_path).read_text(encoding="utf-8")
    assert text.count('controller "scout"\n  controllerArgs [\n    "RUN_ID=maze_a-T3R-04"') == 2
    assert '"RUN_ID=maze_a-T3R-04"\n    "VISUALS=0"\n    "SEED=4"' in text
    assert "randomSeed 4" in text


def test_build_world_takes_robot_2_out_in_solo_setups(tmp_path: Path) -> None:
    (tmp_path / "worlds").mkdir()
    text = run_experiments.build_world("maze_b", "T1R", 1, tmp_path).read_text(encoding="utf-8")
    assert "DEF ROBOT_1" in text and "DEF ROBOT_2" not in text
    assert text.count('controller "scout"') == 1


def test_last_logged_time_reads_the_last_row(tmp_path: Path) -> None:
    log = tmp_path / "true_x.csv"
    assert run_experiments.last_logged_time(log) == 0.0
    log.write_text("run_id,t,robot,true_x,true_y,true_heading\n", encoding="utf-8")
    assert run_experiments.last_logged_time(log) == 0.0
    rows = "".join(f"r,{t / 10:.3f},1,0,0,0\n" for t in range(3000))
    log.write_text("run_id,t,robot,true_x,true_y,true_heading\n" + rows, encoding="utf-8")
    assert run_experiments.last_logged_time(log) == pytest.approx(299.9)
