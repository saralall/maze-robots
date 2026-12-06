"""Tests for scripts/run_experiments.py: world building, setups and the PASS/FAIL verdict."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

import run_experiments  # pyright: ignore[reportMissingImports]  # found via the sys.path line above


def row(t: str, state: str, survivors: str) -> list[str]:
    """A scout log row with only t, state and survivors_found filled in."""
    cells = [""] * 13
    r = run_experiments
    cells[r.TIME_COLUMN], cells[r.STATE_COLUMN], cells[r.SURVIVORS_COLUMN] = t, state, survivors
    return cells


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


def test_start_delay_only_in_t7() -> None:
    """Robot 2 starts 6 s x seed late in T7 and at once in every other setup."""
    assert run_experiments.start_delay_s("T7", 3) == 18.0
    assert run_experiments.start_delay_s("T3", 3) == 0.0


def test_robot_2_fails_only_in_t8() -> None:
    """Robot 2 breaks down at 40 s in T8; then only robot 1 has to finish."""
    assert run_experiments.robot2_fail_s("T8") == 40.0
    assert run_experiments.robot2_fail_s("T3") == 0.0
    assert run_experiments.finishers("T8") == [1]
    assert run_experiments.finishers("T6") == [1]
    assert run_experiments.finishers("T3") == [1, 2]


def test_exploratory_setups_change_one_setting_of_t3() -> None:
    """V*, W*, G* and N* are T3 plus overrides, marked as experiments; T1-T8 verify the design."""
    assert run_experiments.kind("T8") == "verification"
    assert run_experiments.kind("V12") == "experiment"
    assert run_experiments.setting("V12", "CRUISE_SPEED_M_S") == 0.12
    assert run_experiments.setting("T3", "CRUISE_SPEED_M_S") == 0.08  # the config default
    assert run_experiments.setting("W095", "RIGHT_TARGET_IR") == 95.0
    assert run_experiments.setting("G20", "P_GAIN_M_S_PER_IR") == 2 * run_experiments.setting("T3", "P_GAIN_M_S_PER_IR")
    assert run_experiments.SETUPS["N3"]["overrides"][:2] == run_experiments.SETUPS["T3"]["overrides"]
    assert all("-" not in name for name in run_experiments.SETUPS)  # the run id is split on "-"


def test_noise_levels_grow() -> None:
    """Every noise value grows from one level to the next, starting above 0."""
    levels = run_experiments.NOISE_LEVELS
    for name in levels[1]:
        values = [levels[i][name] for i in sorted(levels)]
        assert 0 < values[0] and values == sorted(values)


def test_realistic_setups_add_noise_and_start_offsets() -> None:
    """T1R-T8R keep their base setup's behaviour and add noise level 1 and the SO offsets."""
    spec = run_experiments.SETUPS["T8R"]
    assert spec["robot_2_fail_at_s"] == 40.0
    assert "START_OFFSET_MAX_M=0.03" in spec["supervisor_overrides"]
    assert run_experiments.setting("T8R", "IR_NOISE_REL") == run_experiments.NOISE_LEVELS[1]["IR_NOISE_REL"]
    assert run_experiments.kind("T3R") == "verification"
    assert run_experiments.start_delay_s("T7R", 2) == 12.0
    assert not run_experiments.SETUPS["T3"].get("supervisor_overrides")  # the base setup is unchanged


def test_gain_and_radio_loss_sweeps_build_on_t3r() -> None:
    """K/H change one gain by a factor of T3R; L sets the radio drop rate; all are experiments."""
    default_p = run_experiments.scout_config.P_GAIN_M_S_PER_IR
    default_h = run_experiments.scout_config.HEADING_GAIN_M_S_PER_RAD
    assert run_experiments.setting("K025", "P_GAIN_M_S_PER_IR") == pytest.approx(default_p * 0.25)
    assert run_experiments.setting("K025", "HEADING_GAIN_M_S_PER_RAD") == default_h
    assert run_experiments.setting("H000", "HEADING_GAIN_M_S_PER_RAD") == 0.0
    assert run_experiments.setting("H025", "HEADING_GAIN_M_S_PER_RAD") == pytest.approx(default_h * 0.25)
    assert run_experiments.setting("L50", "RADIO_DROP_RATE") == 0.5
    assert run_experiments.setting("T3R", "RADIO_DROP_RATE") == 0.0
    assert run_experiments.setting("L50", "NOISE_ENC_STD_RAD") == run_experiments.NOISE_LEVELS[1]["NOISE_ENC_STD_RAD"]
    assert all(run_experiments.kind(s) == "experiment" for s in ("K000", "K800", "H200", "L90"))


def test_default_workers_respects_cores_and_the_desktop_limit() -> None:
    """The default leaves one core free, never drops below one, and stays low on the desktop display."""
    import os

    workers = run_experiments.default_workers(own_display=True)
    assert 1 <= workers <= max(1, (os.cpu_count() or 2) - 1)
    assert run_experiments.default_workers(own_display=False) <= run_experiments.DESKTOP_MAX_WORKERS


def test_build_world_passes_settings_to_both_robots_and_the_supervisor(tmp_path: Path) -> None:
    (tmp_path / "worlds").mkdir()
    text = run_experiments.build_world("maze_a", "T3", 4, tmp_path).read_text(encoding="utf-8")
    assert text.count('controller "scout"\n  controllerArgs [\n    "RUN_ID=maze_a-T3-04"') == 2
    assert '"RUN_ID=maze_a-T3-04"\n    "VISUALS=0"\n    "SEED=4"' in text
    assert "randomSeed 4" in text


def test_build_world_takes_robot_2_out_in_solo_setups(tmp_path: Path) -> None:
    (tmp_path / "worlds").mkdir()
    text = run_experiments.build_world("maze_b", "T1", 1, tmp_path).read_text(encoding="utf-8")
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
