"""Tests for the PASS/FAIL verdict of scripts/run_experiments.py (no Webots needed)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

import run_experiments  # pyright: ignore[reportMissingImports]  # found via the sys.path line above


def row(t: str, state: str, survivors: str) -> list[str]:
    """A scout log row (SPEC §8 columns) with only t, state and survivors_found filled in."""
    cells = [""] * 16
    cells[4], cells[6], cells[12] = t, state, survivors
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
