"""Tests for controllers/scout/config.py: start poses match the layouts, and the overrides."""

import sys
import types
from pathlib import Path

import pytest

import config

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

LAYOUT_DIR = Path(__file__).resolve().parent.parent / "worlds" / "layouts"
LAYOUTS = sorted(LAYOUT_DIR.glob("*.txt"))


def test_every_layout_has_start_poses() -> None:
    """Each generated world has an entry, so the scout can start in any of them."""
    assert {path.stem for path in LAYOUTS} == set(config.START_POSES)


@pytest.mark.parametrize("path", LAYOUTS, ids=lambda p: p.stem)
def test_start_poses_match_layout(path: Path) -> None:
    """Every robot's start pose is the centre of its start cell, with the heading the generator gives it."""
    layout = gen_maze.parse_layout(path.read_text(encoding="utf-8"))
    # Robot 1 starts on S, robot 2 (if the layout has one) on 2 or <, as in gen_maze.
    start_cells = gen_maze.start_cells(layout)
    poses = config.START_POSES[path.stem]
    assert set(poses) == set(config.ROBOT_IDS[: len(start_cells)])
    for robot_id, (row, col, direction) in zip(config.ROBOT_IDS, start_cells, strict=False):
        x_m, y_m = gen_maze.cell_center_m(layout, row, col)
        assert poses[robot_id] == pytest.approx((x_m, y_m, gen_maze.heading_rad(direction)))


def test_overrides_replace_config_values_and_reject_typos() -> None:
    """NAME=VALUE arguments change a setting with its own type; other arguments are skipped; typos fail."""
    cfg = types.ModuleType("config")
    cfg.MODE = "p"  # pyright: ignore[reportAttributeAccessIssue]
    cfg.CRUISE_SPEED_M_S = 0.08  # pyright: ignore[reportAttributeAccessIssue]
    applied = config.apply_overrides(cfg, ["1", "MODE=bang_bang", "CRUISE_SPEED_M_S=0.09"])
    assert applied == ["MODE=bang_bang", "CRUISE_SPEED_M_S=0.09"]
    assert cfg.MODE == "bang_bang" and cfg.CRUISE_SPEED_M_S == pytest.approx(0.09)  # pyright: ignore[reportAttributeAccessIssue]
    with pytest.raises(AttributeError, match=r"config\.py has no setting 'CRUISE_SPEED'"):
        config.apply_overrides(cfg, ["CRUISE_SPEED=0.09"])


def test_bool_override_reads_text() -> None:
    """bool("False") would be True, so booleans are read from the text."""
    cfg = types.ModuleType("cfg")
    cfg.RADIO_ENABLED = True  # pyright: ignore[reportAttributeAccessIssue]
    for text, expected in (("False", False), ("0", False), ("true", True), ("1", True)):
        config.apply_overrides(cfg, [f"RADIO_ENABLED={text}"])
        assert cfg.RADIO_ENABLED is expected  # pyright: ignore[reportAttributeAccessIssue]
