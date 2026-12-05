"""Tests for controllers/supervisor_logger/overlay.py (pure Python, no Webots needed)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "controllers" / "supervisor_logger"))

import overlay  # pyright: ignore[reportMissingImports]  # found via the sys.path line above


def test_decode_rejects_broken_packets() -> None:
    """Broken JSON or a message without type/robot gives None instead of an error."""
    assert overlay.decode("{not json") is None
    assert overlay.decode('{"type": "status"}') is None
    assert overlay.decode('{"v": 1, "type": "status", "robot": 2}') == {"v": 1, "type": "status", "robot": 2}


def test_status_events_only_on_news() -> None:
    """A repeated status is no news; a new state and the half-done flag are shown once."""
    states: dict[int, str] = {}
    half: dict[int, bool] = {}
    msg = {"type": "status", "robot": 2, "state": "EXPLORE", "half_done": False}
    assert overlay.message_event(msg, states, half) == "R2 exploring"
    assert overlay.message_event(msg, states, half) is None
    msg = {"type": "status", "robot": 2, "state": "WAIT_PARTNER", "half_done": True}
    assert overlay.message_event(msg, states, half) == "R2 half done, waiting"
    assert overlay.message_event(msg, states, half) is None


def test_survivor_event() -> None:
    """A survivor report is always shown, with its position."""
    msg = {"type": "survivor", "robot": 1, "pos": [0.52, -1.1]}
    assert overlay.message_event(msg, {}, {}) == "R1 survivor (0.52, -1.10)"


def test_unknown_type_is_ignored() -> None:
    """Message types the overlay does not know give no event."""
    assert overlay.message_event({"type": "hazard", "robot": 1}, {}, {}) is None


def test_nearest_survivor() -> None:
    """The closest cylinder within the radius matches; too far or no cylinders gives None."""
    survivors = [(0.0, 0.0), (1.0, 0.0)]
    assert overlay.nearest_survivor((0.9, 0.05), survivors, 0.3) == 1
    assert overlay.nearest_survivor((0.5, 0.5), survivors, 0.3) is None
    assert overlay.nearest_survivor((0.0, 0.0), [], 0.3) is None


def test_cell_of_is_inverse_of_cell_centre() -> None:
    """A 5 x 7 maze at 0.3 m: the centre is cell (2, 3), and x east / y north move the column / row."""
    assert overlay.cell_of(5, 7, 0.3, 0.0, 0.0) == (2, 3)
    assert overlay.cell_of(5, 7, 0.3, 0.3, 0.0) == (2, 4)
    assert overlay.cell_of(5, 7, 0.3, 0.0, 0.3) == (1, 3)
    assert overlay.cell_of(5, 7, 0.3, 0.14, -0.14) == (2, 3)


def test_overlay_lines() -> None:
    """Time, each robot's route and state (unknown as ?) in its colour, survivors, coverage, events."""
    lines = overlay.overlay_lines(12.34, {1: "EXPLORE"}, {1: "A->B", 2: "B->A"}, 1, 4, 37.6, ["  3.0 s R1 exploring"])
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

    assert set(overlay.STATE_WORDS) == {state.value for state in State}
    assert overlay.state_word("NEW_STATE") == "NEW_STATE"
