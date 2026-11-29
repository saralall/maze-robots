"""Tests for controllers/scout/states.py (pure Python, no Webots needed)."""

from states import Inputs, State, next_state, within


def test_explore_stays_explore_by_default() -> None:
    """With nothing happening, the robot keeps following the wall."""
    assert next_state(State.EXPLORE, Inputs()) == State.EXPLORE


def test_hazard_manoeuvre_is_avoid_hazard_and_back() -> None:
    """While the follower does its hazard U-turn the state is AVOID_HAZARD, then EXPLORE again."""
    assert next_state(State.EXPLORE, Inputs(hazard_manoeuvre=True)) == State.AVOID_HAZARD
    assert next_state(State.AVOID_HAZARD, Inputs(hazard_manoeuvre=True)) == State.AVOID_HAZARD
    assert next_state(State.AVOID_HAZARD, Inputs()) == State.EXPLORE


def test_new_survivor_reports_then_explores() -> None:
    """A new survivor starts a short report stop; when it is finished, exploring goes on."""
    assert next_state(State.EXPLORE, Inputs(new_survivor=True)) == State.REPORT_SURVIVOR
    assert next_state(State.REPORT_SURVIVOR, Inputs()) == State.REPORT_SURVIVOR
    assert next_state(State.REPORT_SURVIVOR, Inputs(report_finished=True)) == State.EXPLORE


def test_no_report_during_hazard_manoeuvre() -> None:
    """The hazard U-turn is not interrupted by a survivor sighting."""
    assert next_state(State.AVOID_HAZARD, Inputs(hazard_manoeuvre=True, new_survivor=True)) == State.AVOID_HAZARD


def test_with_radio_arrival_at_other_entrance_waits() -> None:
    """Radio on: at the other entrance the robot waits for its partner."""
    assert next_state(State.EXPLORE, Inputs(arrived_other=True)) == State.WAIT_PARTNER


def test_with_radio_partner_already_done_finishes_at_arrival() -> None:
    """Radio on and the partner reported first: arriving at the other entrance finishes the mission."""
    inputs = Inputs(arrived_other=True, half_done=True, partner_half_done=True)
    assert next_state(State.EXPLORE, inputs) == State.DONE


def test_wait_ends_with_partner_message_or_timeout() -> None:
    """WAIT_PARTNER ends in DONE when the partner reports, or in EXPLORE after the timeout."""
    assert next_state(State.WAIT_PARTNER, Inputs(half_done=True)) == State.WAIT_PARTNER
    assert next_state(State.WAIT_PARTNER, Inputs(half_done=True, partner_half_done=True)) == State.DONE
    assert next_state(State.WAIT_PARTNER, Inputs(half_done=True, wait_timed_out=True)) == State.EXPLORE


def test_without_radio_robot_drives_on_to_own_start() -> None:
    """Radio off: the other entrance is passed; only the own entrance afterwards ends the mission."""
    assert next_state(State.EXPLORE, Inputs(arrived_other=True, radio_enabled=False)) == State.EXPLORE
    # A partner message must not count when the radio is off.
    inputs = Inputs(half_done=True, partner_half_done=True, radio_enabled=False)
    assert next_state(State.EXPLORE, inputs) == State.EXPLORE
    done = Inputs(arrived_own=True, half_done=True, radio_enabled=False)
    assert next_state(State.EXPLORE, done) == State.DONE


def test_own_entrance_does_not_count_before_the_other() -> None:
    """The robot starts at its own entrance, so arriving there before the other one is ignored."""
    assert next_state(State.EXPLORE, Inputs(arrived_own=True)) == State.EXPLORE


def test_late_partner_message_after_timeout_finishes() -> None:
    """After a wait timeout the robot drives on; a late "half done" from the partner still finishes it."""
    assert next_state(State.EXPLORE, Inputs(half_done=True, partner_half_done=True)) == State.DONE


def test_time_limit_ends_every_state_and_done_is_final() -> None:
    """The time limit moves any state to DONE, and DONE never changes."""
    for state in State:
        assert next_state(state, Inputs(time_up=True)) == State.DONE
    assert next_state(State.DONE, Inputs(new_survivor=True)) == State.DONE


def test_within_radius() -> None:
    """within() compares the straight-line distance with the radius."""
    assert within((0.9, -0.3), (0.9, -0.1), 0.3)
    assert not within((0.9, -0.3), (0.9, 0.1), 0.3)
