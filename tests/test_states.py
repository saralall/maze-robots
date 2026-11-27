"""Tests for states.py: every transition of the SPEC §6 state table."""

from dataclasses import replace

import pytest

from states import Inputs, State, next_state

# A quiet step: nothing happening, exploration still going on.
QUIET = Inputs(
    on_hazard=False,
    robot_ahead=False,
    must_yield=False,
    new_survivor=False,
    exploration_done=False,
    time_nearly_up=False,
    at_start=False,
)

ACTIVE_STATES = [s for s in State if s != State.DONE]


def test_explore_is_default() -> None:
    """With nothing happening the robot keeps exploring."""
    assert next_state(State.EXPLORE, QUIET) == State.EXPLORE


@pytest.mark.parametrize("state", ACTIVE_STATES)
def test_hazard_has_highest_priority(state: State) -> None:
    """A hazard wins over everything else, from any active state."""
    inputs = replace(QUIET, on_hazard=True, robot_ahead=True, must_yield=True,
                     new_survivor=True, exploration_done=True, at_start=True)
    assert next_state(state, inputs) == State.AVOID_HAZARD


def test_lower_priority_robot_gives_way() -> None:
    """Robot 2 yields when the other robot is ahead."""
    inputs = replace(QUIET, robot_ahead=True, must_yield=True)
    assert next_state(State.EXPLORE, inputs) == State.GIVE_WAY


def test_priority_robot_does_not_give_way() -> None:
    """Robot 1 does not enter GIVE_WAY (it waits inside EXPLORE instead)."""
    inputs = replace(QUIET, robot_ahead=True, must_yield=False)
    assert next_state(State.EXPLORE, inputs) == State.EXPLORE


def test_give_way_beats_survivor() -> None:
    """Giving way (safety) comes before reporting a survivor."""
    inputs = replace(QUIET, robot_ahead=True, must_yield=True, new_survivor=True)
    assert next_state(State.EXPLORE, inputs) == State.GIVE_WAY


def test_stay_in_give_way_while_robot_ahead() -> None:
    """GIVE_WAY lasts as long as the other robot is in front."""
    inputs = replace(QUIET, robot_ahead=True, must_yield=True)
    assert next_state(State.GIVE_WAY, inputs) == State.GIVE_WAY


@pytest.mark.parametrize("state", [State.EXPLORE, State.RETURN])
def test_new_survivor_is_reported(state: State) -> None:
    """A new survivor is reported while exploring or returning."""
    inputs = replace(QUIET, new_survivor=True)
    assert next_state(state, inputs) == State.REPORT_SURVIVOR


@pytest.mark.parametrize("state", [State.AVOID_HAZARD, State.REPORT_SURVIVOR, State.GIVE_WAY])
def test_interrupts_resume_explore(state: State) -> None:
    """After an interrupting state the robot goes back to exploring."""
    assert next_state(state, QUIET) == State.EXPLORE


@pytest.mark.parametrize("state", [State.AVOID_HAZARD, State.REPORT_SURVIVOR, State.GIVE_WAY])
def test_interrupts_resume_return(state: State) -> None:
    """If the robot was returning, an interrupt goes back to RETURN."""
    inputs = replace(QUIET, exploration_done=True)
    assert next_state(state, inputs) == State.RETURN


def test_return_when_exploration_done() -> None:
    """With nothing left to explore the robot returns."""
    inputs = replace(QUIET, exploration_done=True)
    assert next_state(State.EXPLORE, inputs) == State.RETURN


def test_return_when_time_nearly_up() -> None:
    """When time is nearly up the robot returns even if not finished."""
    inputs = replace(QUIET, time_nearly_up=True)
    assert next_state(State.EXPLORE, inputs) == State.RETURN


def test_done_when_returning_robot_reaches_start() -> None:
    """A returning robot that reaches the start area is done."""
    inputs = replace(QUIET, exploration_done=True, at_start=True)
    assert next_state(State.RETURN, inputs) == State.DONE


def test_explore_at_start_is_not_done() -> None:
    """At the very beginning the robot is in the start area but not done."""
    inputs = replace(QUIET, at_start=True)
    assert next_state(State.EXPLORE, inputs) == State.EXPLORE


def test_done_is_final() -> None:
    """Once done, the robot stays done whatever happens."""
    inputs = replace(QUIET, on_hazard=True, robot_ahead=True, must_yield=True)
    assert next_state(State.DONE, inputs) == State.DONE
