"""State machine of the scout robot: which state to be in at each step.

This module only decides transitions (SPEC §6). The actions of each state
(driving, turning, flashing LEDs) are carried out by `scout.py`. Keeping the
decision separate makes it pure Python, so every transition can be tested
with pytest without Webots.

This module uses no devices.
"""

from dataclasses import dataclass
from enum import StrEnum


class State(StrEnum):
    """The six states of the robot (SPEC §6)."""

    EXPLORE = "EXPLORE"
    AVOID_HAZARD = "AVOID_HAZARD"
    REPORT_SURVIVOR = "REPORT_SURVIVOR"
    GIVE_WAY = "GIVE_WAY"
    RETURN = "RETURN"
    DONE = "DONE"


@dataclass(frozen=True)
class Inputs:
    """Everything the state machine needs to know about the current step.

    Attributes:
        on_hazard: A floor sensor sees a hazard.
        robot_ahead: The other robot is directly in front.
        must_yield: This robot gives way to the other one (it is not the
            priority robot).
        new_survivor: The camera sees a survivor that has not been reported.
        exploration_done: This robot knows no unexplored exits it should visit.
        time_nearly_up: Only the return reserve of the time limit is left.
        at_start: The robot is inside the start/exit area.
    """

    on_hazard: bool
    robot_ahead: bool
    must_yield: bool
    new_survivor: bool
    exploration_done: bool
    time_nearly_up: bool
    at_start: bool


def next_state(state: State, inputs: Inputs) -> State:
    """Choose the state for this step.

    The checks run in priority order: safety first (hazards, the other
    robot), then reporting, then the mission itself. AVOID_HAZARD and
    REPORT_SURVIVOR are carried out completely within one step by
    `scout.py`, so they need no exit condition of their own: on the next
    step the same checks simply run again.

    Args:
        state: The state of the previous step.
        inputs: Sensor and map information for this step.

    Returns:
        The new state.
    """
    if state == State.DONE:
        return State.DONE
    if inputs.on_hazard:
        return State.AVOID_HAZARD
    if inputs.robot_ahead and inputs.must_yield:
        return State.GIVE_WAY
    if inputs.new_survivor:
        return State.REPORT_SURVIVOR
    if state == State.RETURN and inputs.at_start:
        return State.DONE
    # Back to the mission. This is also how every interrupting state returns
    # to the state it interrupted: RETURN is re-entered because the condition
    # that started it (nothing left to explore, or time nearly up) still holds.
    if inputs.exploration_done or inputs.time_nearly_up:
        return State.RETURN
    return State.EXPLORE
