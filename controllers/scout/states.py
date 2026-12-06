"""State machine of the scout: which state to be in at each step. Pure Python, no devices.

States:
    EXPLORE          follow the right wall (the wall follower drives)
    AVOID_HAZARD     the wall follower is in its hazard U-turn (it drives)
    REPORT_SURVIVOR  stop briefly with the LED on; the survivor is logged and sent
    WAIT_PARTNER     at the other entrance with radio: wait for the partner's "half done"
    DONE             finished, or the time limit is reached

Finish rule ("half done"): in a maze without loops, following the right wall from
entrance A is one round trip through every corridor that passes entrance B halfway.
Robot 1 starts at A and robot 2 at B, so each robot's first half is the other's second
half. With radio, a robot that has done its half only needs to hear that the partner has
done the other half. Without radio it cannot know, so it drives on to its own start.
"""

import math
from dataclasses import dataclass
from enum import StrEnum


class State(StrEnum):
    EXPLORE = "EXPLORE"
    AVOID_HAZARD = "AVOID_HAZARD"
    REPORT_SURVIVOR = "REPORT_SURVIVOR"
    WAIT_PARTNER = "WAIT_PARTNER"
    DONE = "DONE"


@dataclass(frozen=True)
class Inputs:
    """What the robot knows in this step. arrived_* are true only in the step of arrival."""

    hazard_manoeuvre: bool = False
    new_survivor: bool = False
    report_finished: bool = False
    arrived_other: bool = False
    arrived_own: bool = False
    half_done: bool = False
    partner_half_done: bool = False
    radio_enabled: bool = True
    wait_timed_out: bool = False
    time_up: bool = False


def next_state(state: State, inputs: Inputs) -> State:
    # Checks in order of importance: time limit, finish rule, survivor, driving.
    if state == State.DONE:
        return State.DONE
    if inputs.time_up:
        return State.DONE

    both_halves = inputs.radio_enabled and inputs.half_done and inputs.partner_half_done

    if state == State.WAIT_PARTNER:
        if both_halves:
            return State.DONE
        if inputs.wait_timed_out:
            # The partner may be stuck: drive on through its half to the own start.
            return State.EXPLORE
        return State.WAIT_PARTNER

    if state == State.REPORT_SURVIVOR:
        return State.EXPLORE if inputs.report_finished else State.REPORT_SURVIVOR

    # EXPLORE or AVOID_HAZARD.
    if inputs.arrived_other:
        if not inputs.radio_enabled:
            return State.EXPLORE
        return State.DONE if inputs.partner_half_done else State.WAIT_PARTNER
    if inputs.arrived_own and inputs.half_done:
        return State.DONE
    if both_halves:
        return State.DONE  # driving on after a wait timeout, and the partner reported late
    if inputs.new_survivor and not inputs.hazard_manoeuvre:
        return State.REPORT_SURVIVOR
    return State.AVOID_HAZARD if inputs.hazard_manoeuvre else State.EXPLORE


def within(xy: tuple[float, float], target_xy: tuple[float, float], radius_m: float) -> bool:
    return math.dist(xy, target_xy) <= radius_m
