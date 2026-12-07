import math
from dataclasses import dataclass
from enum import StrEnum


class State(StrEnum):
    """The five mission states of a scout"""

    EXPLORE = "EXPLORE"
    AVOID_HAZARD = "AVOID_HAZARD"
    REPORT_SURVIVOR = "REPORT_SURVIVOR"
    WAIT_PARTNER = "WAIT_PARTNER"
    DONE = "DONE"


@dataclass
class Inputs:
    """What the robot knows in this step, arrived_* are true only in the step of arrival"""

    hazard_uturn: bool = False
    new_survivor: bool = False
    report_finished: bool = False
    arrived_other: bool = False
    arrived_own: bool = False
    half_done: bool = False
    partner_half_done: bool = False
    radio_enabled: bool = True
    wait_timed_out: bool = False
    time_up: bool = False


def next_state(state, inputs):
    """
    Return the mission state for this step.

    The checks go in order of importance: time limit, finish rule, survivor, driving.

    Finish rule ("half done"): in a maze without loops, following the right wall from
    entrance A is one round trip through every corridor, and it passes entrance B halfway.
    Robot 1 starts at A and robot 2 at B, so each robot's first half is the other's second
    half. With radio, a robot that has done its half only needs to hear that the partner has
    done the other half. Without radio it cannot know, so it drives on to its own start.
    The own entrance counts only after the other one. If the partner does not report in
    time (it may be stuck), the robot drives on through the partner's half and still stops
    as soon as the partner reports.
    """
    if state == State.DONE:
        return State.DONE
    if inputs.time_up:
        return State.DONE

    both_halves = inputs.radio_enabled and inputs.half_done and inputs.partner_half_done

    if state == State.WAIT_PARTNER:
        if both_halves:
            return State.DONE
        if inputs.wait_timed_out:
            return State.EXPLORE
        return State.WAIT_PARTNER

    if state == State.REPORT_SURVIVOR:
        if inputs.report_finished:
            return State.EXPLORE
        return State.REPORT_SURVIVOR

    if inputs.arrived_other:
        if not inputs.radio_enabled:
            return State.EXPLORE
        if inputs.partner_half_done:
            return State.DONE
        return State.WAIT_PARTNER
    if inputs.arrived_own and inputs.half_done:
        return State.DONE
    if both_halves:
        return State.DONE
    if inputs.new_survivor:
        return State.REPORT_SURVIVOR
    if inputs.hazard_uturn:
        return State.AVOID_HAZARD
    return State.EXPLORE


def within(xy, target_xy, radius_m):
    return math.dist(xy, target_xy) <= radius_m
