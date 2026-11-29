"""State machine of the scout robot: which state to be in at each step (SPEC §6).

This module only decides transitions. The actions of each state (driving,
stopping, flashing the LED, sending messages) are carried out by `scout.py`.
Keeping the decision separate makes it pure Python, so every transition can be
tested with pytest without Webots.

States:
    EXPLORE          Follow the right wall (motion.WallFollower does the driving).
    AVOID_HAZARD     The wall follower is doing its hazard U-turn (back off, turn,
                     cross, turn). Only a label for the log; the follower drives.
    REPORT_SURVIVOR  Stop briefly with the LED on; the survivor is logged and sent.
    WAIT_PARTNER     Radio on and arrived at the other robot's entrance: wait for
                     the partner's "half done" (or a timeout).
    DONE             Finished: stopped at an exit, or the time limit was reached.

Finish rule (why there is no RETURN state): in a maze without loops, following
the right wall from entrance A drives one round trip through every corridor and
passes entrance B halfway. Robot 1 starts at A and robot 2 at B, so each robot's
first half is the other robot's second half. With radio, a robot that has done
its half only needs to hear that the partner has done the other half. Without
radio it cannot know, so it drives on to its own start.

This module uses no devices.
"""

import math
from dataclasses import dataclass
from enum import StrEnum


class State(StrEnum):
    """The five states of the robot (SPEC §6)."""

    EXPLORE = "EXPLORE"
    AVOID_HAZARD = "AVOID_HAZARD"
    REPORT_SURVIVOR = "REPORT_SURVIVOR"
    WAIT_PARTNER = "WAIT_PARTNER"
    DONE = "DONE"


@dataclass(frozen=True)
class Inputs:
    """Everything the state machine needs to know about the current step.

    Attributes:
        hazard_manoeuvre: The wall follower is in its hazard U-turn.
        new_survivor: The camera sees a survivor, close enough, that is not known yet.
        report_finished: The REPORT_SURVIVOR stop has lasted long enough.
        arrived_other: Just arrived at the other robot's entrance for the first time.
        arrived_own: Just arrived at the own entrance after the other one.
        half_done: This robot has already reached the other entrance.
        partner_half_done: The partner said by radio that it reached its other entrance.
        radio_enabled: Radio cooperation is on for this run (T3) or off (T1, T2).
        wait_timed_out: WAIT_PARTNER has lasted longer than its timeout.
        time_up: The mission time limit is reached.
    """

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
    """Choose the state for this step.

    The checks run in order of importance: the time limit first, then the finish
    rule, then reporting a survivor, and the plain driving states last.

    Args:
        state: The current state.
        inputs: What the robot knows in this step.

    Returns:
        The next state (may be the same).
    """
    if state == State.DONE:
        return State.DONE  # DONE is final
    if inputs.time_up:
        return State.DONE

    # Both halves of the round trip are covered: the whole maze is done.
    both_halves = inputs.radio_enabled and inputs.half_done and inputs.partner_half_done

    if state == State.WAIT_PARTNER:
        if both_halves:
            return State.DONE
        if inputs.wait_timed_out:
            # The partner may be stuck; drive on through its half to the own start.
            return State.EXPLORE
        return State.WAIT_PARTNER

    if state == State.REPORT_SURVIVOR:
        return State.EXPLORE if inputs.report_finished else State.REPORT_SURVIVOR

    # EXPLORE or AVOID_HAZARD.
    if inputs.arrived_other:
        if not inputs.radio_enabled:
            return State.EXPLORE  # no radio: keep going round to the own start
        # The partner may already be done (then the maze is covered), else wait for it.
        return State.DONE if inputs.partner_half_done else State.WAIT_PARTNER
    if inputs.arrived_own and inputs.half_done:
        return State.DONE
    if both_halves:
        return State.DONE  # driving on after a wait timeout, and the partner reported late
    if inputs.new_survivor and not inputs.hazard_manoeuvre:
        return State.REPORT_SURVIVOR
    return State.AVOID_HAZARD if inputs.hazard_manoeuvre else State.EXPLORE


def within(xy: tuple[float, float], target_xy: tuple[float, float], radius_m: float) -> bool:
    """True if a point is within a radius of a target point.

    Args:
        xy: The point (x, y) in metres.
        target_xy: The target (x, y) in metres.
        radius_m: The radius in metres.

    Returns:
        True if the straight-line distance is at most radius_m.
    """
    return math.dist(xy, target_xy) <= radius_m
