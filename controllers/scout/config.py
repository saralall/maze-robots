import math

# where each robot starts (x_m, y_m, heading_rad), odometry counts from here,
# and each robot's start is the entrance the other robot must reach
START_POSES = {
    "maze_a": {1: (0.9, -0.3, 0.0), 2: (-0.9, 0.3, math.pi)},
    "maze_b": {1: (0.9, 0.15, 0.0), 2: (-0.9, -0.15, math.pi)},
    "maze_c": {1: (0.9, 0.0, 0.0), 2: (-0.9, 0.0, math.pi)},
}

# name of the run, written into every log so the logs can be joined
RUN_ID = "dev"
# start value for the random sensor noise, so a run can be repeated exactly
SEED = 0
# with the radio off the robots work alone and cannot share anything
RADIO_ENABLED = True
# time when robot 2 breaks down and goes silent, to simulate a lost partner (0 = never)
ROBOT_2_FAIL_AT_S = 0.0

# steering mode: "p" (smooth PD steering) or "bang_bang" (fixed left or right turns)
MODE = "p"
# forward speed, slow enough to stop before hitting a wall seen by the front IR
CRUISE_SPEED_M_S = 0.08
# right IR value the robot keeps, about a 2.4 cm gap to the right wall
RIGHT_TARGET_IR = 110.0
# below this right IR value there is no wall close enough to follow
WALL_SEEN_IR = 85.0
# angle the robot turns right to find a wall again when none is in reach
FIND_WALL_ANGLE_RAD = 0.17
# largest steering, so the robot never turns too sharply while driving
STEER_LIMIT_M_S = 0.02
# fixed steering of bang-bang mode, larger values make the robot swing into the wall
BANG_BANG_STEER_M_S = 0.003
# gap error that bang-bang mode ignores, so it does not steer all the time
BANG_BANG_DEADBAND_IR = 12.0
# how strongly P mode steers for each IR unit of gap error
P_GAIN_M_S_PER_IR = 0.0003
# how strongly the robot steers back to the corridor direction (the damping)
HEADING_GAIN_M_S_PER_RAD = 0.06
# front IR value that means a wall about 2 cm ahead
FRONT_BLOCKED_IR = 100.0
# heading error above which a blocked front is a side wall met at an angle, not a wall ahead
FRONT_ALIGNED_TOLERANCE_RAD = 0.35
# an opening on the right: the right IR value falls from at least RIGHT_WAS_SEEN_IR
RIGHT_WAS_SEEN_IR = 80.0
# ... to below RIGHT_LOST_IR (an empty space reads about 67)
RIGHT_LOST_IR = 75.0
# floor value below which the floor is dark (a hazard), the normal floor reads about 770
HAZARD_GS_BELOW = 480.0
# dark readings in a row needed for a hazard, so a short dip does not count
HAZARD_CONFIRM_STEPS = 3
# distance after a turn before a new opening counts, so the turn itself is not taken for one
SETTLE_DISTANCE_M = 0.02
# two left turns closer than this are a dead end, where the robot turns around
TURNAROUND_MAX_DRIVE_M = 0.25
# distance driven past an opening before turning right, so the robot ends up in the middle
PASS_DISTANCE_M = 0.07
# turn speed for each radian still to turn
TURN_GAIN_RAD_S_PER_RAD = 3.0
# fastest turn speed
TURN_MAX_RAD_S = 2.0
# slowest turn speed, so a turn always finishes
TURN_MIN_RAD_S = 0.4
# heading error that counts as "turned"
TURN_TOLERANCE_RAD = 0.02
# steps in a row inside the tolerance before the turn ends, so the robot does not overshoot
TURN_CONFIRM_STEPS = 3
# distance the robot reverses away from a hazard
BACKOFF_DISTANCE_M = 0.02
# reversing speed
BACKOFF_SPEED_M_S = 0.03
# longest time a manoeuvre may take, so a stuck robot does not wait forever
MANOEUVRE_TIMEOUT_S = 10.0

# the mission ends after this time even if the robot is not finished
MISSION_TIME_LIMIT_S = 5 * 60.0
# how close the robot must be to an entrance to count as arrived (one cell)
ARRIVAL_RADIUS_M = 0.30
# how long a robot waits for its partner at the other entrance before driving on alone
WAIT_PARTNER_TIMEOUT_S = 30.0

# smallest red value for a red pixel, so dark noisy pixels are not taken for red
RED_MIN_VALUE = 50
# a red pixel is at least this many times redder than green and blue
RED_RATIO = 2.0
# K of distance_m = sqrt(K / area_px): how big a survivor looks at 1 m
SURVIVOR_AREA_COEFF_PX_M2 = 21.0
# survivors are reported only this close, where the position estimate is good
SURVIVOR_REPORT_DIST_M = 0.15
# two reports closer than this are the same survivor or hazard
SAME_PLACE_RADIUS_M = 0.25
# how long the robot stops with the LED on after finding a survivor
REPORT_STOP_S = 1.0

# time between status messages, repeated because the partner may miss one
STATUS_PERIOD_S = 1.0
# write a log row every this many steps (and at every state change)
LOG_EVERY_N_STEPS = 5

# extra sensor noise, to make the simulation more like a real robot (0 = off)
# random error added to each wheel encoder at every step
NOISE_ENC_STD_RAD = 0.0
# the right wheel reads this much too far, like a slightly bigger wheel (0.02 = 2 %)
WHEEL_SCALE_ERROR = 0.0
# random error of each compass reading
COMPASS_NOISE_STD_RAD = 0.0
# fixed error of the compass
COMPASS_BIAS_RAD = 0.0
# random error of each IR reading, as a fraction (0.05 = 5 %)
IR_NOISE_REL = 0.0


def apply_overrides(config_module, argv):
    """
    Set config_module values from NAME=VALUE arguments and return the applied ones.

    Arguments without "=" are skipped. An unknown name raises an error, so a typo cannot
    pass silently. Booleans accept 1/true/yes/on, because bool("False") would be True.
    """
    applied = []
    for item in argv:
        if "=" not in item:
            continue
        name, value = item.split("=", 1)
        if not hasattr(config_module, name):
            raise AttributeError(f"{config_module.__name__}.py has no setting {name!r}")
        current = getattr(config_module, name)
        if isinstance(current, bool):
            setattr(config_module, name, value.strip().lower() in ("1", "true", "yes", "on"))
        else:
            setattr(config_module, name, type(current)(value))
        applied.append(item)
    return applied
