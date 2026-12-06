"""All tunable numbers of the scout, and the NAME=VALUE override of them for one run.

Units are SI and part of each name; IR and floor values are raw e-puck readings.
"""

import math
from types import ModuleType

ROBOT_IDS = (1, 2)

# Known start poses (x_m, y_m, heading_rad) per layout and robot: the centres of the
# S (robot 1, entrance A) and < (robot 2, entrance B) cells of worlds/layouts/*.txt.
# Frame: maze centre at (0, 0), x east, y north, heading 0 = east. Odometry starts here,
# so both robots share the frame, and each robot's start is the entrance the other must reach.
START_POSES = {
    "maze_a": {1: (0.9, -0.3, 0.0), 2: (-0.9, 0.3, math.pi)},
    "maze_b": {1: (0.9, 0.15, 0.0), 2: (-0.9, -0.15, math.pi)},
    "maze_c": {1: (0.9, 0.0, 0.0), 2: (-0.9, 0.0, math.pi)},
}

# --- run settings (the batch runner overrides these; defaults are for a run from the window)
RUN_ID = "dev"  # shared with the supervisor's log, so the logs can be joined
SETUP = "dev"
SEED = 0  # seeds the extra sensor noise and the radio message loss
LAYOUT = ""  # empty: the name of the open world file
# Off: the robot sends nothing, ignores what it receives and drives the full round trip.
RADIO_ENABLED = True
ROBOT_2_START_DELAY_S = 0.0  # T7: robot 2 stands still this long (it still senses and logs)
ROBOT_2_FAIL_AT_S = 0.0  # T8: robot 2 stops and goes silent from this time on (0 = never)

# --- wall follower (motion.py), tuned in the 30 cm motion tests
MODE = "p"  # "p" (PD with compass damping) or "bang_bang"
# The front IR sees a wall only from about 2.5 cm, so the robot must stop within that.
# P mode works up to 0.12 m/s; 0.08 leaves margin for bang-bang too.
CRUISE_SPEED_M_S = 0.08
RIGHT_TARGET_IR = 110.0  # gap of about 2.4 cm to the right wall (126 would be 2 cm)
WALL_SEEN_IR = 85.0  # gap below about 2.8 cm
FIND_WALL_ANGLE_RAD = 0.17  # about 10 degrees
STEER_LIMIT_M_S = 0.02  # difference of the two wheel ground speeds
BANG_BANG_STEER_M_S = 0.003  # 0.008 swung into the wall
BANG_BANG_DEADBAND_IR = 12.0
P_GAIN_M_S_PER_IR = 0.0003
HEADING_GAIN_M_S_PER_RAD = 0.06  # the damping term
FRONT_BLOCKED_IR = 100.0  # a wall about 2 cm ahead
FRONT_ALIGNED_TOLERANCE_RAD = 0.35  # about 20 degrees; more means an angled approach
# An opening: earlier right readings at least RIGHT_WAS_SEEN_IR, the latest below
# RIGHT_LOST_IR (the "nothing" level of 67 plus noise).
RIGHT_WAS_SEEN_IR = 80.0
RIGHT_LOST_IR = 75.0
# Floor about 770, hazard 300-405, and a dip to about 540 when the robot accelerates
# hard (580 gave false hazards above 0.08 m/s).
HAZARD_GS_BELOW = 480.0
HAZARD_CONFIRM_STEPS = 3
SETTLE_DISTANCE_M = 0.02  # no new opening accepted this soon after a manoeuvre
# In a 30 cm dead end the robot drives about 18 cm across; real corners are >= 60 cm apart.
TURNAROUND_MAX_DRIVE_M = 0.25
# Body radius plus the target gap: after the right turn the robot is about 2 cm from the new wall.
PASS_DISTANCE_M = 0.07
PASS_TIMEOUT_S = 10.0
TURN_GAIN_RAD_S_PER_RAD = 3.0
TURN_MAX_RAD_S = 2.0
TURN_MIN_RAD_S = 0.4
TURN_TOLERANCE_RAD = 0.02
TURN_CONFIRM_STEPS = 3
TURN_TIMEOUT_S = 6.0
BACKOFF_DISTANCE_M = 0.02
BACKOFF_SPEED_M_S = 0.03
CROSS_TIMEOUT_S = 20.0

# --- mission (states.py, scout.py)
MISSION_TIME_LIMIT_S = 5 * 60.0
# One cell; the nearest other dead end is >= 0.6 m away, so the odometry error may
# grow to almost 0.3 m before a wrong dead end counts as the entrance.
ARRIVAL_RADIUS_M = 0.30
WAIT_PARTNER_TIMEOUT_S = 30.0  # the partner may have failed

# --- survivor detection (vision.py), measured in maze_a
RED_MIN_VALUE = 50  # below it, noise on dark pixels gives large ratios; shadowed survivor reads 71
# Survivor red is 5-8 times green and blue; walls (74, 63, 60) and the wooden floor are below 2.
RED_RATIO = 2.0
SURVIVOR_MIN_AREA_PX = 12
# K of the model area_px = K / distance_m**2; measured 21.7, 21.0, 21.4, 19.5 at 0.15-0.5 m.
SURVIVOR_AREA_COEFF_PX_M2 = 21.0
SURVIVOR_REPORT_DIST_M = 0.15
# Survivors are at least 0.6 m apart, so a generous radius also absorbs the odometry
# difference between the two robots.
SURVIVOR_SAME_RADIUS_M = 0.25
REPORT_STOP_S = 1.0  # short: maze_c leaves only 10-15 s of the time limit for all stops

# --- devices, radio and log
EMITTER_NAME = "emitter"
RECEIVER_NAME = "receiver"
CAMERA_NAME = "camera"
# The green body LED; the red ring LEDs could look like a survivor to the partner's camera.
LED_NAME = "led8"
RADIO_CHANNEL = 1
STATUS_PERIOD_S = 1.0  # the partner may miss single packets
RADIO_DROP_RATE = 0.0  # share of received messages dropped (experiment L25-L90)
LOG_EVERY_N_STEPS = 5  # plus a row at every state change

# --- extra sensor noise (experiments N1-N4, T*R); 0 = off and no random draw
NOISE_ENC_STD_RAD = 0.0  # per wheel and step
WHEEL_SCALE_ERROR = 0.0  # the right wheel reads this much too long (0.02 = 2 %)
COMPASS_NOISE_STD_RAD = 0.0
COMPASS_BIAS_RAD = 0.0
IR_NOISE_REL = 0.0  # relative error on each IR reading (0.05 = 5 %)


def apply_overrides(cfg: ModuleType, argv: list[str]) -> list[str]:
    """Set cfg values from NAME=VALUE arguments (others are skipped); return the applied ones."""
    applied = []
    for item in argv:
        if "=" not in item:
            continue
        name, value = item.split("=", 1)
        if not hasattr(cfg, name):
            raise AttributeError(f"{cfg.__name__}.py has no setting {name!r}")  # a typo must not pass silently
        current = getattr(cfg, name)
        if isinstance(current, bool):
            # bool("False") would be True.
            setattr(cfg, name, value.strip().lower() in ("1", "true", "yes", "on"))
        else:
            setattr(cfg, name, type(current)(value))
        applied.append(item)
    return applied
