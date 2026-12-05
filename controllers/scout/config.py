"""All tunable numbers for the scout controller.

Every threshold, gain, speed, radius, time limit and device name lives here, so
that logic modules contain no magic numbers and experiments only change this
file (or override single values for one run, see "Run settings" below). Units
are SI (metres, seconds, radians) and are part of each name; IR and floor values
are raw e-puck readings.

This module uses no devices and imports nothing from Webots.
"""

import math

# --- shared ------------------------------------------------------------------

# Robot ids. The worlds pass the id as the controller's first argument
# (controllerArgs "1" / "2", set by scripts/gen_maze.py).
ROBOT_IDS = (1, 2)

# Known start poses (x_m, y_m, heading_rad) in the shared world frame (SPEC §7),
# per layout and robot id. Odometry starts from these, so both robots report
# comparable positions, and each robot's start pose is also the "entrance" the
# other robot has to reach (SPEC §6). Frame: maze centre at (0, 0), x east,
# y north, heading 0 = east. The values are the centres of the S (robot 1,
# entrance A) and < (robot 2, entrance B) cells in worlds/layouts/*.txt; each
# robot faces the closed end of its alcove, robot 1 east (0) and robot 2 west
# (pi). tests/test_config.py checks that they still match the layouts.
START_POSES = {
    "maze_a": {1: (0.9, -0.3, 0.0), 2: (-0.9, 0.3, math.pi)},
    "maze_b": {1: (0.9, 0.15, 0.0), 2: (-0.9, -0.15, math.pi)},
    "maze_c": {1: (0.9, 0.0, 0.0), 2: (-0.9, 0.0, math.pi)},
}

# --- run settings ------------------------------------------------------------
# The batch runner (scripts/run_experiments.py) overrides these for each run with
# NAME=VALUE controller arguments, e.g. RUN_ID=maze_b-T2-03 SETUP=T2 SEED=3.
# The defaults are for a run started by hand from the Webots window.

RUN_ID = "dev"  # shared with the supervisor's log, so the two can be joined (SPEC §8)
SETUP = "dev"  # experiment setup T1..T7 (SPEC §11)
SEED = 0  # run seed: written to the log, and seeds the extra sensor noise and the radio message loss
LAYOUT = ""  # layout name; empty means "the name of the open world file"
# Radio cooperation on/off (T2 vs T3). Off: the robot sends nothing, ignores what
# it receives and drives the full round trip back to its own start (SPEC §6).
RADIO_ENABLED = True
# Staggered start (T7): robot 2 stands still for this long before it starts.
# Robot 1 always starts at once. 0 = both start together. While it waits, robot 2's
# log shows EXPLORE (it senses, listens and logs, but its wheels stand still).
ROBOT_2_START_DELAY_S = 0.0
# Partner failure (T8): from this time on robot 2 stops its wheels and sends nothing,
# as if it had broken down; it keeps logging, so its state stays frozen in the log.
# Robot 1 is never affected. 0 = robot 2 never fails.
ROBOT_2_FAIL_AT_S = 0.0

# --- motion layer: wall follower (controllers/scout/motion.py) ---------------
# Same values as controllers/motion_test_30/config.py, which were tuned in the
# 30 cm motion tests (42/42 runs in the dev worlds, all final mazes passed).

MODE = "p"  # "p" (PD with compass damping) or "bang_bang"; compared in experiment T4
LATERAL_SOURCE = "right_wall"  # hug the right wall at RIGHT_TARGET_IR

# The front IR only sees a wall from about 2.5 cm, so the robot must be able to stop
# within that distance. P mode runs up to 0.12 m/s; 0.08 leaves margin for bang-bang too.
CRUISE_SPEED_M_S = 0.08

# Lane keeping.
RIGHT_TARGET_IR = 110.0  # right IR reading at a gap of about 2.4 cm (126 would be 2 cm; 110 leaves more room)
WALL_SEEN_IR = 85.0  # above this the right wall counts as seen (gap below about 2.8 cm)
FIND_WALL_ANGLE_RAD = 0.17  # while no wall is in reach: aim this far (about 10 degrees) to the right
STEER_LIMIT_M_S = 0.02  # largest steering in m/s (difference of the two wheel ground speeds)
BANG_BANG_STEER_M_S = 0.003  # fixed steering of the bang-bang mode (0.008 swung into the wall)
BANG_BANG_DEADBAND_IR = 12.0  # no steering while the reading is within this of the target
P_GAIN_M_S_PER_IR = 0.0003  # p mode: steering per IR count of error
HEADING_GAIN_M_S_PER_RAD = 0.06  # p mode: damping from the compass heading error

# Events.
FRONT_BLOCKED_IR = 100.0  # ps0 or ps7 above this: wall about 2 cm ahead
FRONT_ALIGNED_TOLERANCE_RAD = 0.35  # about 20 degrees; a larger heading error means an angled approach
RIGHT_WAS_SEEN_IR = 80.0  # an opening needs the earlier readings at least this high (a wall in reach) ...
RIGHT_LOST_IR = 75.0  # ... and the latest ones below this (about the "nothing" level of 67 plus noise)
# Floor about 770, hazard 300-405, and a dip to about 540 when the robot accelerates
# hard (580 gave false hazards above 0.08 m/s).
HAZARD_GS_BELOW = 480.0
HAZARD_CONFIRM_STEPS = 3  # low readings in a row before it counts as a hazard (filters single dips)
SETTLE_DISTANCE_M = 0.02  # after a manoeuvre, no new opening is accepted before this distance
# Two front-blocked left turns closer than this are a dead-end turnaround. In a 30 cm
# dead end the robot drives about 18 cm across; real corners are >= 60 cm apart.
TURNAROUND_MAX_DRIVE_M = 0.25

# Manoeuvres. After the wall ends the robot drives on until its centre is one body
# radius plus the target gap past the end of the wall, so that after turning right
# it is about 2 cm from the wall of the new corridor.
PASS_DISTANCE_M = 0.07
PASS_TIMEOUT_S = 10.0
TURN_GAIN_RAD_S_PER_RAD = 3.0  # wheel speed per radian of heading error
TURN_MAX_RAD_S = 2.0  # fastest wheel speed while turning in place
TURN_MIN_RAD_S = 0.4  # slowest, so that a turn always arrives
TURN_TOLERANCE_RAD = 0.02  # about 1 degree
TURN_CONFIRM_STEPS = 3  # steps in a row within the tolerance
TURN_TIMEOUT_S = 6.0
BACKOFF_DISTANCE_M = 0.02
BACKOFF_SPEED_M_S = 0.03
CROSS_TIMEOUT_S = 20.0

# --- decision layer: states, finish rule, survivors, radio, log --------------

# SPEC §1: a run ends at the time limit; the robot stops there (state DONE).
MISSION_TIME_LIMIT_S = 5 * 60.0

# Arrival at an entrance (SPEC §6): a dead-end turnaround within this distance of
# the entrance's start pose. One cell; the next other dead end is >= 0.6 m away,
# so the odometry error may grow to almost 0.3 m before a wrong dead end counts.
ARRIVAL_RADIUS_M = 0.30
# With radio: how long to wait at the other entrance for the partner's "half done"
# before driving on to the own start (the partner may have failed).
WAIT_PARTNER_TIMEOUT_S = 30.0

# Survivor detection by camera (SPEC §1). The camera image is BGRA, 0-255.
# Red channel must be at least this bright: below it, sensor noise on black or
# dark grey pixels could give large ratios. The shadowed side of a survivor
# reads about 71, the lit side about 186 (measured in maze_a, 2026-11-29).
RED_MIN_VALUE = 50
# Red must be at least this many times green and blue. The survivor's red is
# 5-8 times green and blue, the walls (about 74, 63, 60) and the wooden floor
# (red - green up to 41, measured by A) are well below 2.
RED_RATIO = 2.0
SURVIVOR_MIN_AREA_PX = 12  # smaller red blobs are treated as noise
# Calibration constant of the area model area_px = K / distance_m**2.
# Measured by A in Webots R2025a (blob area of a survivor at known distances,
# 25 cm corridors): K = 21.7 at 0.15 m, 21.0 at 0.20 m, 21.4 at 0.30 m and
# 19.5 at 0.50 m.
SURVIVOR_AREA_COEFF_PX_M2 = 21.0
SURVIVOR_REPORT_DIST_M = 0.15  # "found" only when this close (SPEC §1)
# Sightings (own or from the partner) closer than this are one survivor. Survivors
# are only in dead ends, at least two cells (0.6 m) apart, so a generous radius
# also absorbs the odometry error between the two robots.
SURVIVOR_SAME_RADIUS_M = 0.25
# REPORT_SURVIVOR: the robot stops this long with the body LED on. Short, because
# maze_c leaves only about 10-15 s of the time limit for all stops.
REPORT_STOP_S = 1.0

# Radio (SPEC §5): the e-puck's built-in emitter and receiver, channel 1.
EMITTER_NAME = "emitter"
RECEIVER_NAME = "receiver"
RADIO_CHANNEL = 1
MESSAGE_VERSION = 1
STATUS_PERIOD_S = 1.0  # a status message this often; the partner may miss single packets
# Radio message loss (experiment E4, setups L25-L90): each message from the partner
# is dropped on arrival with this probability, as if the packet had been lost.
# 0 = no loss; then no random number is drawn, so default runs stay unchanged.
RADIO_DROP_RATE = 0.0

# Camera and LED (SPEC §5). led8 is the green body LED; the ring LEDs led0..led7
# are red like the survivors, so the partner's camera could take them for one.
CAMERA_NAME = "camera"
LED_NAME = "led8"

# Logging (SPEC §8): one row every N steps (5 x 32 ms = 0.16 s) and on every state change.
LOG_EVERY_N_STEPS = 5

# --- sensor noise for the robustness experiment (N1-N4) ------------------------
# The E-puck PROTO has no encoder noise and its IR noise is fixed inside the PROTO,
# so extra noise is added in sensing.py instead. All 0 = off; then no random number
# is drawn at all, so runs without noise stay exactly as before.
NOISE_ENC_STD_RAD = 0.0  # random error added to each wheel's angle change, per step (rad)
WHEEL_SCALE_ERROR = 0.0  # systematic: the right wheel reads this much too long (0.02 = 2 %)
COMPASS_NOISE_STD_RAD = 0.0  # random error on every compass heading (rad)
COMPASS_BIAS_RAD = 0.0  # systematic: constant offset of the compass heading (rad)
IR_NOISE_REL = 0.0  # random relative error on each IR reading ps0-ps7 (0.05 = 5 %)
