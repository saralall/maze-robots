"""All tunable numbers for the scout controller.

Every threshold, gain, speed, radius, time limit and device name lives here, so
that logic modules contain no magic numbers and experiments only change this
file. Units are SI (metres, seconds, radians) and are part of each name.

This module uses no devices and imports nothing from Webots.
"""

# --- shared ------------------------------------------------------------------

# Robot ids. The worlds pass the id as the controller's first argument
# (controllerArgs "1" / "2", set by scripts/gen_maze.py).
ROBOT_IDS = (1, 2)
# Robot with this id never gives way; the other robot yields to it (SPEC §7).
PRIORITY_ROBOT_ID = 1

# Known start poses (x_m, y_m, heading_rad) in the shared world frame (SPEC §7),
# per layout and robot id. Odometry starts from these, so both robots report
# comparable positions. The layout is the world file name without ".wbt"; the
# start cell differs per maze because the mazes differ in size. Frame: maze
# centre at (0, 0), x east, y north, heading 0 = east. The values are the
# centres of the S (robot 1, entrance A) and < (robot 2, entrance B) cells in
# worlds/layouts/*.txt; each robot faces the closed end of its alcove, robot 1
# east (0) and robot 2 west (pi). tests/test_config.py checks that they still
# match the layouts.
START_POSES = {
    "maze_a": {1: (0.9, -0.3, 0.0), 2: (-0.9, 0.3, 3.141592653589793)},
    "maze_b": {1: (0.9, 0.15, 0.0), 2: (-0.9, -0.15, 3.141592653589793)},
    "maze_c": {1: (0.9, 0.0, 0.0), 2: (-0.9, 0.0, 3.141592653589793)},
}

# --- motion layer (Member B) -------------------------------------------------
# Member B adds wall-following, turning and odometry constants here.

# --- decision layer (Member C) -----------------------------------------------

# Mission timing. RETURN starts early enough to drive back before the limit.
MISSION_TIME_LIMIT_S = 5 * 60.0
RETURN_RESERVE_S = 60.0

# A robot closer than this to its start pose counts as "back at the exit".
START_AREA_RADIUS_M = 0.10

# Junction detection and matching (SPEC §7).
# Openings are first seen by the side IR sensors before the robot reaches the
# middle of the crossing, so it drives this far on before mapping and turning.
JUNCTION_CENTRE_OFFSET_M = 0.08
# After leaving a junction the old openings are still visible for a moment;
# no new junction is detected until the robot has driven at least this far.
JUNCTION_MIN_SPACING_M = 0.15
# Two junction sightings closer than this are treated as the same junction.
JUNCTION_MATCH_RADIUS_M = 0.10

# Survivor detection by camera (SPEC §1). The camera image is BGRA, 0-255.
RED_MIN_VALUE = 120  # red channel must be at least this bright
# Red must exceed green and blue by this much. Keep it above about 45: the
# wooden floor reaches red - green = 41 (measured by A), and 60 gave no false
# detections on the floor or the walls.
RED_MARGIN = 60
SURVIVOR_MIN_AREA_PX = 12  # smaller red blobs are treated as noise
# Calibration constant of the area model area_px = K / distance_m**2.
# Measured by A in Webots R2025a (blob area of a survivor at known distances,
# 25 cm corridors): K = 21.7 at 0.15 m, 21.0 at 0.20 m, 21.4 at 0.30 m and
# 19.5 at 0.50 m. In corridors narrower than 15 cm it drops (about 18-19 at
# 12.5 cm), so re-measure it if the corridor width changes.
SURVIVOR_AREA_COEFF_PX_M2 = 21.0
SURVIVOR_REPORT_DIST_M = 0.15  # "found" only when this close (SPEC §1)
SURVIVOR_SAME_RADIUS_M = 0.15  # sightings closer than this are one survivor

# Hazard handling: how far to back away from a dark floor patch.
HAZARD_REVERSE_M = 0.06

# Give-way: how long the lower-priority robot waits before turning around.
GIVE_WAY_TIMEOUT_S = 5.0

# LED flash when a survivor is reported.
REPORT_FLASH_DURATION_S = 1.0
REPORT_FLASH_PERIOD_S = 0.2

# Radio (SPEC §5): the e-puck's built-in emitter and receiver, channel 1.
EMITTER_NAME = "emitter"
RECEIVER_NAME = "receiver"
RADIO_CHANNEL = 1
MESSAGE_VERSION = 1

# Camera and LEDs (SPEC §5). In the R2025a E-puck PROTO, led0..led7 are the
# ring LEDs (led8 is the body LED, led9 the front LED).
CAMERA_NAME = "camera"
LED_NAMES = tuple(f"led{i}" for i in range(8))

# Logging (SPEC §8). Run metadata is set per experiment. The layout column is
# not set here: it is the name of the open world file.
LOG_EVERY_N_STEPS = 5
RUN_ID = "dev"
SETUP = "T2"
SEED = 0
