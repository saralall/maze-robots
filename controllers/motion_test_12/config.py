"""All tunable numbers of the 12.5 cm centring test controller.

Plan: in 12.5 cm corridors a centred robot sees both walls (gap 2.55 cm per side,
both IR sensors read about 104), and ps5 - ps2 changes by about 9 counts per
millimetre of offset, so the robot keeps itself centred with that difference.
Everything else (openings, corners, dead ends, hazards) is handled by the rules in
controllers/scout/motion.py.

Units: metres, seconds, radians; IR and floor values are raw e-puck readings.
This module uses no devices and imports nothing from Webots.
"""

# --- which controller -------------------------------------------------------
MODE = "p"  # "p" (the better one in the tests) or "bang_bang"; the two modes are compared in experiment T4
LATERAL_SOURCE = "centre"  # keep ps5 - ps2 at zero (falls back to the right wall if the left one is missing)

# --- speed ------------------------------------------------------------------
# The front IR only sees a wall from about 2.5 cm, so the robot must be able to stop
# within that distance. Raised step by step in the tests (see the PR): P mode runs up to 0.12 m/s; 0.08 leaves margin for bang-bang too.
CRUISE_SPEED_M_S = 0.08

# --- lane keeping -----------------------------------------------------------
RIGHT_TARGET_IR = 104.0  # right IR reading when centred (used when only the right wall is seen)
WALL_SEEN_IR = 85.0  # above this a wall counts as seen
FIND_WALL_ANGLE_RAD = 0.12  # while no wall is in reach: aim this far (about 7 degrees) to the right
STEER_LIMIT_M_S = 0.015  # largest steering in m/s (difference of the two wheel ground speeds)
BANG_BANG_STEER_M_S = 0.004  # fixed steering of the bang-bang mode (0.006 came closer to the walls)
BANG_BANG_DEADBAND_IR = 15.0  # about 1.7 mm of offset
P_GAIN_M_S_PER_IR = 0.0001  # p mode: steering per IR count of ps5 - ps2
HEADING_GAIN_M_S_PER_RAD = 0.04  # p mode: damping from the compass heading error

# --- events -----------------------------------------------------------------
FRONT_BLOCKED_IR = 100.0  # ps0 or ps7 above this: wall about 2 cm ahead
FRONT_ALIGNED_TOLERANCE_RAD = 0.35  # about 20 degrees; a larger heading error means an angled approach
RIGHT_WAS_SEEN_IR = 85.0  # an opening needs the earlier readings at least this high (a wall in reach) ...
RIGHT_LOST_IR = 75.0  # ... and the latest ones below this (about the "nothing" level of 67 plus noise)
HAZARD_GS_BELOW = 480.0  # floor about 770, hazard 300-405, and a dip to about 540 when the robot accelerates hard (580 gave false hazards above 0.08 m/s)
HAZARD_CONFIRM_STEPS = 3  # low readings in a row before it counts as a hazard (filters single dips)
TURNAROUND_MAX_DRIVE_M = 0.25  # two front-blocked left turns closer than this = dead-end turnaround
SETTLE_DISTANCE_M = 0.02  # after a manoeuvre, no new opening is accepted before this distance

# --- manoeuvres -------------------------------------------------------------
# After the wall ends the robot drives on half a corridor (6.25 cm) so that it is in the
# middle of the new corridor when it turns right; less what it has already travelled
# when the drop in the reading is noticed.
PASS_DISTANCE_M = 0.055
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
