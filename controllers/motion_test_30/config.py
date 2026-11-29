"""All tunable numbers of the 30 cm wall-hugging test controller.

Plan: in 30 cm corridors a centred robot sees no wall (IR reaches only about 3 cm),
so the robot hugs the RIGHT wall at a gap of about 2 cm, where the right IR sensor
(ps2) reads about 126. Everything else (openings, corners, dead ends, hazards) is
handled by the rules in controllers/scout/motion.py.

Units: metres, seconds, radians; IR and floor values are raw e-puck readings.
This module uses no devices and imports nothing from Webots.
"""

# --- which controller -------------------------------------------------------
MODE = "p"  # "p" (the better one in the tests) or "bang_bang"; the two modes are compared in experiment T4
LATERAL_SOURCE = "right_wall"  # hug the right wall at RIGHT_TARGET_IR

# --- speed ------------------------------------------------------------------
# The front IR only sees a wall from about 2.5 cm, so the robot must be able to stop
# within that distance. Raised step by step in the tests (see the PR): P mode runs up to 0.12 m/s; 0.08 leaves margin for bang-bang too.
CRUISE_SPEED_M_S = 0.08

# --- lane keeping -----------------------------------------------------------
RIGHT_TARGET_IR = 110.0  # right IR reading at a gap of about 2.4 cm (126 would be 2 cm; 110 leaves more room)
WALL_SEEN_IR = 85.0  # above this the right wall counts as seen (gap below about 2.8 cm)
FIND_WALL_ANGLE_RAD = 0.17  # while no wall is in reach: aim this far (about 10 degrees) to the right
STEER_LIMIT_M_S = 0.02  # largest steering in m/s (difference of the two wheel ground speeds)
BANG_BANG_STEER_M_S = 0.003  # fixed steering of the bang-bang mode (0.008 swung into the wall)
BANG_BANG_DEADBAND_IR = 12.0  # no steering while the reading is within this of the target
P_GAIN_M_S_PER_IR = 0.0003  # p mode: steering per IR count of error
HEADING_GAIN_M_S_PER_RAD = 0.06  # p mode: damping from the compass heading error

# --- events -----------------------------------------------------------------
FRONT_BLOCKED_IR = 100.0  # ps0 or ps7 above this: wall about 2 cm ahead
FRONT_ALIGNED_TOLERANCE_RAD = 0.35  # about 20 degrees; a larger heading error means an angled approach
RIGHT_WAS_SEEN_IR = 80.0  # an opening needs the earlier readings at least this high (a wall in reach) ...
RIGHT_LOST_IR = 75.0  # ... and the latest ones below this (about the "nothing" level of 67 plus noise)
HAZARD_GS_BELOW = 480.0  # floor about 770, hazard 300-405, and a dip to about 540 when the robot accelerates hard (580 gave false hazards above 0.08 m/s)
HAZARD_CONFIRM_STEPS = 3  # low readings in a row before it counts as a hazard (filters single dips)
TURNAROUND_MAX_DRIVE_M = 0.25  # two front-blocked left turns closer than this = dead-end turnaround
SETTLE_DISTANCE_M = 0.02  # after a manoeuvre, no new opening is accepted before this distance

# --- manoeuvres -------------------------------------------------------------
# After the wall ends the robot drives on until its centre is one body radius plus the
# target gap (3.7 + 2 cm) past the end of the wall, so that after turning right it is
# 2 cm from the wall of the new corridor. Less the distance it has already travelled
# when the drop in the reading is noticed.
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
