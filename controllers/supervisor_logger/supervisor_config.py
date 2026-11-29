"""Tunable numbers of the supervisor: demo visuals and scenario variation (the scouts use controllers/scout/config.py).

The visuals (robot trails, a text overlay and a green ball above each survivor
once it is reported by radio) only make the demo easier to follow. They live in the
Supervisor, which may read true positions for logging and display; the robots
never get any of this information. Each value can be overridden for one run with
a NAME=VALUE controller argument after the run id, e.g. VISUALS=0 (the batch
runners do that, because nobody watches a headless run).

This module uses no devices and imports nothing from Webots.
"""

# Master switch. Off: the supervisor only logs true poses, as before.
VISUALS = True

# --- trails --------------------------------------------------------------------
# One point is added every N steps (32 ms each): about 3 points per second is a
# smooth line, and fewer points keep the window fast.
TRAIL_EVERY_N_STEPS = 10
# The trail stops growing after this many points (300 s / 0.32 s = 938 points).
TRAIL_MAX_POINTS = 1000
# Drawn just above the floor; the trail has no boundingObject, so the IR and floor
# sensor rays pass through it. It is also hidden from both robot cameras.
TRAIL_HEIGHT_M = 0.002
# Robot 1 dark blue, robot 2 purple, as RGB in 0..1: both stand out on the wooden
# floor (amber was invisible on it). Never red or orange: those would pass
# the survivor colour test (red >= 2 x green and blue) if a camera ever saw them.
TRAIL_COLORS = {1: (0.12, 0.37, 0.75), 2: (0.56, 0.17, 0.84)}

# --- overlay -------------------------------------------------------------------
# Redrawing the label every step slows the window; every 5 steps (0.16 s) still
# looks live.
LABEL_EVERY_N_STEPS = 5
LABEL_ID = 0  # Supervisor label slot
LABEL_X = 0.01  # left edge, as a fraction of the 3D view width
# Top edge, as a fraction of the 3D view height. Webots puts the small camera
# overlay in the top-left corner, so the text starts just below it.
LABEL_Y = 0.08
LABEL_SIZE = 0.07  # font size, as a fraction of the 3D view height
LABEL_COLOR = 0x000000  # black reads well on the light floor and sky
LABEL_FONT = "Lucida Console"  # monospace, so the lines stay aligned
RECENT_MESSAGES = 3  # radio events shown at the bottom of the overlay

# --- radio and survivors ---------------------------------------------------------
# The scouts' channel (scout config RADIO_CHANNEL). The supervisor gets its own copy
# of every packet, so listening takes nothing away from the robots.
RADIO_CHANNEL = 1
# A reported survivor position within this of a cylinder counts as that cylinder.
# Survivors are at least two cells (0.6 m) apart; reports were within about 0.05 m.
SURVIVOR_MATCH_RADIUS_M = 0.3
# A reported survivor gets a green ball floating above it (RGB 0..1). The ball is
# hidden from both robot cameras and has no physics.
FOUND_COLOR = (0.0, 0.8, 0.0)
FOUND_MARKER_RADIUS_M = 0.03  # as wide as the survivor cylinder
FOUND_MARKER_HEIGHT_M = 0.15  # ball centre; the cylinder is 0.1 m tall

# --- scenario variation (experiments SV and SO) ------------------------------------
# The supervisor can change the scenario once at t = 0, before the robots move. All
# off by default, so the worlds and the verification runs (T1-T8) stay as they are.
SEED = 0  # the run's seed (set by the batch runner); picks the random variation
# SV: move each survivor sideways inside its dead end, to a random distance from the
# right wall in this range (metres). 0.045 is where gen_maze puts it (in the lane of
# a robot that hugs the right wall); 0.15 is the middle of a 30 cm corridor.
VARY_SURVIVORS = False
SURVIVOR_LANE_MIN_M = 0.045
SURVIVOR_LANE_MAX_M = 0.15
# SO: shift each robot's start by up to this much in x and y (metres) and turn it by
# up to this much (radians). The robots still think they start at START_POSES, so
# their odometry position starts with exactly the shift. The turn gives no heading
# error (the heading comes from the compass); it tests how the wall follower recovers.
START_OFFSET_MAX_M = 0.0
START_OFFSET_MAX_RAD = 0.0
