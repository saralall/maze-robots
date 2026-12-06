"""Tunable numbers of the supervisor: run id, demo visuals and scenario variation.

Each value can be overridden for one run with a NAME=VALUE controller argument
(the batch runner sets RUN_ID, SEED and VISUALS=0).
"""

RUN_ID = "dev"  # shared with the scouts' logs, so the logs can be joined
VISUALS = True

# --- trails
TRAIL_EVERY_N_STEPS = 10  # about 3 points per second: smooth, and the window stays fast
TRAIL_MAX_POINTS = 1000  # 300 s / 0.32 s = 938 points
# A 1-pixel line just above the floor. A wider flat strip changed the robots' runs.
TRAIL_HEIGHT_M = 0.002
# Blue and magenta stand out on the wooden floor and from each other. Never red or
# orange: a camera could take them for a survivor (red >= 2 x green and blue).
TRAIL_COLORS = {1: (0.0, 0.3, 1.0), 2: (0.85, 0.0, 0.85)}

# --- overlay (positions and sizes are fractions of the 3D view)
LABEL_EVERY_N_STEPS = 5  # every step slows the window; 0.16 s still looks live
LABEL_ID = 0  # text labels LABEL_ID.., panel labels LABEL_ID + MAX_LINES..
LABEL_X = 0.01
LABEL_Y = 0.14  # below Webots' camera overlay in the top-left corner
LABEL_SIZE = 0.055
LABEL_LINE_STEP = 0.027  # Webots draws a line about half the font size high
LABEL_COLOR = 0x000000  # robot lines use their trail colour, so the overlay is the legend
LABEL_FONT = "Lucida Console"  # monospace keeps the lines aligned
RECENT_MESSAGES = 2
MAX_LINES = 4 + RECENT_MESSAGES  # time, 2 robots, survivors/coverage, events
# The panel keeps the text readable on the sky, the arena and the black hazards alike.
PANEL_CHAR = "█"
PANEL_COLOR = 0xFFFFFF
PANEL_TRANSPARENCY = 0.15

# --- end of the run
# Like a base station, the supervisor ends the run when it has heard every robot report DONE
# by radio; without radio it never hears it and the run goes on until paused by hand.
PAUSE_WHEN_DONE = True
PAUSE_DELAY_S = 1.0  # the overlay shows the final DONE lines before the pause

# --- radio and survivors
SURVIVOR_MATCH_RADIUS_M = 0.3  # survivors are >= 0.6 m apart; reports were within about 0.05 m
FOUND_COLOR = (0.0, 0.8, 0.0)
FOUND_MARKER_RADIUS_M = 0.03  # as wide as the survivor cylinder
FOUND_MARKER_HEIGHT_M = 0.15  # the cylinder is 0.1 m tall

# --- scenario variation at t = 0 (experiments only; off by default)
SEED = 0
# Survivors off the wall: each survivor moves to a random distance from the right wall of its dead end.
# 0.045 m is where gen_maze puts it (in the lane of a right-wall follower); 0.15 m is the
# middle of a 30 cm corridor.
VARY_SURVIVORS = False
SURVIVOR_LANE_MIN_M = 0.045
SURVIVOR_LANE_MAX_M = 0.15
# Start offsets (the realistic runs): shift each robot by up to this much in x and y and turn it by up to this much.
# The robots still think they start at START_POSES, so odometry starts with exactly the
# shift; the turn gives no heading error (the compass), it tests the wall follower.
START_OFFSET_MAX_M = 0.0
START_OFFSET_MAX_RAD = 0.0
