# name of the run, written into every log so the logs can be joined
RUN_ID = "dev"
# demo visuals (trails, text overlay, markers), off in batch runs
VISUALS = True

# add a trail point every this many steps, often enough for a smooth line
TRAIL_EVERY_N_STEPS = 10
# most points per trail, enough for a full 300 s run
TRAIL_MAX_POINTS = 1000
# trail height: a thin line just above the floor, so it does not disturb the robots
TRAIL_HEIGHT_M = 0.002
# trail colour per robot, never red, so a camera cannot take a trail for a survivor
TRAIL_COLORS = {1: (0.0, 0.3, 1.0), 2: (0.85, 0.0, 0.85)}

# redraw the text overlay every this many steps, every step would slow the window down
LABEL_EVERY_N_STEPS = 5
# first Webots label number, text labels start here, panel labels at LABEL_ID + MAX_LINES
LABEL_ID = 0
# overlay position from the left, as a fraction of the 3D view
LABEL_X = 0.01
# overlay position from the top, below Webots' own camera overlay
LABEL_Y = 0.14
# font size, as a fraction of the 3D view
LABEL_SIZE = 0.055
# distance between two overlay lines
LABEL_LINE_STEP = 0.027
# text colour of general lines, robot lines use their trail colour, so the overlay is the legend
LABEL_COLOR = 0x000000
# monospace font, so the lines stay aligned
LABEL_FONT = "Lucida Console"
# how many recent radio messages the overlay shows
RECENT_MESSAGES = 2
# overlay lines: time, 2 robots, survivors and coverage, recent messages
MAX_LINES = 4 + RECENT_MESSAGES
# block character for the light panel behind the text, so it stays readable on any background
PANEL_CHAR = "█"
# panel colour (white)
PANEL_COLOR = 0xFFFFFF
# panel transparency, from 0 (solid) to 1 (invisible)
PANEL_TRANSPARENCY = 0.15

# pause the simulation once every robot has reported DONE by radio (never without radio)
PAUSE_WHEN_DONE = True
# wait before the pause, so the overlay shows the final DONE lines first
PAUSE_DELAY_S = 1.0

# a reported survivor this close to a real one counts as found
SURVIVOR_MATCH_RADIUS_M = 0.3
# colour of the "found" ball above a reported survivor
FOUND_COLOR = (0.0, 0.8, 0.0)
# size of the "found" ball, as wide as the survivor
FOUND_MARKER_RADIUS_M = 0.03
# height of the "found" ball, above the survivor
FOUND_MARKER_HEIGHT_M = 0.15

# start value for the random survivor positions and start offsets
SEED = 0
# move each survivor to a random distance from the wall, to see where detection fails
VARY_SURVIVORS = False
# smallest survivor distance from the right wall (where the robot drives past it)
SURVIVOR_LANE_MIN_M = 0.045
# largest survivor distance from the right wall (the middle of the corridor)
SURVIVOR_LANE_MAX_M = 0.15
# largest random shift of a robot's start, the robot does not know it, so odometry starts with an error
START_OFFSET_MAX_M = 0.0
# largest random turn of a robot's start
START_OFFSET_MAX_RAD = 0.0
