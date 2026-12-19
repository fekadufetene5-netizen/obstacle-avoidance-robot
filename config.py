"""Shared constants for the obstacle avoidance robot simulation.

All distances are in "pixels" of the Turtle drawing area. The arena is
centred on the origin (0, 0), exactly like the Turtle coordinate system.
"""

import os

# Folder that contains the program files (maps/ and logs/ live next to them)
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------- arena
ARENA_WIDTH = 600
ARENA_HEIGHT = 480

# ---------------------------------------------------------------- robot
ROBOT_RADIUS = 18
ROBOT_START = (0.0, -180.0, 90.0)       # x, y, heading in degrees (90 = up)
SENSOR_ANGLE = 50.0                     # the three "main" sensors: left +50, front 0, right -50
DEFAULT_SENSOR_RANGE = 150.0
MIN_SENSOR_RANGE = 80.0
MAX_SENSOR_RANGE = 220.0

# The scanner fires many rays in a fan in front of the robot (like a small LIDAR)
SCAN_HALF_ANGLE = 90                    # fan covers -90 .. +90 degrees
SCAN_STEP = 2                           # one ray every 2 degrees

# ----------------------------------------------------------- controller
DEFAULT_CRUISE_SPEED = 3.0              # distance moved per simulation step
MIN_FREE_DISTANCE = 45.0                # a direction needs at least this much free space
LOOKAHEAD = 120.0                       # free space beyond this adds no extra score
CLEAR_DISTANCE = 70.0                   # front closer than this = "obstacle nearby"
TURN_STEP = 6.0                         # max degrees turned per simulation step
TURN_IN_PLACE_ANGLE = 35.0              # bigger heading error -> stop and rotate first
SAFETY_GAP = 2.0                        # never drive closer than this to a measured obstacle
GOAL_RADIUS = 16.0                      # the target counts as reached inside this distance
CELL_SIZE = 20                          # size of one square of the "visited" memory

# ------------------------------------------------------------ obstacles
MIN_OBSTACLE_SIZE = 10
MAX_OBSTACLE_SIZE = 70
MAX_OBSTACLE_COUNT = 40
PASSAGE_GAP = 52                        # minimum gap kept between random obstacles

# ------------------------------------------------------------- GUI/log
CANVAS_WIDTH = 660
CANVAS_HEIGHT = 496
FRAME_DELAY_MS = 20
MAX_TRAIL_POINTS = 3000
MAX_LOG_LINES = 300
MAX_LOG_ROWS = 50000

# Colours (hex strings understood by both Tkinter and Turtle)
COLOR_BACKGROUND = "#f4f6f8"
COLOR_ARENA_BORDER = "#34495e"
COLOR_OBSTACLE = "#7f8c8d"
COLOR_OBSTACLE_EDGE = "#566573"
COLOR_TRAIL = "#85c1e9"
COLOR_SCAN_FAN = "#e3f4ea"
COLOR_TARGET = "#c0392b"
COLOR_ROBOT_FORWARD = "#2e86de"
COLOR_ROBOT_AVOID = "#e67e22"
COLOR_ROBOT_REVERSE = "#c0392b"
COLOR_RAY_FREE = "#27ae60"
COLOR_RAY_NEAR = "#f39c12"
COLOR_RAY_DANGER = "#e74c3c"
