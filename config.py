"""Default values for the capstone simulation.

Every value the start form can override is listed in DEFAULTS.  If a form
field is left blank or unchanged, its value from DEFAULTS is used.
All units are metres, seconds and radians.
"""

DEFAULTS = {
    # robot geometry
    "wheel_r": 0.05,        # wheel radius, m
    "wheel_l": 0.20,        # wheelbase, m
    "body_radius": 0.20,    # robot body radius, m
    # simulation
    "dt": 0.05,             # seconds per tick
    "noise_std": 0.01,      # relative encoder noise (0 = perfect)
    "seed": 42,             # seed for random obstacles
    # map
    "map_w": 10.0,          # m
    "map_h": 10.0,          # m
    "cell": 0.10,           # occupancy grid cell size, m
    "margin": 0.05,         # extra clearance used when inflating the map
    # start / goal (x, y, theta)
    "start_x": 1.0,
    "start_y": 1.0,
    "start_theta": 0.0,
    "goal_x": 9.0,
    "goal_y": 9.0,
    # controller
    "v_max": 0.40,          # m/s
    "omega_max": 1.00,      # rad/s
    "k_theta": 2.0,         # proportional gain for heading error
    "lookahead": 0.50,      # aim at the first path point at least this far, m
    # sensors
    "num_rays": 24,
    "max_range": 3.0,       # m
    "obstacles": 8,         # number of random obstacles
    "wall_t": 0.20,         # thickness of the known building wall, m
    "target_tol": 0.20,     # distance at which the goal is reached, m
}

# --------------------------------------------------------------------------
# Pygame UI layout (pixels).  Only view.py converts metres to pixels.
# --------------------------------------------------------------------------
WINDOW_W = 1280
WINDOW_H = 760
FPS = 60
PANEL_SIZE = 500
PANEL_TOP = 64
PANEL_LEFT_X = 110
PANEL_RIGHT_X = 670
PANEL_PAD = 44          # space inside each panel for axes and ticks
GLASS_RECT = (150, 566, 980, 150)   # floating frosted-glass stats card

# UI colours (R, G, B)
COL_BG = (24, 26, 32)
COL_PANEL_BG = (38, 41, 48)
COL_HUD_BG = (32, 35, 42)
COL_UNKNOWN = (74, 78, 88)
COL_FREE = (220, 224, 230)
COL_OCCUPIED = (34, 34, 39)
COL_WALL = (116, 82, 54)
COL_OBSTACLE = (196, 68, 68)
COL_TRUE_POSE = (70, 215, 120)
COL_EST_POSE = (255, 165, 45)
COL_PATH = (72, 142, 255)
COL_TARGET = (255, 240, 120)
COL_RAY = (255, 232, 130)
COL_GOAL = (130, 245, 190)
COL_START = (180, 190, 255)
COL_TEXT = (238, 240, 245)
COL_MUTED = (160, 166, 176)
COL_GRID = (86, 90, 100)
COL_AXIS = (205, 210, 220)
COL_SAFETY = (255, 95, 95)

# Run recording
RUNS_DIR = "runs"
KEYFRAME_EVERY = 1     # 1 = exact compressed occupancy grid saved every tick

