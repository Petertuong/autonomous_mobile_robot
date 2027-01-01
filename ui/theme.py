"""Pygame UI theme: window layout, panel sizes, colours and fonts.

Only the ui/ package imports this module.  Simulation constants live in the
root config.py instead.  All layout values are in pixels.
"""

WINDOW_W = 1280
WINDOW_H = 840
FPS = 60
PANEL_SIZE = 604
PANEL_TOP = 48
PANEL_LEFT_X = 24
PANEL_RIGHT_X = 652
PANEL_PAD = 44          # space inside each panel for axes and ticks
GLASS_RECT = (24, 664, 1232, 150)   # floating frosted-glass stats card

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
