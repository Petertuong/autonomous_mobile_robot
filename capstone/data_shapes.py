"""Data shapes shared by sim/ and robot/. Units: meters, seconds, radians."""

import numpy as np

Pose = tuple[float, float, float]         # (x, y, theta); theta = 0 along the x axis, positive = left
Point = tuple[float, float]               # (x, y)
Cell = tuple[int, int]                    # (row, col), starting at 0
Velocity = tuple[float, float]            # (v, omega) in m/s and rad/s
WheelRates = tuple[float, float]          # (omega_L, omega_R) in rad/s
Rect = tuple[float, float, float, float]  # (x_min, y_min, x_max, y_max), a wall or an obstacle

RayDistances = list[float]  # one per ray, from the robot's center, in config.py's ray order; math.inf = no hit
Path = list[Cell]           # from the robot's cell to the goal cell

OccupancyGrid = np.ndarray  # integers, indexed [row, col]: 0 = unknown, 1 = free, 2 = occupied
PlanningGrid = np.ndarray   # booleans, indexed [row, col]: True = blocked


class Building:
    """What the robot knows from the start. Contains no obstacles."""

    def __init__(self, width: float, height: float, walls: list[Rect], start_pose: Pose, goal: Point):
        self.width = width
        self.height = height
        self.walls = walls
        self.start_pose = start_pose
        self.goal = goal
