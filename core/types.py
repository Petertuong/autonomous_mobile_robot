"""Shared type aliases for readable robot-logic signatures.

No logic lives here; these aliases make function annotations read like the
design document (Pose, Point, Cell, Path, ...).
"""

from typing import TypeAlias

Pose: TypeAlias = tuple[float, float, float]          # (x, y, theta)
Point: TypeAlias = tuple[float, float]                # (x, y)
Velocity: TypeAlias = tuple[float, float]             # (v, omega)
WheelRates: TypeAlias = tuple[float, float]           # (omega_L, omega_R) rad/s
RayDistances: TypeAlias = list[float]                 # one per ray (m); max_range = no hit
Rect: TypeAlias = tuple[float, float, float, float]   # (xmin, ymin, xmax, ymax)
Cell: TypeAlias = tuple[int, int]                     # (row, col)
Path: TypeAlias = list[Cell]                          # cells from start to goal
Grid: TypeAlias = list[list[int]]                     # occupancy grid states
PlanningGrid: TypeAlias = list[list[bool]]            # True = blocked
Params: TypeAlias = dict[str, float | int]            # config.DEFAULTS copy
