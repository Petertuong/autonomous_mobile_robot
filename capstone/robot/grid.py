"""The robot's map: occupancy grid and inflated planning grid. Owner: Phat."""

import math

import numpy as np

import config
from data_shapes import Building, Cell, PlanningGrid, Point, Pose, RayDistances


class Grid:
    """The robot's map of the building.

    Attributes:
        cells: the OccupancyGrid
        known_walls: booleans, same shape as cells, True = part of a known wall
    """

    def __init__(self, building: Building):
        """Mark the known walls as occupied and every other cell as unknown"""
        rows, cols = _count_cells(building.height), _count_cells(building.width)
        self.known_walls = np.zeros((rows, cols), dtype=bool)
        for x_min, y_min, x_max, y_max in building.walls:
            first_row, first_col = point_to_cell((x_min, y_min))
            # Every cell the wall overlaps. Touching only a cell's edge does not count.
            self.known_walls[
                max(first_row, 0):max(_count_cells(y_max), 0),
                max(first_col, 0):max(_count_cells(x_max), 0),
            ] = True
        self.cells = np.where(self.known_walls, config.OCCUPIED, config.UNKNOWN)

    def update(self, pose: Pose, ray_distances: RayDistances) -> None:
        """Mark cells as free or occupied from the rays. Never overwrites known walls"""
        x, y, theta = pose
        # Longer than any line through the grid, so a ray without a hit ends outside it.
        longest = sum(self.cells.shape) * config.cell_size
        passed, hits = [], []
        for ray_angle, distance in zip(config.ray_angles, ray_distances, strict=True):
            direction = (math.cos(theta + ray_angle), math.sin(theta + ray_angle))
            length = min(distance, config.max_ray_range, longest)
            passed += _cells_along_ray((x, y), direction, length)
            if math.isfinite(distance):
                reach = distance + config.hit_step
                hits.append(point_to_cell((x + reach * direction[0], y + reach * direction[1])))

        # Hits are written last, so a cell that one ray passes and another hits ends up occupied.
        for cells, state in ((passed, config.FREE), (hits, config.OCCUPIED)):
            for row, col in cells:
                if 0 <= row < self.cells.shape[0] and 0 <= col < self.cells.shape[1]:
                    self.cells[row, col] = state
        self.cells[self.known_walls] = config.OCCUPIED

    def planning_grid(self) -> PlanningGrid:
        """Inflate the occupied cells by the robot's radius plus margin"""
        n = _count_cells(config.body_radius + config.margin)
        rows, cols = self.cells.shape
        padded = np.pad(self.cells == config.OCCUPIED, n)
        blocked = np.zeros((rows, cols), dtype=bool)
        # Shift the occupied cells by every offset within n cells, in a straight line.
        for d_row in range(-n, n + 1):
            for d_col in range(-n, n + 1):
                if d_row**2 + d_col**2 <= n**2:
                    blocked |= padded[n + d_row:n + d_row + rows, n + d_col:n + d_col + cols]
        return blocked


def point_to_cell(point: Point) -> Cell:
    """Find the cell that contains the point. The row comes from y, the column from x """
    x, y = point

    return (
        math.floor(round(y / config.cell_size, 9)), #rounding to accept the error
        math.floor(round(x / config.cell_size, 9)),
    )


def cell_to_point(cell: Cell) -> Point:
    """Find the center of the cell"""
    row, col = cell
    return ((col + 0.5) * config.cell_size, (row + 0.5) * config.cell_size)


def _count_cells(length: float) -> int:
    """Find how many cells are needed to cover the length in m"""
    return math.ceil(round(length / config.cell_size, 2))


def _cells_along_ray(start: Point, direction: Point, length: float) -> list[Cell]:
    """Find every cell that the ray passes through. direction has length 1 """
    # Distances along the ray at which it crosses a grid line, for x and then y.
    crossings = [0.0, length]
    for position, step in zip(start, direction):
        if step != 0:
            low, high = sorted((position, position + step * length))
            lines = range(math.ceil(low / config.cell_size), math.floor(high / config.cell_size) + 1)
            crossings += [(line * config.cell_size - position) / step for line in lines]
    crossings = sorted(min(max(t, 0.0), length) for t in crossings)

    # The midpoint identifies the cell that passes through by ray
    cells = []
    for t1, t2 in zip(crossings, crossings[1:]):
        if t2 - t1 > config.hit_step:  # skips the empty gap where a ray passes exactly through a corner
            middle = (t1 + t2) / 2
            cells.append(point_to_cell((start[0] + middle * direction[0], start[1] + middle * direction[1])))
    return cells
