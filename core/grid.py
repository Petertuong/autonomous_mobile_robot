"""ROBOT'S MAP (R3): three-state occupancy grid, ray marking and inflation.

States: 0 = unknown, 1 = free, 2 = occupied.
The grid is built only from the known building walls and from sensor rays;
it never reads the true World.

Ray marking uses exact grid-line crossings (ported from the team's
robot/grid.py) so every cell a ray passes through is updated, then hit
cells are written last and known walls are re-applied.
"""

import math

from core.types import (
    Cell,
    Grid,
    Params,
    PlanningGrid,
    Point,
    Pose,
    Rect,
)

UNKNOWN = 0
FREE = 1
OCCUPIED = 2
HIT_STEP = 1e-6          # m, pushes a hit point just inside its cell


def snap_and_clamp_point(x: float, y: float, params: Params) -> Point:
    """Clamp a picked map point inside the walls and snap it to the grid.

    Inputs:
        x, y: clicked world coordinates in metres
        params: parameter dict (map_w, map_h, wall_t, body_radius, margin, cell)
    Returns:
        (sx, sy) rounded world coordinates kept clear of the outer walls
    """
    clearance = (params["wall_t"] + params["body_radius"]
                 + params["margin"])
    cell = params["cell"]
    min_x = math.ceil(clearance / cell) * cell
    max_x = math.floor((params["map_w"] - clearance) / cell) * cell
    min_y = math.ceil(clearance / cell) * cell
    max_y = math.floor((params["map_h"] - clearance) / cell) * cell
    sx = round(x / cell) * cell
    sy = round(y / cell) * cell
    sx = max(min_x, min(max_x, sx))
    sy = max(min_y, min(max_y, sy))
    return round(sx, 6), round(sy, 6)


def _count_cells(length: float, cell: float) -> int:
    """Return how many grid cells are needed to cover a length.

    Inputs:
        length: length in metres
        cell: cell side length in metres
    Returns:
        integer number of cells (ceiling of length / cell)
    """
    return int(math.ceil(round(length / cell, 2)))


def _cells_along_ray(start: Point, direction: Point, length: float,
                     cell: float) -> list[Cell]:
    """Find every grid cell a ray passes through, using grid-line crossings.

    Inputs:
        start: ray origin (x, y) in metres
        direction: unit ray direction (dx, dy)
        length: ray length in metres
        cell: cell side length in metres
    Returns:
        list of cells (row, col) crossed by the ray, in order
    """
    crossings = [0.0, length]
    for position, step in zip(start, direction):
        if step != 0:
            low, high = sorted((position, position + step * length))
            lines = range(math.ceil(low / cell),
                          math.floor(high / cell) + 1)
            crossings += [(line * cell - position) / step for line in lines]
    crossings = sorted(min(max(t, 0.0), length) for t in crossings)

    cells = []
    for t1, t2 in zip(crossings, crossings[1:]):
        if t2 - t1 > HIT_STEP:
            middle = (t1 + t2) / 2.0
            x = start[0] + middle * direction[0]
            y = start[1] + middle * direction[1]
            cells.append((
                int(math.floor(round(y / cell, 9))),
                int(math.floor(round(x / cell, 9))),
            ))
    return cells


class OccupancyGrid:
    """The robot's map: an occupancy grid built from walls and sensor rays."""

    def __init__(self, p: Params, walls: list[Rect]) -> None:
        """Create the occupancy grid and mark the known walls as occupied.

        Inputs:
            p: parameter dict (cell, map_w, map_h)
            walls: list of known wall rectangles (x_min, y_min, x_max, y_max)
        Returns:
            None; stores cells (rows x cols, 0 unknown, 1 free, 2 occupied)
            and a known_walls mask
        """
        self.cell = p["cell"]
        self.map_w = p["map_w"]
        self.map_h = p["map_h"]
        self.cols = int(math.ceil(self.map_w / self.cell))
        self.rows = int(math.ceil(self.map_h / self.cell))
        self.cells = [[UNKNOWN] * self.cols for _ in range(self.rows)]
        self.known_walls = [[False] * self.cols for _ in range(self.rows)]
        self._known_wall_cells = []
        # Known walls are occupied from the start and are never overwritten.
        for row in range(self.rows):
            for col in range(self.cols):
                cx, cy = self.cell_to_point((row, col))
                for xmin, ymin, xmax, ymax in walls:
                    if xmin <= cx <= xmax and ymin <= cy <= ymax:
                        self.cells[row][col] = OCCUPIED
                        self.known_walls[row][col] = True
                        self._known_wall_cells.append((row, col))
                        break

    # ------------------------------------------------------------------
    def point_to_cell(self, x: float, y: float) -> Cell:
        """Convert a world point to its grid cell.

        Inputs:
            x, y: point in m
        Returns:
            cell (row, col) of whole numbers (may be outside the map)
        """
        col = int(math.floor(round(x / self.cell, 9)))
        row = int(math.floor(round(y / self.cell, 9)))
        return row, col

    def cell_to_point(self, cell: Cell) -> Point:
        """Return the centre point of a grid cell.

        Inputs:
            cell: (row, col) of whole numbers
        Returns:
            (x, y): cell centre in m
        """
        row, col = cell
        return (col + 0.5) * self.cell, (row + 0.5) * self.cell

    def in_bounds(self, cell: Cell) -> bool:
        """Check whether a cell lies inside the grid.

        Inputs:
            cell: (row, col) of whole numbers
        Returns:
            True if the cell is inside the grid, else False
        """
        row, col = cell
        return 0 <= row < self.rows and 0 <= col < self.cols

    # ------------------------------------------------------------------
    def update(self, pose: Pose, angles: list[float], ranges: list[float],
               max_range: float) -> None:
        """R3 mark free cells along each ray and occupied cells at hits.

        Exact grid-line crossing traversal: free cells are written first,
        hit cells last (so a cell passed by one ray and hit by another ends
        occupied), then known walls are re-applied so they never change.

        Inputs:
            pose: estimated pose (x, y, theta) the rays start from
            angles: ray angles relative to theta (rad)
            ranges: measured distance per ray (m); max_range means no hit
            max_range: maximum sensor range (m)
        Returns:
            None; updates self.cells in place (known walls stay occupied)
        """
        x, y, theta = pose
        longest = (self.rows + self.cols) * self.cell
        passed: list[Cell] = []
        hits: list[Cell] = []
        for rel_angle, distance in zip(angles, ranges):
            angle = theta + rel_angle
            direction = (math.cos(angle), math.sin(angle))
            hit = distance < max_range - 1e-9
            length = min(distance, max_range, longest)
            passed += _cells_along_ray((x, y), direction, length, self.cell)
            if hit:
                reach = distance + HIT_STEP
                hx = x + reach * direction[0]
                hy = y + reach * direction[1]
                hits.append((int(math.floor(round(hy / self.cell, 9))),
                             int(math.floor(round(hx / self.cell, 9)))))

        for cells, state in ((passed, FREE), (hits, OCCUPIED)):
            for row, col in cells:
                if 0 <= row < self.rows and 0 <= col < self.cols:
                    self.cells[row][col] = state
        for row, col in self._known_wall_cells:
            self.cells[row][col] = OCCUPIED

    # ------------------------------------------------------------------
    def planning_grid(self, body_radius: float,
                      margin: float) -> PlanningGrid:
        """R3 inflation: build the planning grid from the occupancy grid.

        Inputs:
            body_radius: robot body radius (m)
            margin: extra safety clearance (m)
        Returns:
            2D bool array [row][col]: True where a cell is blocked (occupied
            or within ceil((body_radius + margin) / cell) cells of an
            occupied cell, measured straight between cell centres)
        """
        n = int(math.ceil((body_radius + margin) / self.cell))
        blocked = [[False] * self.cols for _ in range(self.rows)]
        offsets = []
        for dr in range(-n, n + 1):
            for dc in range(-n, n + 1):
                if dr * dr + dc * dc <= n * n:
                    offsets.append((dr, dc))
        for row in range(self.rows):
            for col in range(self.cols):
                if self.cells[row][col] != OCCUPIED:
                    continue
                for dr, dc in offsets:
                    r, c = row + dr, col + dc
                    if 0 <= r < self.rows and 0 <= c < self.cols:
                        blocked[r][c] = True
        return blocked
