"""ROBOT'S MAP (R3): three-state occupancy grid, ray marking and inflation.

States: 0 = unknown, 1 = free, 2 = occupied.
The grid is built only from the known building walls and from sensor rays;
it never reads the true World.
"""

import math

UNKNOWN = 0
FREE = 1
OCCUPIED = 2


class OccupancyGrid:
    """The robot's map: an occupancy grid built from walls and sensor rays."""

    def __init__(self, p, walls):
        """Create the occupancy grid and mark the known walls as occupied.

        Inputs:
            p: parameter dict (cell, map_w, map_h)
            walls: list of known wall rectangles (x_min, y_min, x_max, y_max)
        Returns:
            None; stores cells (rows x cols, 0 unknown, 1 free, 2 occupied)
        """
        self.cell = p["cell"]
        self.map_w = p["map_w"]
        self.map_h = p["map_h"]
        self.cols = int(math.ceil(self.map_w / self.cell))
        self.rows = int(math.ceil(self.map_h / self.cell))
        self.cells = [[UNKNOWN] * self.cols for _ in range(self.rows)]
        self.known_walls = set()
        # Known walls are occupied from the start and are never overwritten.
        for row in range(self.rows):
            for col in range(self.cols):
                cx, cy = self.cell_to_point((row, col))
                for xmin, ymin, xmax, ymax in walls:
                    if xmin <= cx <= xmax and ymin <= cy <= ymax:
                        self.cells[row][col] = OCCUPIED
                        self.known_walls.add((row, col))
                        break

    # ------------------------------------------------------------------
    def point_to_cell(self, x, y):
        """Convert a world point to its grid cell.

        Inputs:
            x, y: point in m
        Returns:
            cell (row, col) of whole numbers (may be outside the map)
        """
        col = int(math.floor(x / self.cell))
        row = int(math.floor(y / self.cell))
        return row, col

    def cell_to_point(self, cell):
        """Return the centre point of a grid cell.

        Inputs:
            cell: (row, col) of whole numbers
        Returns:
            (x, y): cell centre in m
        """
        row, col = cell
        return (col + 0.5) * self.cell, (row + 0.5) * self.cell

    def in_bounds(self, cell):
        """Check whether a cell lies inside the grid.

        Inputs:
            cell: (row, col) of whole numbers
        Returns:
            True if the cell is inside the grid, else False
        """
        row, col = cell
        return 0 <= row < self.rows and 0 <= col < self.cols

    # ------------------------------------------------------------------
    def _mark_free(self, x, y):
        """Mark the cell containing (x, y) as free (unless it is a wall/hit).

        Inputs:
            x, y: point in m
        Returns:
            None; updates self.cells in place
        """
        cell = self.point_to_cell(x, y)
        if not self.in_bounds(cell) or cell in self.known_walls:
            return
        if self.cells[cell[0]][cell[1]] != OCCUPIED:
            self.cells[cell[0]][cell[1]] = FREE

    def _mark_occupied(self, x, y):
        """Mark the cell containing (x, y) as occupied.

        Inputs:
            x, y: point in m
        Returns:
            None; updates self.cells in place (out-of-bounds points ignored)
        """
        cell = self.point_to_cell(x, y)
        if not self.in_bounds(cell):
            return
        self.cells[cell[0]][cell[1]] = OCCUPIED

    def update(self, pose, angles, ranges, max_range):
        """R3 mark free cells along each ray and occupied cells at hits.

        Inputs:
            pose: estimated pose (x, y, theta) the rays start from
            angles: ray angles relative to theta (rad)
            ranges: measured distance per ray (m); max_range means no hit
            max_range: maximum sensor range (m)
        Returns:
            None; updates self.cells in place (known walls are untouched)
        """
        x, y, theta = pose
        half_step = self.cell * 0.5
        for rel_angle, d in zip(angles, ranges):
            angle = theta + rel_angle
            dx, dy = math.cos(angle), math.sin(angle)
            hit = d < max_range - 1e-9
            travel = min(d, max_range)
            n = int(travel / half_step)
            for i in range(1, n + 1):
                dist = i * half_step
                if hit and dist >= d:
                    break
                self._mark_free(x + dx * dist, y + dy * dist)
            if hit:
                # Tiny nudge along the ray so the hit lands inside the obstacle.
                self._mark_occupied(x + dx * (d + 1e-3), y + dy * (d + 1e-3))

    # ------------------------------------------------------------------
    def planning_grid(self, body_radius, margin):
        """R3 inflation: build the planning grid from the occupancy grid.

        Inputs:
            body_radius: robot body radius (m)
            margin: extra safety clearance (m)
        Returns:
            2D bool array [row][col]: True where a cell is blocked (occupied
            or within body_radius + margin of an occupied cell)
        """
        inflate = int(math.ceil((body_radius + margin) / self.cell))
        blocked = [[False] * self.cols for _ in range(self.rows)]
        offsets = []
        for dr in range(-inflate, inflate + 1):
            for dc in range(-inflate, inflate + 1):
                if (dr * self.cell) ** 2 + (dc * self.cell) ** 2 <= \
                   (body_radius + margin) ** 2 + 1e-9:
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
