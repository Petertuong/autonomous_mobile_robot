"""The robot's map: occupancy grid and inflated planning grid. Owner: Phat."""

from data_shapes import Building, Cell, PlanningGrid, Point, Pose, RayDistances


class Grid:
    """The robot's map of the building.

    Attributes:
        cells: the OccupancyGrid
    """

    def __init__(self, building: Building):
        """Mark the known walls as occupied and every other cell as unknown.

        Returns: a new Grid.
        Written by: Phat
        """
        raise NotImplementedError

    def update(self, pose: Pose, ray_distances: RayDistances) -> None:
        """Mark cells as free or occupied from the rays. Never overwrites known walls.

        Returns: nothing. Updates cells.
        Written by: Phat
        """
        raise NotImplementedError

    def planning_grid(self) -> PlanningGrid:
        """Inflate the occupied cells by the robot's radius plus margin. Doesn't change cells.

        Returns: a new grid where True means blocked.
        Written by: Phat
        """
        raise NotImplementedError


def point_to_cell(point: Point) -> Cell:
    """Find the cell that contains the point. The row comes from y, the column from x.

    Returns: (row, col).
    Written by: Phat
    """
    raise NotImplementedError


def cell_to_point(cell: Cell) -> Point:
    """Find the center of the cell.

    Returns: (x, y) in m.
    Written by: Phat
    """
    raise NotImplementedError
