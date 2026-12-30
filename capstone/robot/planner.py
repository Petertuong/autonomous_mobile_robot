"""Wavefront planner. Reads only the planning grid. Owner: Phat."""

from data_shapes import Cell, Path, PlanningGrid


def plan_path(planning_grid: PlanningGrid, start_cell: Cell, goal_cell: Cell) -> Path | None:
    """Plan a path from the start cell to the goal cell with wavefront.

    Returns: the list of cells, or None when no path exists.
    Written by: Phat
    """
    raise NotImplementedError


def path_blocked(path: Path, planning_grid: PlanningGrid) -> bool:
    """Check whether any cell of the path is blocked.

    Returns: True if the path is blocked.
    Written by: Phat
    """
    raise NotImplementedError
