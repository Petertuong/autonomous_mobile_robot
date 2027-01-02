"""Wavefront planner. Reads only the planning grid. Owner: Phat."""

from collections import deque

import numpy as np

from data_shapes import Cell, Path, PlanningGrid


def plan_path(planning_grid: PlanningGrid, start_cell: Cell, goal_cell: Cell) -> Path | None:
    """Plan a path from the start cell to the goal cell with wavefront.
    Each cell has 8 neighbors. If the start cell is blocked by inflation, the path starts at the
    nearest unblocked cell instead, and the robot must drive there first.
    """
    rows, cols = planning_grid.shape
    if not all(0 <= row < rows and 0 <= col < cols for row, col in (start_cell, goal_cell)):
        return None
    if planning_grid[goal_cell]:
        return None

    values = wavefront_values(planning_grid, goal_cell)
    cell = start_cell
    if planning_grid[cell]:
        # Checking the nearest unblocked cell from the start cell. If blocked, uses the nearest unblocked cell as the new start cell
        def start_score(c):
            distance = (c[0] - start_cell[0]) ** 2 + (c[1] - start_cell[1]) ** 2
            steps_to_goal = values.get(c, float("inf"))
            return distance, steps_to_goal

        free_cells = [(int(row), int(col)) for row, col in np.argwhere(~planning_grid)]
        cell = min(free_cells, key=start_score)
    if cell not in values:
        return None

    path = [cell]
    while cell != goal_cell:
        # Lowest value, straight steps prioritized 
        def step_score(n):
            is_diagonal = n[0] != cell[0] and n[1] != cell[1]
            return values[n], is_diagonal

        cell = min(free_neighbors(cell, planning_grid), key=step_score)
        path.append(cell)
    return path


def path_blocked(path: Path, planning_grid: PlanningGrid) -> bool:
    """Check whether any cell of the path is blocked"""
    return any(bool(planning_grid[cell]) for cell in path)


def free_neighbors(cell: Cell, planning_grid: PlanningGrid) -> list[Cell]:
    """Find the unblocked cells among the 8 around the cell"""
    rows, cols = planning_grid.shape

    # Checking if it in planning grid
    def is_free(row, col):
        return 0 <= row < rows and 0 <= col < cols and not planning_grid[row, col] 

    row, col = cell
    neighbors = []
    for d_row in (-1, 0, 1):
        for d_col in (-1, 0, 1):
            if (d_row, d_col) == (0, 0):
                continue  # the cell itself
            if (
                is_free(row + d_row, col + d_col)
                and is_free(row + d_row, col)
                and is_free(row, col + d_col)
            ):
                neighbors.append((row + d_row, col + d_col))
    return neighbors #return líst of free neighbors


def wavefront_values(planning_grid: PlanningGrid, goal_cell: Cell) -> dict[Cell, int]:
    """Spread outwards from the goal, which has the value 0. Each step adds 1"""
    values = {goal_cell: 0}
    queue = deque([goal_cell])
    #BFS algorithm 
    while queue:
        cell = queue.popleft()
        for n in free_neighbors(cell, planning_grid):
            if n not in values:
                values[n] = values[cell] + 1
                queue.append(n)
    return values
