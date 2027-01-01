"""ROBOT'S PLANNER (R4): BFS path on the inflated planning grid."""

import math
from collections import deque

from core.types import Cell, Path, PlanningGrid, Point

# 8-connected neighbours: (d_row, d_col)
NEIGHBOURS = [
    (-1, 0), (1, 0), (0, -1), (0, 1),
    (-1, -1), (-1, 1), (1, -1), (1, 1),
]


def plan_path(planning_grid: PlanningGrid, start: Cell,
              goal: Cell) -> Path | None:
    """R4 breadth-first search for a path on the inflated planning grid.

    Inputs:
        planning_grid: 2D bool array [row][col], True = blocked
        start: start cell (row, col)
        goal: goal cell (row, col)
    Returns:
        list of cells [(row, col), ...] from start to goal, or None when
        no path exists (or start/goal is blocked/outside the grid)
    """
    rows = len(planning_grid)
    cols = len(planning_grid[0]) if rows else 0
    sr, sc = start
    gr, gc = goal
    if not (0 <= sr < rows and 0 <= sc < cols and
            0 <= gr < rows and 0 <= gc < cols):
        return None
    if planning_grid[sr][sc] or planning_grid[gr][gc]:
        return None
    previous = {start: None}
    queue = deque([start])
    while queue:
        current = queue.popleft()
        if current == goal:
            break
        r, c = current
        for dr, dc in NEIGHBOURS:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            if planning_grid[nr][nc]:
                continue
            if (nr, nc) in previous:
                continue
            # Do not cut a blocked corner diagonally.
            if dr != 0 and dc != 0:
                if planning_grid[r][c + dc] or planning_grid[r + dr][c]:
                    continue
            previous[(nr, nc)] = current
            queue.append((nr, nc))
    if goal not in previous:
        return None
    path = []
    node = goal
    while node is not None:
        path.append(node)
        node = previous[node]
    path.reverse()
    return path


def nearest_unblocked(planning_grid: PlanningGrid,
                      cell: Cell) -> Cell | None:
    """Find the nearest unblocked cell to `cell` (itself if already free).

    Handles the case where the robot's own cell is blocked by inflation.

    Inputs:
        planning_grid: 2D bool array [row][col], True = blocked
        cell: starting cell (row, col)
    Returns:
        nearest unblocked cell (row, col), or None if none exists
    """
    from collections import deque
    rows = len(planning_grid)
    cols = len(planning_grid[0]) if rows else 0
    r, c = cell
    if 0 <= r < rows and 0 <= c < cols and not planning_grid[r][c]:
        return cell
    seen = {cell}
    queue = deque([cell])
    while queue:
        r, c = queue.popleft()
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            if (nr, nc) in seen:
                continue
            if not planning_grid[nr][nc]:
                return nr, nc
            seen.add((nr, nc))
            queue.append((nr, nc))
    return None


def nearest_unblocked_goal(planning_grid: PlanningGrid, goal: Point,
                           cell: float, tolerance: float) -> Cell | None:
    """Find a reachable unblocked goal cell within tolerance of the goal point.

    When inflation blocks the exact goal cell (for example because a shifted
    occupancy cell near a wall inflates over it), plan to the closest
    unblocked cell whose centre still lies within the goal tolerance.

    Inputs:
        planning_grid: 2D bool array [row][col], True = blocked
        goal: goal point (x, y) in metres
        cell: occupancy-grid cell size in metres
        tolerance: goal tolerance in metres (target_tol)
    Returns:
        cell (row, col) to plan to, or None when no unblocked cell is close
        enough to the goal
    """
    rows = len(planning_grid)
    cols = len(planning_grid[0]) if rows else 0
    gr = int(math.floor(goal[1] / cell))
    gc = int(math.floor(goal[0] / cell))
    if 0 <= gr < rows and 0 <= gc < cols and not planning_grid[gr][gc]:
        return gr, gc
    radius = int(math.ceil(tolerance / cell)) + 1
    best = None
    best_dist = None
    for r in range(max(0, gr - radius), min(rows, gr + radius + 1)):
        for c in range(max(0, gc - radius), min(cols, gc + radius + 1)):
            if planning_grid[r][c]:
                continue
            cx = (c + 0.5) * cell
            cy = (r + 0.5) * cell
            dist = math.hypot(cx - goal[0], cy - goal[1])
            if dist <= tolerance + 1e-9 and (
                    best_dist is None or dist < best_dist):
                best = (r, c)
                best_dist = dist
    return best


def path_blocked(path: Path | None, planning_grid: PlanningGrid) -> bool:
    """Check whether a planned path is now blocked.

    Inputs:
        path: list of cells [(row, col), ...] or None
        planning_grid: 2D bool array [row][col], True = blocked
    Returns:
        True when the path is empty/None or any of its cells is blocked
    """
    if not path:
        return True
    return any(planning_grid[r][c] for r, c in path)
