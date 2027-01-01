"""ROBOT'S PLANNER (R4): BFS path on the inflated planning grid."""

from collections import deque

# 8-connected neighbours: (d_row, d_col)
NEIGHBOURS = [
    (-1, 0), (1, 0), (0, -1), (0, 1),
    (-1, -1), (-1, 1), (1, -1), (1, 1),
]


def plan_path(planning_grid, start, goal):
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


def nearest_unblocked(planning_grid, cell):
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


def path_blocked(path, planning_grid):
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
