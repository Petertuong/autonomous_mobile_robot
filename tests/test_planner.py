"""R4 planner checks: BFS path, no-path case and goal-cell fallback."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from core.planner import (
    nearest_unblocked_goal,
    path_blocked,
    plan_path,
)


def test_planner_finds_path_and_reports_no_path():
    """R4: BFS finds a path on free cells and returns None when blocked.

    Inputs: none
    Returns: None; asserts path endpoints/validity and None on blocked goal
    """
    grid = [[False] * 8 for _ in range(8)]
    for row in range(1, 7):
        grid[row][4] = True
    path = plan_path(grid, (0, 0), (7, 7))
    assert path is not None
    assert path[0] == (0, 0) and path[-1] == (7, 7)
    assert not path_blocked(path, grid)

    blocked_goal = [row[:] for row in grid]
    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        blocked_goal[6 + dr][6 + dc] = True
    assert plan_path(blocked_goal, (0, 0), (6, 6)) is None


def test_goal_cell_fallback_when_inflated():
    """R4: a blocked goal cell falls back to a nearby unblocked goal cell.

    Inputs: none
    Returns: None; asserts fallback cell choice and None when enclosed
    """
    grid = [[False] * 20 for _ in range(20)]
    goal = (1.05, 1.05)
    assert nearest_unblocked_goal(grid, goal, 0.1, 0.2) == (10, 10)
    grid[10][10] = True
    fallback = nearest_unblocked_goal(grid, goal, 0.1, 0.2)
    assert fallback is not None and fallback != (10, 10)
    cx = (fallback[1] + 0.5) * 0.1
    cy = (fallback[0] + 0.5) * 0.1
    assert ((cx - goal[0]) ** 2 + (cy - goal[1]) ** 2) ** 0.5 <= 0.2 + 1e-9
    for r in range(8, 14):
        for c in range(8, 14):
            grid[r][c] = True
    assert nearest_unblocked_goal(grid, goal, 0.1, 0.2) is None


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
