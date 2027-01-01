"""Checks for R2 odometry, R3 map/inflation, R4 planner and the session loop."""

import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from planner import path_blocked, plan_path
from robot import (
    forward_kinematics,
    integrate_pose,
    read_encoders,
    update_estimated_pose,
)
from sensor_map import FREE, OCCUPIED, UNKNOWN, OccupancyGrid
from step import SimSession


def _params(**overrides):
    """Return a copy of config.DEFAULTS with optional overrides.

    Inputs:
        **overrides: parameter names and replacement values
    Returns:
        new parameter dict
    """
    p = dict(config.DEFAULTS)
    p.update(overrides)
    return p


def test_odometry_zero_noise_matches_true():
    """R2: with sigma=0 the estimated pose equals the true pose every tick.

    Inputs: none
    Returns: None; asserts the two poses stay within 1e-9 each tick
    """
    p = _params()
    r, L, dt = p["wheel_r"], p["wheel_l"], p["dt"]
    true_pose = (1.0, 1.0, 0.0)
    est_pose = true_pose
    rng = random.Random(123)
    for _ in range(100):
        v, omega = forward_kinematics(0.2, 0.25, r, L)
        true_pose = integrate_pose(true_pose, v, omega, dt)
        ml, mr = read_encoders(0.2, 0.25, 0.0, rng)
        est_pose, _, _ = update_estimated_pose(est_pose, ml, mr, r, L, dt)
        for a, b in zip(true_pose, est_pose):
            assert abs(a - b) < 1e-9


def test_ray_hit_marks_free_and_occupied():
    """R3: a ray hit marks cells before the hit free and the hit cell occupied.

    Inputs: none
    Returns: None; asserts cell states along one ray
    """
    p = _params()
    grid = OccupancyGrid(p, [])
    grid.update((1.0, 1.0, 0.0), [0.0], [0.55], p["max_range"])
    assert grid.cells[10][10] == FREE
    assert grid.cells[10][14] == FREE
    assert grid.cells[10][15] == OCCUPIED
    assert grid.cells[10][20] == UNKNOWN


def test_ray_no_hit_marks_free_up_to_max_range():
    """R3: a ray with no hit marks free cells up to max_range and no occupied cell.

    Inputs: none
    Returns: None; asserts ray cells free, beyond max_range unknown
    """
    p = _params(max_range=2.0)
    grid = OccupancyGrid(p, [])
    grid.update((1.0, 1.0, 0.0), [0.0], [p["max_range"]], p["max_range"])
    assert grid.cells[10][20] == FREE
    assert grid.cells[10][29] == FREE
    assert grid.cells[10][31] == UNKNOWN
    assert all(cell != OCCUPIED for cell in grid.cells[10])


def test_known_wall_is_never_overwritten():
    """R3: known wall cells stay occupied even after a free-ray update.

    Inputs: none
    Returns: None; asserts the wall cell remains occupied
    """
    p = _params()
    wall = (1.0, 1.0, 1.2, 1.2)
    grid = OccupancyGrid(p, [wall])
    wall_cell = grid.point_to_cell(1.1, 1.1)
    assert grid.cells[wall_cell[0]][wall_cell[1]] == OCCUPIED
    grid.update((0.5, 1.05, 0.0), [0.0], [p["max_range"]], p["max_range"])
    assert grid.cells[wall_cell[0]][wall_cell[1]] == OCCUPIED


def test_inflation_blocks_nearby_cells():
    """R3: planning-grid inflation blocks cells within body_radius + margin.

    Inputs: none
    Returns: None; asserts blocked cells around one occupied cell
    """
    p = _params()
    grid = OccupancyGrid(p, [])
    grid.cells[10][10] = OCCUPIED
    pg = grid.planning_grid(0.2, 0.05)
    assert pg[10][10] is True
    assert pg[10][12] is True     # 0.2 m away, inside 0.25 m
    assert pg[10][14] is False    # 0.4 m away, outside 0.25 m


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


def test_autonomous_default_reaches_goal():
    """Full loop: default parameters reach the goal with no collisions.

    Inputs: none
    Returns: None; asserts final status, goal proximity and zero collisions
    """
    session = SimSession(_params())
    while session.active:
        session.step()
    result = session.summary()
    assert result["status"] == "goal reached"
    assert result["collisions"] == 0
    assert result["pos_err"] < 0.5


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
