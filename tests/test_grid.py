"""R3 map checks: ray marking, walls, inflation and point snapping."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from core.grid import (
    FREE,
    OCCUPIED,
    UNKNOWN,
    OccupancyGrid,
    snap_and_clamp_point,
)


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
    """R3: a no-hit ray marks free cells to max_range and no occupied cell.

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
    """R3: planning-grid inflation blocks cells within radius + margin + half cell.

    Inputs: none
    Returns: None; asserts blocked cells around one occupied cell
    """
    p = _params()
    grid = OccupancyGrid(p, [])
    grid.cells[10][10] = OCCUPIED
    pg = grid.planning_grid(0.2, 0.05)
    assert pg[10][10] is True
    assert pg[10][12] is True     # 0.2 m away, inside 0.3 m
    assert pg[10][14] is False    # 0.4 m away, outside 0.3 m


def test_snap_and_clamp_point():
    """Map-picker points snap to the 0.1 m grid and stay inside the walls.

    Inputs: none
    Returns: None; asserts snapping and clamping behaviour
    """
    p = _params()
    assert snap_and_clamp_point(1.04, 1.06, p) == (1.0, 1.1)
    assert snap_and_clamp_point(-5.0, -5.0, p) == (0.5, 0.5)
    assert snap_and_clamp_point(99.0, 99.0, p) == (9.5, 9.5)


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
