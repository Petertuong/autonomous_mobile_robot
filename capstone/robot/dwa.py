"""Dynamic Window Approach controller. Owner: Tuong."""

from data_shapes import Point, Pose, RayDistances, Rect, Velocity


def choose_velocity(
    pose: Pose,
    velocity: Velocity,
    target: Point,
    ray_distances: RayDistances,
    walls: list[Rect],
    dt: float,
) -> Velocity | None:
    """Choose the best reachable motion that hits nothing. Same inputs and outputs as simple_controller.py.

    Returns: (v, omega) in m/s and rad/s, or None when no arc is free.
    Written by: Tuong
    """
    raise NotImplementedError
