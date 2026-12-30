"""Turns towards the next path point and drives to it. Owner: Tuong."""

from data_shapes import Point, Pose, RayDistances, Rect, Velocity


def choose_velocity(
    pose: Pose,
    velocity: Velocity,
    target: Point,
    ray_distances: RayDistances,
    walls: list[Rect],
    dt: float,
) -> Velocity | None:
    """Turn towards the target and drive to it. Same inputs and outputs as dwa.py.

    Returns: (v, omega) in m/s and rad/s, or None when no arc is free.
    Written by: Tuong
    """
    raise NotImplementedError
