"""Safety stop, always active. Uses only the raw ray distances. Owner: Tuong."""

from config import body_radius, margin
from data_shapes import RayDistances


def apply_safety_stop(
    v: float, omega: float, ray_distances: RayDistances, dt: float
) -> tuple[float, float, bool]:
    """Set v to 0 if any ray is too short. Keeps omega, because turning on the spot is always allowed.

    Every ray counts as the driving direction: all of them point forward, at most 45 degrees to the side,
    so driving forward always brings the robot closer to what they hit.

    Returns: v, omega, and True if the stop fired.
    Written by: Tuong
    """
    # from the robot's center: its body, the margin, and the distance driven in this tick
    stop_distance = body_radius + margin + v * dt

    if v > 0 and min(ray_distances) < stop_distance:
        return 0.0, omega, True
    return v, omega, False
