"""Safety stop, always active. Uses only the raw ray distances. Owner: Tuong."""

from data_shapes import RayDistances


def apply_safety_stop(
    v: float, omega: float, ray_distances: RayDistances, dt: float
) -> tuple[float, float, bool]:
    """Set v to 0 if a ray in the driving direction is too short. Keeps omega.

    Returns: v, omega, and True if the stop fired.
    Written by: Tuong
    """
    raise NotImplementedError
