"""Robot control helpers: simple path-point controller and safety stop."""

import math

from core.kinematics import wrap_angle
from core.types import Point, Pose, Velocity


def controller_step(pose: Pose, target: Point, v_max: float, omega_max: float,
                    k_theta: float) -> Velocity:
    """Simple controller: choose (v, omega) to drive pose toward a point.

    Inputs:
        pose: current estimated pose (x, y, theta)
        target: target point (x, y) in m
        v_max: maximum forward speed (m/s)
        omega_max: maximum turn rate (rad/s)
        k_theta: proportional gain on heading error
    Returns:
        (v, omega): wanted body linear speed (m/s) and turn rate (rad/s)
    """
    x, y, theta = pose
    dx = target[0] - x
    dy = target[1] - y
    dist = math.hypot(dx, dy)
    if dist < 1e-9:
        return 0.0, 0.0
    err = wrap_angle(math.atan2(dy, dx) - theta)
    omega = max(-omega_max, min(omega_max, k_theta * err))
    if abs(err) > math.pi / 2.0:
        # target is behind: turn on the spot first
        v = 0.0
    else:
        v = v_max * max(0.0, 1.0 - abs(err) / (math.pi / 2.0))
    return v, omega


def apply_safety_stop(v: float, omega: float, angles: list[float],
                      ranges: list[float], body_radius: float, margin: float,
                      dt: float) -> tuple[float, float, bool]:
    """Safety stop: override linear speed when raw rays are too close.

    Inputs:
        v: controller wanted linear speed (m/s)
        omega: controller wanted turn rate (rad/s)
        angles: sensor ray angles relative to heading (rad)
        ranges: raw range readings from the true world (m)
        body_radius: robot body radius (m)
        margin: extra safety clearance (m)
        dt: tick duration (s)
    Returns:
        (v_safe, omega, fired): safe linear speed (may be 0), unchanged turn
        rate, and True if the safety stop fired this tick
    """
    fired = False
    stop_dist = body_radius + margin + abs(v) * dt
    forward_ranges = [
        d for a, d in zip(angles, ranges)
        if abs(wrap_angle(a)) <= math.pi / 4.0 + 1e-9
    ]
    if forward_ranges and min(forward_ranges) < stop_dist:
        v = 0.0
        fired = True
    if ranges and min(ranges) < body_radius + margin:
        v = 0.0
        fired = True
    return v, omega, fired
