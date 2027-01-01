"""R1 kinematics: wheel angular rates <-> robot motion and pose integration.

WheelRates are (omega_L, omega_R) in rad/s.  r is wheel radius (m) and L is
the distance between the driven wheels (m).
"""

import math

from core.types import Pose, Velocity, WheelRates


def limit_wheel_speeds(wheel_rates: WheelRates,
                       max_wheel_speed: float) -> WheelRates:
    """Cap wheel angular rates at max_wheel_speed, scaling both equally.

    Inputs:
        wheel_rates: (omega_L, omega_R) in rad/s (uncapped)
        max_wheel_speed: highest allowed wheel angular rate (rad/s)
    Returns:
        (omega_L, omega_R) capped: if either exceeds max_wheel_speed, both
        are scaled by the same factor so the turn ratio is preserved
    """
    omega_l, omega_r = wheel_rates
    largest = max(abs(omega_l), abs(omega_r))
    if largest <= max_wheel_speed or largest == 0.0:
        return omega_l, omega_r
    factor = max_wheel_speed / largest
    return omega_l * factor, omega_r * factor


def forward_kinematics(wheel_rates: WheelRates, r: float, L: float) -> Velocity:
    """R1 forward kinematics: wheel angular rates -> body motion.

    Inputs:
        wheel_rates: (omega_L, omega_R) wheel angular rates in rad/s
        r: wheel radius (m)
        L: distance between the two wheels, wheelbase (m)
    Returns:
        (v, omega): robot body linear speed (m/s) and turn rate (rad/s)
    """
    omega_l, omega_r = wheel_rates
    v = r * (omega_r + omega_l) / 2.0
    omega = r * (omega_r - omega_l) / L
    return v, omega


def inverse_kinematics(velocity: Velocity, r: float, L: float) -> WheelRates:
    """R1 inverse kinematics: wanted body motion -> wheel angular rates.

    Inputs:
        velocity: wanted (v, omega) body linear speed (m/s) and turn rate (rad/s)
        r: wheel radius (m)
        L: distance between the two wheels, wheelbase (m)
    Returns:
        (omega_L, omega_R): wheel angular rates in rad/s (uncapped)
    """
    v, omega = velocity
    omega_l = (v - omega * L / 2.0) / r
    omega_r = (v + omega * L / 2.0) / r
    return omega_l, omega_r


def integrate_pose(pose: Pose, velocity: Velocity, dt: float) -> Pose:
    """R1 pose integration: move a pose by one tick.

    Inputs:
        pose: (x, y, theta) with x, y in m and theta in rad
        velocity: (v, omega) body linear speed (m/s) and turn rate (rad/s)
        dt: tick duration (s)
    Returns:
        new pose (x, y, theta) with x, y in m and theta in rad
    """
    x, y, theta = pose
    v, omega = velocity
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta += omega * dt
    return x, y, theta


def apply_wheel_rates(pose: Pose, wheel_rates: WheelRates, r: float, L: float,
                      dt: float) -> tuple[Pose, Velocity]:
    """R1 forward kinematics + pose integration in one step.

    Inputs:
        pose: (x, y, theta) with x, y in m and theta in rad
        wheel_rates: (omega_L, omega_R) wheel angular rates in rad/s
        r: wheel radius (m)
        L: distance between the two wheels, wheelbase (m)
        dt: tick duration (s)
    Returns:
        (new_pose, velocity): new pose (x, y, theta) and body (v, omega)
    """
    velocity = forward_kinematics(wheel_rates, r, L)
    return integrate_pose(pose, velocity, dt), velocity


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi].

    Inputs:
        a: angle in rad
    Returns:
        equivalent angle in rad within (-pi, pi]
    """
    return (a + math.pi) % (2.0 * math.pi) - math.pi
