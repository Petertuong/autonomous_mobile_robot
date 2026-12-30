"""Converts between wheel rates and robot motion. No drawing, no global state. Owner: Tuong."""

from data_shapes import Pose, Velocity, WheelRates


def inverse_kinematics(v: float, omega: float) -> WheelRates:
    """Find the wheel rates that give the wanted speed v (m/s) and turn rate omega (rad/s).

    Returns: (omega_L, omega_R) in rad/s, not capped.
    Written by: Tuong
    """
    raise NotImplementedError


def limit_wheel_speeds(wheel_rates: WheelRates) -> WheelRates:
    """Scale both rates by the same factor if either exceeds the maximum wheel speed.

    Returns: the capped (omega_L, omega_R) in rad/s.
    Written by: Tuong
    """
    raise NotImplementedError


def forward_kinematics(wheel_rates: WheelRates) -> Velocity:
    """Find the robot motion that the given wheel rates cause.

    Returns: (v, omega) in m/s and rad/s.
    Written by: Tuong
    """
    raise NotImplementedError


def integrate_pose(pose: Pose, v: float, omega: float, dt: float) -> Pose:
    """Move the pose by v and omega for dt seconds. Updates x and y before theta.

    Returns: the new (x, y, theta).
    Written by: Tuong
    """
    raise NotImplementedError
