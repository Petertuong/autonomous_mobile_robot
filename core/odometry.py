"""R2 odometry: simulated encoders with noise and estimated pose update."""

import random

from core.kinematics import forward_kinematics, integrate_pose
from core.types import Pose, Velocity, WheelRates


def read_encoders(wheel_rates: WheelRates, noise_std: float,
                  rng: random.Random) -> WheelRates:
    """R2 simulated wheel encoders: true wheel rates + multiplicative noise.

    Inputs:
        wheel_rates: true (omega_L, omega_R) wheel angular rates (rad/s)
        noise_std: standard deviation of the relative noise (0 = no noise)
        rng: seeded random.Random generator
    Returns:
        (measured_L, measured_R): noisy wheel angular rates (rad/s)
    """
    omega_l, omega_r = wheel_rates
    e_left = rng.gauss(0.0, noise_std) if noise_std > 0 else 0.0
    e_right = rng.gauss(0.0, noise_std) if noise_std > 0 else 0.0
    return omega_l * (1.0 + e_left), omega_r * (1.0 + e_right)


def update_estimated_pose(pose: Pose, encoder_rates: WheelRates, r: float,
                          L: float, dt: float) -> tuple[Pose, Velocity]:
    """R2 update the estimated pose from the noisy encoder rates.

    Inputs:
        pose: previous estimated pose (x, y, theta)
        encoder_rates: noisy (omega_L, omega_R) encoder rates (rad/s)
        r: wheel radius (m)
        L: distance between the two wheels, wheelbase (m)
        dt: tick duration (s)
    Returns:
        (new_pose, velocity): new estimated pose (x, y, theta) and estimated
        body (v, omega) computed from the encoder rates
    """
    velocity = forward_kinematics(encoder_rates, r, L)
    return integrate_pose(pose, velocity, dt), velocity
