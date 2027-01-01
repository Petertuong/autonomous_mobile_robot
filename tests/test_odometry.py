"""R2 odometry checks: zero-noise estimate matches the true pose."""

import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from core.kinematics import forward_kinematics, integrate_pose
from core.odometry import read_encoders, update_estimated_pose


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
    rates = (4.0, 5.0)
    for _ in range(100):
        true_pose = integrate_pose(true_pose,
                                   forward_kinematics(rates, r, L), dt)
        measured = read_encoders(rates, 0.0, rng)
        est_pose, _ = update_estimated_pose(est_pose, measured, r, L, dt)
        for a, b in zip(true_pose, est_pose):
            assert abs(a - b) < 1e-9


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
