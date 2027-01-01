"""R1 checks for forward/inverse kinematics, wheel-rate capping and integration."""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from core.kinematics import (
    forward_kinematics,
    integrate_pose,
    inverse_kinematics,
    limit_wheel_speeds,
)

R = 0.05
L = 0.20


def test_equal_rates_go_straight():
    """R1: equal wheel rates give v=r*rate and omega=0.

    Inputs: none
    Returns: None; asserts forward kinematics values
    """
    v, omega = forward_kinematics((4.0, 4.0), R, L)
    assert math.isclose(v, 0.2)
    assert math.isclose(omega, 0.0)


def test_opposite_rates_spin_in_place():
    """R1: equal but opposite wheel rates give v=0 and non-zero omega.

    Inputs: none
    Returns: None; asserts forward kinematics values
    """
    v, omega = forward_kinematics((-4.0, 4.0), R, L)
    assert math.isclose(v, 0.0)
    assert math.isclose(omega, 2.0)


def test_limit_wheel_speeds_caps_both_equally():
    """R1: rates above max_wheel_speed are scaled equally to preserve ratio.

    Inputs: none
    Returns: None; asserts capped rates
    """
    assert limit_wheel_speeds((4.0, 8.0), 12.0) == (4.0, 8.0)
    capped = limit_wheel_speeds((20.0, 10.0), 12.0)
    assert math.isclose(capped[0], 12.0)
    assert math.isclose(capped[1], 6.0)
    capped_neg = limit_wheel_speeds((-30.0, 5.0), 12.0)
    assert math.isclose(capped_neg[0], -12.0)
    assert math.isclose(capped_neg[1], 2.0)


def test_inverse_forward_round_trip():
    """R1: inverse then forward kinematics returns the same (v, omega).

    Inputs: none
    Returns: None; asserts round-trip values within 1e-12
    """
    for velocity in ((-0.3, -1.0), (0.0, 0.0), (0.4, 0.7)):
        rates = inverse_kinematics(velocity, R, L)
        v2, omega2 = forward_kinematics(rates, R, L)
        assert math.isclose(velocity[0], v2, abs_tol=1e-12)
        assert math.isclose(velocity[1], omega2, abs_tol=1e-12)


def test_integrate_straight_line():
    """R1: at theta=0, a straight integration moves only along +x.

    Inputs: none
    Returns: None; asserts integrated pose values
    """
    pose = integrate_pose((0.0, 0.0, 0.0), (0.2, 0.0), 1.0)
    assert math.isclose(pose[0], 0.2)
    assert math.isclose(pose[1], 0.0)
    assert math.isclose(pose[2], 0.0)


def test_integrate_spin_in_place():
    """R1: with v=0 and omega>0 the position stays fixed and theta grows.

    Inputs: none
    Returns: None; asserts integrated pose values
    """
    pose = integrate_pose((1.0, 2.0, 0.0), (0.0, 1.0), 0.5)
    assert math.isclose(pose[0], 1.0)
    assert math.isclose(pose[1], 2.0)
    assert math.isclose(pose[2], 0.5)


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
