"""R1 checks for forward/inverse kinematics."""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from robot import forward_kinematics, inverse_kinematics, integrate_pose


R = 0.05
L = 0.20


def test_equal_speeds_go_straight():
    """R1: equal wheel speeds give v=0.2 and omega=0.

    Inputs: none
    Returns: None; asserts forward kinematics values
    """
    v, omega = forward_kinematics(0.2, 0.2, R, L)
    assert math.isclose(v, 0.2)
    assert math.isclose(omega, 0.0)


def test_opposite_speeds_spin_in_place():
    """R1: equal but opposite wheel speeds give v=0 and non-zero omega.

    Inputs: none
    Returns: None; asserts forward kinematics values
    """
    v, omega = forward_kinematics(-0.2, 0.2, R, L)
    assert math.isclose(v, 0.0)
    assert not math.isclose(omega, 0.0)


def test_inverse_forward_round_trip():
    """R1: inverse then forward kinematics returns the same (v, omega).

    Inputs: none
    Returns: None; asserts round-trip values within 1e-12
    """
    for v in (-0.3, 0.0, 0.4):
        for omega in (-1.0, 0.0, 0.7):
            vl, vr = inverse_kinematics(v, omega, R, L)
            v2, omega2 = forward_kinematics(vl, vr, R, L)
            assert math.isclose(v, v2, abs_tol=1e-12)
            assert math.isclose(omega, omega2, abs_tol=1e-12)


def test_integrate_straight_line():
    """R1: at theta=0, a straight integration moves only along +x.

    Inputs: none
    Returns: None; asserts integrated pose values
    """
    pose = (0.0, 0.0, 0.0)
    x, y, theta = integrate_pose(pose, 0.2, 0.0, 1.0)
    assert math.isclose(x, 0.2)
    assert math.isclose(y, 0.0)
    assert math.isclose(theta, 0.0)


def test_integrate_spin_in_place():
    """R1: with v=0 and omega>0 the position stays fixed and theta grows.

    Inputs: none
    Returns: None; asserts integrated pose values
    """
    pose = (1.0, 2.0, 0.0)
    x, y, theta = integrate_pose(pose, 0.0, 1.0, 0.5)
    assert math.isclose(x, 1.0)
    assert math.isclose(y, 2.0)
    assert math.isclose(theta, 0.5)


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
