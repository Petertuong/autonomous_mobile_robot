"""Estimates the pose from the encoder readings. Owner: Tuong."""

from data_shapes import Pose, Velocity, WheelRates


def update_pose(pose: Pose, encoder_rates: WheelRates, dt: float) -> tuple[Pose, Velocity]:
    """Move the last estimated pose by the motion that the encoders measured.

    Returns: the new estimated (x, y, theta), and the measured (v, omega).
    Written by: Tuong
    """
    raise NotImplementedError
