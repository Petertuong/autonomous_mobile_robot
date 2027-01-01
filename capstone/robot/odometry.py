"""Estimates the pose from the encoder readings. Owner: Tuong."""

from data_shapes import Pose, Velocity, WheelRates
from kinematics import forward_kinematics, integrate_pose

def update_pose(pose: Pose, encoder_rates: WheelRates, dt: float) -> tuple[Pose, Velocity]:
    """Move the last estimated pose by the motion that the encoders measured (noise included)

    Returns: the new estimated (x, y, theta), and the measured (v, omega).
    Written by: Tuong
    """
    v, w = forward_kinematics(encoder_rates)

    new_pose = integrate_pose(pose, (v, w), dt)

    return new_pose, (v, w)
    
