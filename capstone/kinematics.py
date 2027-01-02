"""Converts between wheel rates and robot motion. No drawing, no global state. Owner: Tuong."""

from data_shapes import Pose, Velocity, WheelRates
from config import r, L

import numpy as np

def inverse_kinematics(velocity: Velocity) -> WheelRates:
    """Find the wheel rates that give the wanted speed v (m/s) and turn rate omega (rad/s).

    Returns: (omega_L, omega_R) in rad/s, not capped.
    Written by: Tuong
    """
    v, omega = velocity
    
    w_R = (v + omega * L / 2) / r
    w_L = (v - omega * L / 2) / r

    return (w_L, w_R)


def limit_wheel_speeds(wheel_rates: WheelRates) -> WheelRates:
    """Scale both rates by the same factor if either exceeds the maximum wheel speed.

    Returns: the capped (omega_L, omega_R) in rad/s.
    Written by: Tuong
    """
    raise NotImplementedError




def forward_kinematics(wheel_rates: WheelRates) -> Velocity:
    """Find the robot motion that the given wheel rates cause.

    Returns: (v, omega) in m/s and rad/s.
    """
    
    forward_linear_velocity = (r * (wheel_rates[1] + wheel_rates[0]))/2

    # omega > 0 -> turn left
    omega = (r * (wheel_rates[1] - wheel_rates[0]))/(L)


    return (forward_linear_velocity, omega)


def integrate_pose(pose: Pose, velocity: Velocity, dt: float) -> Pose:
    """Move the pose by v and omega for dt seconds. 
    From the robot knowledge, we get the true (estimated) position of the robot

    Returns: the new (x, y, theta).
    Written by: Tuong
    """
    theta = pose[2]
    v, omega = velocity
    # rotates a velocity from the robot's frame into the building's frame
    rotation_matrix = np.array([[np.cos(theta), -np.sin(theta), 0],
                                [np.sin(theta), np.cos(theta), 0],
                                [0, 0, 1]])

    # velocity in the robot's frame, the sideways speed is always 0
    robot_velocity = np.array([v, 0, omega])

    # (x_dot, y_dot, theta_dot) in the building's frame
    pose_dot = rotation_matrix @ robot_velocity

    return (pose[0] + pose_dot[0]*dt, pose[1] + pose_dot[1]*dt, pose[2] + pose_dot[2]*dt)


# #Use for positioning the robot
# def global2robot_pose(pose: Pose, v: float, omega: float, dt: float) -> Pose:
#     """Move the pose by v and omega for dt seconds. 
#     From the robot knowledge, we get the true (estimated) position of the robot

#     Returns: the new (x, y, theta).
#     Written by: Tuong
#     """
#     theta = pose[2]

#     # rotates a velocity from the robot's frame into the building's frame
#     rotation_matrix = np.array([[np.cos(theta), -np.sin(theta), 0],
#                                 [np.sin(theta), np.cos(theta), 0],
#                                 [0, 0, 1]])

#     # velocity in the robot's frame, the sideways speed is always 0
#     robot_velocity = np.array([v, 0, omega])

#     # (x_dot, y_dot, theta_dot) in the building's frame
#     pose_dot = rotation_matrix @ robot_velocity

#     return (pose[0] + pose_dot[0]*dt, pose[1] + pose_dot[1]*dt, pose[2] + pose_dot[2]*dt)









# D = 0 -> rotate in place
# # D = inf -> no rotation
# def distance_icr(wheel_rates: WheelRates) -> float:
#     return L * (r * (wheel_rates[0] + wheel_rates[1])) / (r * (wheel_rates[0] - wheel_rates[1]))
