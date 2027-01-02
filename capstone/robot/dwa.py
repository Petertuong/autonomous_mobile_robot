"""Dynamic Window Approach controller. Owner: Tuong."""

import math

import numpy as np

from config import (
    L,
    clearance_weight,
    heading_weight,
    horizon,
    max_acceleration,
    max_turn_acceleration,
    max_wheel_speed,
    num_omega_samples,
    num_v_samples,
    r,
    speed_weight,
)
from data_shapes import PlanningGrid, Point, Pose, Velocity
from kinematics import integrate_pose
from robot.grid import point_to_cell


def dynamic_window(velocity: Velocity, dt: float) -> tuple[float, float, float, float]:
    """Find the velocities that the robot can reach within one tick, eq. (15) in the DWA paper.

    Returns: v_min, v_max in m/s and omega_min, omega_max in rad/s.
    Written by: Tuong
    """
    v_now, omega_now = velocity
    top_speed = r * max_wheel_speed

    # never below 0, because the robot can't see behind itself
    v_min = max(0.0, v_now - max_acceleration * dt)
    v_max = min(top_speed, v_now + max_acceleration * dt)

    omega_min = omega_now - max_turn_acceleration * dt
    omega_max = omega_now + max_turn_acceleration * dt

    return v_min, v_max, omega_min, omega_max


def simulate_arc(pose: Pose, v: float, omega: float, horizon: float, tick: float) -> list[Pose]:
    """Predict the robot's motion for horizon seconds, holding v and omega constant.

    The integrals become a sum over small ticks:
        (1) x(t_n) = x(t_0) + sum of v * cos(theta) * tick
        (2) y(t_n) = y(t_0) + sum of v * sin(theta) * tick
    integrate_pose adds one term of each sum and updates theta.

    Returns: the predicted poses, one per tick. The last one is the pose at t_n.
    Written by: Tuong
    """
    arc = []
    predicted_pose = pose
    for _ in range(round(horizon / tick)):
        predicted_pose = integrate_pose(predicted_pose, (v, omega), tick)
        arc.append(predicted_pose)
    return arc


def dist(arc: list[Pose], v: float, blocked: PlanningGrid, dt: float) -> float:
    """Find how far the robot can drive along the arc before it hits something, dist(v, omega) in the DWA paper.

    arc comes from simulate_arc() for the same (v, omega).
    blocked is already inflated by the robot's radius and margin, so only the robot's center is checked.

    Returns: the distance along the arc in m, or math.inf if nothing is hit within the horizon.
    Written by: Tuong
    """
    # turning on the spot can't hit anything, because the robot is round
    if v == 0:
        return math.inf

    rows, cols = blocked.shape
    for num_free_poses, (x, y, _) in enumerate(arc):
        row, col = point_to_cell((x, y))
        outside = not (0 <= row < rows and 0 <= col < cols)
        if outside or blocked[row, col]:
            return v * dt * num_free_poses #number of trajectory before hit
    return math.inf


def admissible_velocities(
    pose: Pose, velocity: Velocity, blocked: PlanningGrid, dt: float
) -> list[tuple[float, float, float, list[Pose]]]:
    """Keep the velocities in the dynamic window that the wheels can drive and that let the robot stop
    before it hits something, eq. (14) and eq. (16).

    The braking accelerations are the same as max_acceleration and max_turn_acceleration.

    Returns: (v, omega, distance, arc) for each safe pair, with distance from dist() and arc from
    simulate_arc(). Empty if no pair is safe.
    Written by: Tuong
    """
    top_speed = r * max_wheel_speed
    v_min, v_max, omega_min, omega_max = dynamic_window(velocity, dt)

    admissible = []
    for v in np.linspace(v_min, v_max, num_v_samples):
        for omega in np.linspace(omega_min, omega_max, num_omega_samples):
            # the faster wheel needs v + |omega| * L / 2
            if v + abs(omega) * L / 2 > top_speed:
                continue

            arc = simulate_arc(pose, v, omega, horizon, dt)
            distance = dist(arc, v, blocked, dt)
            v_safe = v <= math.sqrt(2 * distance * max_acceleration)
            # abs, because a right turn has a negative omega
            omega_safe = abs(omega) <= math.sqrt(2 * distance * max_turn_acceleration)
            if v_safe and omega_safe:
                admissible.append((v, omega, distance, arc))
    return admissible


def objective(arc: list[Pose], v: float, distance: float, target: Point) -> float:
    """Score one (v, omega) pair, G(v, omega) in eq. (13) without the smoothing. Higher is better.

    arc comes from simulate_arc() and distance from dist(), for the same (v, omega). Each part is between 0 and 1 before it is weighted.

    Returns: the score.
    Written by: Tuong
    """
    top_speed = r * max_wheel_speed

    # heading(v, omega): 1 = faces the target at the end of the arc, 0 = faces away from it
    x, y, theta = arc[-1]
    target_x, target_y = target
    angle_error = math.atan2(target_y - y, target_x - x) - theta
    angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))  # wrap to -pi..pi
    heading = 1 - abs(angle_error) / math.pi

    # dist(v, omega): 1 = nothing on the arc, 0 = blocked right away
    max_distance = top_speed * horizon
    clearance = min(distance, max_distance) / max_distance

    # vel(v, omega): 1 = top speed, 0 = not driving forward
    speed = v / top_speed

    # G = alpha * heading + beta * dist + gamma * vel
    return heading_weight * heading + clearance_weight * clearance + speed_weight * speed


def choose_velocity(
    pose: Pose, velocity: Velocity, target: Point, blocked: PlanningGrid, dt: float
) -> Velocity | None:
    """Choose the admissible velocity with the highest score.

    Returns: (v, omega) in m/s and rad/s, or None when no velocity is safe and the robot must brake.
    Written by: Tuong
    """
    best_velocity = None
    best_score = -math.inf
    for v, omega, distance, arc in admissible_velocities(pose, velocity, blocked, dt):
        score = objective(arc, v, distance, target)
        if score > best_score:
            best_score = score
            best_velocity = (float(v), float(omega))
    return best_velocity
