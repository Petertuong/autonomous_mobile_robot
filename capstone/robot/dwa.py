"""Dynamic Window Approach controller. Owner: Tuong."""

from config import max_acceleration, max_turn_acceleration, max_wheel_speed, r
from data_shapes import Point, Pose, RayDistances, Rect, Velocity
from kinematics import integrate_pose


def velocity_space(velocity: Velocity, dt: float) -> tuple[float, float, float, float]:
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


def choose_velocity(
    pose: Pose,
    velocity: Velocity,
    target: Point,
    ray_distances: RayDistances,
    walls: list[Rect],
    dt: float,
) -> Velocity | None:
    """Choose the best reachable motion that hits nothing. Same inputs and outputs as simple_controller.py.

    Returns: (v, omega) in m/s and rad/s, or None when no arc is free.
    Written by: Tuong
    """
    raise NotImplementedError
