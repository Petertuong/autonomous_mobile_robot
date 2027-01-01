"""Robot state, kinematics (R1) and odometry (R2).

All functions take linear wheel speeds in m/s (v_left, v_right) and the
fixed geometry (wheel radius r, wheelbase L).  The design document uses wheel
angular rates omega_L, omega_R; the conversion is v = r * omega.
"""

import math


# --------------------------------------------------------------------------
# R1: kinematics
# --------------------------------------------------------------------------

def forward_kinematics(v_left, v_right, r, L):
    """R1 forward kinematics: wheel speeds -> body motion.

    Inputs:
        v_left, v_right: linear speed of the left/right wheel (m/s)
        r: wheel radius (m)
        L: distance between the two wheels, wheelbase (m)
    Returns:
        (v, omega): robot body linear speed (m/s) and turn rate (rad/s)
    """
    v = (v_right + v_left) / 2.0
    omega = (v_right - v_left) / L
    return v, omega


def inverse_kinematics(v, omega, r, L):
    """R1 inverse kinematics: wanted body motion -> wheel speeds.

    Inputs:
        v: wanted robot body linear speed (m/s)
        omega: wanted robot body turn rate (rad/s)
        r: wheel radius (m)
        L: distance between the two wheels, wheelbase (m)
    Returns:
        (v_left, v_right): linear speed of the left/right wheel (m/s)
    """
    v_left = v - omega * L / 2.0
    v_right = v + omega * L / 2.0
    return v_left, v_right


def integrate_pose(pose, v, omega, dt):
    """R1 pose integration: move a pose by one tick.

    Inputs:
        pose: (x, y, theta) with x, y in m and theta in rad
        v: robot body linear speed (m/s)
        omega: robot body turn rate (rad/s)
        dt: tick duration (s)
    Returns:
        new pose (x, y, theta) with x, y in m and theta in rad
    """
    x, y, theta = pose
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta += omega * dt
    return x, y, theta


def apply_wheel_speeds(pose, v_left, v_right, r, L, dt):
    """R1 forward kinematics + pose integration in one step.

    Inputs:
        pose: (x, y, theta) with x, y in m and theta in rad
        v_left, v_right: linear speed of the left/right wheel (m/s)
        r: wheel radius (m)
        L: distance between the two wheels, wheelbase (m)
        dt: tick duration (s)
    Returns:
        (new_pose, v, omega): new pose (x, y, theta), body linear speed
        (m/s) and body turn rate (rad/s)
    """
    v, omega = forward_kinematics(v_left, v_right, r, L)
    return integrate_pose(pose, v, omega, dt), v, omega


# --------------------------------------------------------------------------
# R2: simulated encoders and estimated pose
# --------------------------------------------------------------------------

def read_encoders(v_left, v_right, noise_std, rng):
    """R2 simulated wheel encoders: true speeds + multiplicative noise.

    Inputs:
        v_left, v_right: true linear speed of the left/right wheel (m/s)
        noise_std: standard deviation of the relative noise (0 = no noise)
        rng: seeded random.Random generator
    Returns:
        (measured_left, measured_right): noisy wheel speeds (m/s)
    """
    e_left = rng.gauss(0.0, noise_std) if noise_std > 0 else 0.0
    e_right = rng.gauss(0.0, noise_std) if noise_std > 0 else 0.0
    return v_left * (1.0 + e_left), v_right * (1.0 + e_right)


def update_estimated_pose(pose, measured_left, measured_right, r, L, dt):
    """R2 update the estimated pose from the noisy encoder readings.

    Inputs:
        pose: previous estimated pose (x, y, theta)
        measured_left, measured_right: encoder wheel speeds (m/s)
        r: wheel radius (m)
        L: distance between the two wheels, wheelbase (m)
        dt: tick duration (s)
    Returns:
        (new_pose, v, omega): new estimated pose (x, y, theta), estimated
        body linear speed (m/s) and estimated turn rate (rad/s)
    """
    v, omega = forward_kinematics(measured_left, measured_right, r, L)
    return integrate_pose(pose, v, omega, dt), v, omega


# --------------------------------------------------------------------------
# Simple controller (turns toward a target point and drives to it)
# --------------------------------------------------------------------------

def wrap_angle(a):
    """Wrap an angle to (-pi, pi].

    Inputs:
        a: angle in rad
    Returns:
        equivalent angle in rad within (-pi, pi]
    """
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def controller_step(pose, target, v_max, omega_max, k_theta):
    """Simple controller: choose (v, omega) to drive pose toward a point.

    Inputs:
        pose: current estimated pose (x, y, theta)
        target: target point (x, y) in m
        v_max: maximum forward speed (m/s)
        omega_max: maximum turn rate (rad/s)
        k_theta: proportional gain on heading error
    Returns:
        (v, omega): wanted body linear speed (m/s) and turn rate (rad/s)
    """
    x, y, theta = pose
    dx = target[0] - x
    dy = target[1] - y
    dist = math.hypot(dx, dy)
    if dist < 1e-9:
        return 0.0, 0.0
    err = wrap_angle(math.atan2(dy, dx) - theta)
    omega = max(-omega_max, min(omega_max, k_theta * err))
    if abs(err) > math.pi / 2.0:
        # target is behind: turn on the spot first
        v = 0.0
    else:
        v = v_max * max(0.0, 1.0 - abs(err) / (math.pi / 2.0))
    return v, omega
