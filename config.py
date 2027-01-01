"""Default values and constants for the capstone simulation.

Simulation-only constants live here; pygame UI layout/colours live in
ui/theme.py.  All units are metres, seconds and radians.
"""

DEFAULTS = {
    # robot geometry
    "wheel_r": 0.05,        # wheel radius, m
    "wheel_l": 0.20,        # wheelbase, m
    "max_wheel_speed": 12.0,  # max wheel angular rate, rad/s (top speed r*12=0.6 m/s)
    "body_radius": 0.20,    # robot body radius, m
    # simulation
    "dt": 0.05,             # seconds per tick
    "noise_std": 0.01,      # relative encoder noise (0 = perfect)
    "seed": 42,             # seed for random obstacles
    # map
    "map_w": 10.0,          # m
    "map_h": 10.0,          # m
    "cell": 0.10,           # occupancy grid cell size, m
    "margin": 0.05,         # extra clearance used when inflating the map
    # start / goal (x, y, theta)
    "start_x": 1.0,
    "start_y": 1.0,
    "start_theta": 0.0,
    "goal_x": 9.0,
    "goal_y": 9.0,
    # controller
    "v_max": 0.40,          # m/s
    "omega_max": 1.00,      # rad/s
    "k_theta": 2.0,         # proportional gain for heading error
    "lookahead": 0.50,      # aim at the first path point at least this far, m
    # sensors
    "num_rays": 24,
    "max_range": 3.0,       # m
    "obstacles": 8,         # number of random obstacles
    "wall_t": 0.20,         # thickness of the known building wall, m
    "target_tol": 0.20,     # distance at which the goal is reached, m
}

# Run recording
RUNS_DIR = "runs"
KEYFRAME_EVERY = 1     # 1 = exact compressed occupancy grid saved every tick
