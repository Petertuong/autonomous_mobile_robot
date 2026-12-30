"""Every constant of the project. Units: meters, seconds, radians. Owner: Tuong."""

import math

# Time
dt = 0.05  # s, length of one tick

# Robot
L = 0.3                 # m, distance between the two driven wheels
r = 0.05                # m, radius of the driven wheels
max_wheel_speed = 12.0  # rad/s, gives a top speed of r * max_wheel_speed = 0.6 m/s
body_radius = 0.2       # m, the real robot, used for collisions
margin = 0.05           # m, extra clearance around the body, used for planning and the safety stop

# # Controller
# controller = "simple"  # "simple" or "dwa"
# drive_speed = 0.4      # m/s, speed of the simple controller, leaves room for turning

# Wheel encoders
encoder_noise = 0.01  # standard deviation of the relative error, no unit

# Range sensor
num_rays = 36
max_ray_range = 3.0  # m, measured from the robot's center
ray_angles = [i * 2 * math.pi / num_rays for i in range(num_rays)]  # rad, 0 = straight ahead, turning left

# Grid
cell_size = 0.1  # m, side length of one cell
UNKNOWN = 0
FREE = 1
OCCUPIED = 2
hit_step = 1e-6            # m, pushes a hit point into its cell
rounding_tolerance = 1e-9  # cells, absorbs rounding errors

# Building
building_width = 10.0  # m
building_height = 7.0  # m
min_door_width = 1.2   # m

# Obstacles
num_obstacles = 6
min_obstacle_size = 0.3        # m, shortest side
max_obstacle_size = 0.6        # m, longest side
obstacle_free_distance = 0.8   # m, no obstacle this close to S or G
