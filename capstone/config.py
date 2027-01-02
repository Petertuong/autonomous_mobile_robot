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

# DWA
max_acceleration = 1.0       # m/s^2, changes v by at most 0.05 m/s per tick
max_turn_acceleration = 4.0  # rad/s^2, changes omega by at most 0.2 rad/s per tick
num_v_samples = 7            # values of v tried per tick
num_omega_samples = 15       # values of omega tried per tick, 7 * 15 = 105 arcs
horizon = 1.5                # s, how far ahead each arc is simulated
heading_weight = 1.0    # alpha in eq. (13), facing the target; tune the three weights in the simulation
clearance_weight = 0.2  # beta in eq. (13), a free arc
speed_weight = 0.2      # gamma in eq. (13), driving fast

# Driving along the path
goal_tolerance = 0.15  # m, the goal is reached when the robot's center is this close
lookahead = 0.6        # m, DWA's target is the path point this far ahead

# Recovery, when the robot can't continue
stuck_distance = 0.1              # m, moving less than this counts as standing still
stuck_time = 3.0                  # s, standing still this long counts as stuck
recovery_turn_speed = 1.5         # rad/s, turning on the spot to look around
recovery_turn_angle = math.pi / 2 # rad, turned per try, one field of view
max_failed_tries = 3              # then the status becomes "no path"

# Wheel encoders
encoder_noise = 0.01  # standard deviation of the relative error, no unit

# Range sensor
num_rays = 37                # odd, so that one ray points straight ahead
field_of_view = math.pi / 2  # rad, 45 degrees to each side of straight ahead
max_ray_range = math.inf     # m, no distance limit
ray_angles = [-field_of_view / 2 + i * field_of_view / (num_rays - 1) for i in range(num_rays)]  # rad, right to left, 0 = straight ahead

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
