"""The robot's part of a tick. Uses only the robot's own knowledge. Owner: Tuong."""

import math

import config
from data_shapes import Building, PlanningGrid, Point, RayDistances, Velocity, WheelRates
from kinematics import inverse_kinematics
from robot.dwa import choose_velocity
from robot.grid import Grid, cell_to_point, point_to_cell
from robot.odometry import update_pose
from robot.planner import path_blocked, plan_path
from robot.safety import apply_safety_stop


class Robot:
    """What the robot knows and decides.

    Attributes:
        pose: the estimated Pose
        grid: the Grid, the robot's map
        path: the rest of the planned Path, or None when there is none
        status: "driving", "goal reached" or "no path"
    """

    def __init__(self, building: Building):
        """Start at the building's start pose, with a grid that holds only the known walls.

        Returns: a new Robot.
        Written by: Tuong
        """
        self.pose = building.start_pose
        self.goal = building.goal[:2]  # only the position counts
        self.grid = Grid(building)
        self.path = None
        self.status = "driving"

        # Recovery
        self.failed_tries = 0
        self.turn_left = 0.0  # rad, rest of the recovery turn
        self.still_position = self.pose[:2]  # where the robot last made progress
        self.still_time = 0.0  # s since then

    def tick(self, encoder_rates: WheelRates, ray_distances: RayDistances, dt: float) -> WheelRates:
        """Run one tick: estimate the pose, update the map, plan if needed, choose the motion.

        DWA only chooses speeds the wheels can drive, so the result needs no further capping.

        Returns: (omega_L, omega_R) in rad/s for the world to apply.
        Written by: Tuong
        """
        # 1. Where am I?
        self.pose, velocity = update_pose(self.pose, encoder_rates, dt)
        if math.dist(self.pose[:2], self.goal) <= config.goal_tolerance:
            self.status = "goal reached"
        if self.status != "driving":
            return 0.0, 0.0

        # 2. What is around me?
        self.grid.update(self.pose, ray_distances)
        blocked = self.grid.planning_grid()

        # 3. and 4. Where do I go, and how fast?
        v, omega = self._choose_motion(velocity, blocked, dt)

        # 5. Is that safe? If not, v becomes 0 and the next tick plans again
        v, omega, stopped = apply_safety_stop(v, omega, ray_distances, dt)
        if stopped:
            self.path = None

        # 6. How fast must each wheel turn?
        return inverse_kinematics((v, omega))

    def _choose_motion(self, velocity: Velocity, blocked: PlanningGrid, dt: float) -> Velocity:
        """Follow the path with DWA, or turn on the spot when the robot can't continue.

        Returns: (v, omega) in m/s and rad/s, before the safety stop.
        Written by: Tuong
        """
        if self.turn_left > 0:
            return self._turn(dt)
        if self._is_stuck(dt):
            return self._start_recovery(dt)

        if self.path is not None:
            self._drop_passed_cells()
        if self.path is None or path_blocked(self.path, blocked):
            self.path = plan_path(blocked, point_to_cell(self.pose[:2]), point_to_cell(self.goal))
        if self.path is None:
            return self._start_recovery(dt)

        best_velocity = choose_velocity(self.pose, velocity, self._next_target(blocked), blocked, dt)
        if best_velocity is None:
            return self._start_recovery(dt)
        return best_velocity

    def _drop_passed_cells(self) -> None:
        """Let the path start at the cell nearest to the robot.

        Returns: nothing. Updates path.
        Written by: Tuong
        """
        distances = [math.dist(self.pose[:2], cell_to_point(cell)) for cell in self.path]
        self.path = self.path[distances.index(min(distances)):]

    def _next_target(self, blocked: PlanningGrid) -> Point:
        """Find the farthest path point, up to lookahead away, that a straight line reaches without a blocked cell.

        A point behind a corner would make DWA drive at the corner.

        Returns: (x, y) in m. Near the end of the path, this is the goal.
        Written by: Tuong
        """
        target = cell_to_point(self.path[0])
        for point in [cell_to_point(cell) for cell in self.path[1:]] + [self.goal]:
            if not self._line_is_free(point, blocked):
                break
            target = point
            if math.dist(self.pose[:2], point) >= config.lookahead:
                break
        return target

    def _line_is_free(self, point: Point, blocked: PlanningGrid) -> bool:
        """Check the cells on the straight line from the robot to the point, every half cell.

        Returns: True if none of them is blocked.
        Written by: Tuong
        """
        x, y = self.pose[:2]
        steps = math.ceil(math.dist((x, y), point) / (config.cell_size / 2))
        for i in range(1, steps + 1):
            part = i / steps
            if blocked[point_to_cell((x + part * (point[0] - x), y + part * (point[1] - y)))]:
                return False
        return True

    def _is_stuck(self, dt: float) -> bool:
        """Check whether the robot has stood still for too long. Real movement resets the failed tries.

        Returns: True if the robot is stuck.
        Written by: Tuong
        """
        if math.dist(self.pose[:2], self.still_position) > config.stuck_distance:
            self.still_position = self.pose[:2]
            self.still_time = 0.0
            self.failed_tries = 0
        self.still_time += dt
        return self.still_time > config.stuck_time

    def _start_recovery(self, dt: float) -> Velocity:
        """Stop and start turning to look around, then plan again. Give up after too many failed tries.

        Returns: (v, omega) in m/s and rad/s, with v = 0.
        Written by: Tuong
        """
        self.path = None
        self.still_time = 0.0
        if self.failed_tries >= config.max_failed_tries:
            self.status = "no path"
            return 0.0, 0.0
        self.failed_tries += 1
        self.turn_left = config.recovery_turn_angle
        return self._turn(dt)

    def _turn(self, dt: float) -> Velocity:
        """Turn on the spot for one tick of the recovery turn.

        Returns: (v, omega) in m/s and rad/s, with v = 0.
        Written by: Tuong
        """
        self.turn_left -= config.recovery_turn_speed * dt
        return 0.0, config.recovery_turn_speed
