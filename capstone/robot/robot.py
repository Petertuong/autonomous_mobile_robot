"""The robot's part of a tick. Uses only the robot's own knowledge. Owner: Tuong."""

from data_shapes import Building, RayDistances, WheelRates


class Robot:
    """What the robot knows and decides.

    Attributes:
        pose: the estimated Pose
        grid: the Grid, the robot's map
        path: the planned Path, or None when there is none
        status: "driving", "goal reached" or "no path"
    """

    def __init__(self, building: Building):
        """Start at the building's start pose, with a grid that holds only the known walls.

        Returns: a new Robot.
        Written by: Tuong
        """
        self.pose = building.start_pose
        self.goal = building.goal
        self.grid = None  # TODO: Grid(building) when Phat's grid.py is done, needs: from robot.grid import Grid
        self.path = [(2.0, 1.0), (3.0, 2.0)]  # TODO: points in m for testing, Phat's plan_path gives a list of cells
        self.status = "driving"

    def tick(self, encoder_rates: WheelRates, ray_distances: RayDistances, dt: float) -> WheelRates:
        """Run one tick: estimate the pose, update the map, plan if needed, choose the motion.

        Returns: the capped (omega_L, omega_R) in rad/s for the world to apply.
        Written by: Tuong
        """
        raise NotImplementedError
