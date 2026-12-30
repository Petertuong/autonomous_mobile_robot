"""The true world: obstacles, robot motion and collisions. Owner: Tuan."""

from data_shapes import Building, WheelRates


class World:
    """The true state of the simulation. Files in robot/ must never read it.

    Attributes:
        building: the Building, with the known walls
        obstacles: list of Rect, placed at random from the seed
        pose: the true Pose
        wheel_rates: the true WheelRates, (0, 0) at the start
        collided: True if the robot touched a wall or an obstacle
    """

    def __init__(self, building: Building, seed: int):
        """Place the obstacles from the seed and put the robot at the start pose.

        Returns: a new World. The same seed gives the same obstacles.
        Written by: Tuan
        """
        raise NotImplementedError

    def step(self, wheel_rates: WheelRates, dt: float) -> None:
        """Store the capped wheel rates, move the true pose for dt seconds and check for contact.

        Returns: nothing. Updates wheel_rates, pose and collided.
        Written by: Tuan
        """
        raise NotImplementedError
