"""Draws both sides. The only file that uses pixels. Owner: Tuan."""

from robot.robot import Robot
from sim.world import World


def draw(world: World, robot: Robot, seed: int) -> None:
    """Draw one frame: true world, robot's map, both poses, path and seed.

    Never changes the world or the robot.
    Returns: nothing.
    Written by: Tuan
    """
    raise NotImplementedError


def window_closed() -> bool:
    """Check whether the user has closed the window, so that main.py can end the loop.

    Returns: True if the window was closed.
    Written by: Tuan
    """
    raise NotImplementedError
