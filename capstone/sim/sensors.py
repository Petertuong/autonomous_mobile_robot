"""Simulated wheel encoders and range sensor. Owner: Tuan."""

import numpy as np

from data_shapes import RayDistances, WheelRates
from sim.world import World


def read_encoders(world: World, rng: np.random.Generator) -> WheelRates:
    """Read the true wheel rates and add noise, drawn from rng separately for each wheel.

    Returns: the noisy (omega_L, omega_R) in rad/s.
    Written by: Tuan
    """
    raise NotImplementedError


def cast_rays(world: World) -> RayDistances:
    """Measure the distance to the nearest wall or obstacle along each ray, from the true pose.

    Returns: one distance per ray in m, from the robot's center. math.inf means no hit.
    Written by: Tuan
    """
    raise NotImplementedError
