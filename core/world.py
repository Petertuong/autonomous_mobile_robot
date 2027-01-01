"""TRUE WORLD: known walls, seed-driven obstacles, true pose and ray casting.

Only the simulator and the drawing code should read this module.  The robot's
planner, map and controller must never import from or receive this object.
"""

import math
import random

from core.kinematics import forward_kinematics, integrate_pose
from core.types import Params, Pose, Rect, WheelRates


def make_walls(map_w: float, map_h: float, t: float) -> list[Rect]:
    """Build the known border walls of the building.

    Inputs:
        map_w: map width (m)
        map_h: map height (m)
        t: wall thickness (m)
    Returns:
        list of rectangles (x_min, y_min, x_max, y_max) in m
    """
    return [
        (0.0, 0.0, map_w, t),            # bottom
        (0.0, map_h - t, map_w, map_h),  # top
        (0.0, t, t, map_h - t),          # left
        (map_w - t, t, map_w, map_h - t),  # right
    ]


def circle_rect_collision(cx: float, cy: float, radius: float,
                          rect: Rect) -> bool:
    """Check whether a circle overlaps an axis-aligned rectangle.

    Inputs:
        cx, cy: circle centre (m)
        radius: circle radius (m)
        rect: rectangle (x_min, y_min, x_max, y_max) in m
    Returns:
        True if the circle overlaps the rectangle, else False
    """
    xmin, ymin, xmax, ymax = rect
    nx = min(max(cx, xmin), xmax)
    ny = min(max(cy, ymin), ymax)
    return (cx - nx) ** 2 + (cy - ny) ** 2 < radius ** 2


def ray_rect_distance(ox: float, oy: float, dx: float, dy: float,
                      rect: Rect, max_range: float) -> float | None:
    """Distance along a ray to a rectangle (ray-AABB slab intersection).

    Inputs:
        ox, oy: ray origin (m)
        dx, dy: unit ray direction
        rect: rectangle (x_min, y_min, x_max, y_max) in m
        max_range: maximum ray distance (m)
    Returns:
        distance to the hit in m, or None if the ray does not hit within
        max_range
    """
    xmin, ymin, xmax, ymax = rect
    tmin, tmax = 0.0, max_range
    for origin, direction, lo, hi in (
        (ox, dx, xmin, xmax),
        (oy, dy, ymin, ymax),
    ):
        if abs(direction) < 1e-12:
            if origin < lo or origin > hi:
                return None
        else:
            t1 = (lo - origin) / direction
            t2 = (hi - origin) / direction
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return None
    return tmin


class World:
    """The true simulated world (never given to the robot's planner/map)."""

    def __init__(self, p: Params) -> None:
        """Create the true world from the parameter dictionary.

        Inputs:
            p: parameter dict (seed, map size, walls, start, goal, obstacles)
        Returns:
            None; stores walls, seed obstacles, true pose and goal
        """
        self.p = p
        self.map_w = p["map_w"]
        self.map_h = p["map_h"]
        self.walls = make_walls(self.map_w, self.map_h, p["wall_t"])
        self.rng = random.Random(p["seed"])
        self.obstacles = self._make_obstacles()
        self.pose = (p["start_x"], p["start_y"], p["start_theta"])
        self.goal = (p["goal_x"], p["goal_y"])
        self.collided = False

    # ------------------------------------------------------------------
    def _make_obstacles(self) -> list[Rect]:
        """Place random obstacle rectangles that keep clear of S and G.

        Inputs:
            none (uses self.p and self.rng)
        Returns:
            list of obstacle rectangles (x_min, y_min, x_max, y_max) in m
        """
        p = self.p
        t = p["wall_t"]
        rects = []
        attempts = 0
        while len(rects) < p["obstacles"] and attempts < 2000:
            attempts += 1
            w = self.rng.uniform(0.3, 0.8)
            h = self.rng.uniform(0.3, 0.8)
            x = self.rng.uniform(t + 0.2, self.map_w - t - 0.2 - w)
            y = self.rng.uniform(t + 0.2, self.map_h - t - 0.2 - h)
            rect = (x, y, x + w, y + h)
            if self._near(rect, p["start_x"], p["start_y"], 0.7):
                continue
            if self._near(rect, p["goal_x"], p["goal_y"], 0.7):
                continue
            if any(self._overlap(rect, other) for other in rects):
                continue
            rects.append(rect)
        return rects

    @staticmethod
    def _near(rect: Rect, x: float, y: float, clearance: float) -> bool:
        """Check whether point (x, y) is within clearance of rect.

        Inputs:
            rect: rectangle (x_min, y_min, x_max, y_max) in m
            x, y: point in m
            clearance: extra distance around rect (m)
        Returns:
            True if the point lies within the expanded rectangle
        """
        xmin, ymin, xmax, ymax = rect
        return (xmin - clearance <= x <= xmax + clearance and
                ymin - clearance <= y <= ymax + clearance)

    @staticmethod
    def _overlap(a: Rect, b: Rect) -> bool:
        """Check whether two axis-aligned rectangles overlap.

        Inputs:
            a, b: rectangles (x_min, y_min, x_max, y_max) in m
        Returns:
            True if a and b intersect, else False
        """
        return not (a[2] <= b[0] or b[2] <= a[0] or
                    a[3] <= b[1] or b[3] <= a[1])

    def all_rects(self) -> list[Rect]:
        """Return every solid rectangle of the true world.

        Inputs:
            none
        Returns:
            list of walls followed by obstacles, each (x_min, y_min, x_max, y_max)
        """
        return self.walls + self.obstacles

    # ------------------------------------------------------------------
    def raycast(self, pose: Pose, angle: float, max_range: float) -> float:
        """Cast one ray from a pose in the true world.

        Inputs:
            pose: (x, y, theta) ray origin and heading (m, m, rad)
            angle: world-frame ray angle (rad)
            max_range: maximum ray distance (m)
        Returns:
            distance to the nearest wall/obstacle in m, or max_range if none
        """
        ox, oy, _ = pose
        dx, dy = math.cos(angle), math.sin(angle)
        best = max_range
        for rect in self.all_rects():
            d = ray_rect_distance(ox, oy, dx, dy, rect, max_range)
            if d is not None and d < best:
                best = d
        return best

    def cast_rays(self, pose: Pose, angles: list[float],
                  max_range: float) -> list[float]:
        """Cast a fan of rays relative to the robot heading.

        Inputs:
            pose: (x, y, theta) true robot pose (m, m, rad)
            angles: list of ray angles relative to theta (rad)
            max_range: maximum ray distance (m)
        Returns:
            list of distances in m (one per angle), measured from the centre
        """
        x, y, theta = pose
        return [self.raycast(pose, theta + a, max_range) for a in angles]

    # ------------------------------------------------------------------
    def collides(self, x: float, y: float, radius: float) -> bool:
        """Check whether a robot body circle collides with walls/obstacles.

        Inputs:
            x, y: robot centre (m)
            radius: robot body radius (m)
        Returns:
            True if the body is outside the map or overlaps any rectangle
        """
        if x - radius < 0 or y - radius < 0 or \
           x + radius > self.map_w or y + radius > self.map_h:
            return True
        return any(circle_rect_collision(x, y, radius, r) for r in self.all_rects())

    def step(self, wheel_rates: WheelRates, r: float, L: float,
             dt: float) -> None:
        """Move the true robot by one tick using only its wheel rates.

        Inputs:
            wheel_rates: capped (omega_L, omega_R) wheel angular rates (rad/s)
            r: wheel radius (m)
            L: distance between the two wheels, wheelbase (m)
            dt: tick duration (s)
        Returns:
            None; updates self.pose, or sets self.collided and keeps the old
            pose when the new position would collide
        """
        velocity = forward_kinematics(wheel_rates, r, L)
        x, y, theta = integrate_pose(self.pose, velocity, dt)
        if self.collides(x, y, self.p["body_radius"]):
            self.collided = True
            return
        self.pose = (x, y, theta)
