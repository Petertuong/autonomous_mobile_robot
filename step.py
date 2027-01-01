"""One-tick simulation session shared by the headless and pygame front ends.

A SimSession owns the true world and the robot-side objects and advances the
simulation by exactly one tick per step() call.  Both the autonomous R1-R4
mode and the R1 kinematics-test mode produce the same snapshot dictionary so
the renderer can draw either mode.
"""

import math
import random

from planner import nearest_unblocked, path_blocked, plan_path
from robot import (
    controller_step,
    forward_kinematics,
    inverse_kinematics,
    integrate_pose,
    read_encoders,
    update_estimated_pose,
    wrap_angle,
)
from sensor_map import FREE, OCCUPIED, OccupancyGrid
from world import World


MODE_AUTONOMOUS = "autonomous"
MODE_KINEMATICS = "kinematics"


class SimSession:
    """Run one simulation, one tick at a time."""

    def __init__(self, p, mode=MODE_AUTONOMOUS):
        """Set up the true world, robot map and initial state.

        Inputs:
            p: parameter dict (see config.DEFAULTS)
            mode: MODE_AUTONOMOUS for R1-R4, or MODE_KINEMATICS for R1 only
        Returns:
            None; initialises the session with status "running"
        """
        if mode not in (MODE_AUTONOMOUS, MODE_KINEMATICS):
            raise ValueError(f"unknown mode: {mode}")
        self.p = p
        self.mode = mode

        # TRUE WORLD
        self.world = World(p)
        # ROBOT'S MAP gets only the known building walls, never the obstacles.
        self.grid = OccupancyGrid(p, self.world.walls)
        self.angles = [
            2.0 * math.pi * i / p["num_rays"] for i in range(p["num_rays"])
        ]
        self.rng = random.Random(p["seed"] + 1)

        self.r = p["wheel_r"]
        self.L = p["wheel_l"]
        self.dt = p["dt"]
        self.est_pose = (p["start_x"], p["start_y"], p["start_theta"])
        self.goal = (p["goal_x"], p["goal_y"])
        self.path = None
        self.planning_grid = None
        self.target = None

        self.true_left = 0.0
        self.true_right = 0.0
        self.desired_v = 0.0
        self.desired_omega = 0.0
        self.v = 0.0
        self.omega = 0.0
        self.v_left = 0.0
        self.v_right = 0.0
        self.fk_v = 0.0
        self.fk_omega = 0.0
        self.ranges = self.world.cast_rays(
            self.world.pose, self.angles, p["max_range"]
        )

        self.collisions = 0
        self.safety_fired = False
        self.replanned = False
        self.tick = 0
        self.max_steps = int(120.0 / p["dt"])
        self.status = "running"

    # ------------------------------------------------------------------
    @property
    def active(self):
        """True while the run is still going.

        Inputs:
            none
        Returns:
            bool: True if status is "running"
        """
        return self.status == "running"

    # ------------------------------------------------------------------
    def step(self, verbose=False):
        """Advance the simulation by exactly one tick.

        Inputs:
            verbose: if True, print periodic progress and collision lines
        Returns:
            snapshot dict describing the state after this tick (see
            _snapshot); the session state is also updated in place
        """
        if not self.active:
            return self.snapshot()

        self.tick += 1
        self.safety_fired = False
        self.replanned = False

        if self.mode == MODE_KINEMATICS:
            self._step_kinematics(verbose)
        else:
            self._step_autonomous(verbose)

        if self.status == "running" and self.tick >= self.max_steps:
            self.status = "timeout"
        return self.snapshot()

    # ------------------------------------------------------------------
    def _step_autonomous(self, verbose):
        """Run one full R1-R4 tick (sense, estimate, map, plan, act, move).

        Inputs:
            verbose: if True, print periodic progress and collision lines
        Returns:
            None; updates session state and status in place
        """
        p = self.p
        r, L, dt = self.r, self.L, self.dt
        goal = self.goal

        # 1. Sense (true pose casts the rays; true wheel speeds feed encoders)
        self.ranges = self.world.cast_rays(self.world.pose, self.angles,
                                           p["max_range"])
        meas_l, meas_r = read_encoders(self.true_left, self.true_right,
                                       p["noise_std"], self.rng)

        # 2. Estimate pose from noisy encoders (R2)
        self.est_pose, _, _ = update_estimated_pose(
            self.est_pose, meas_l, meas_r, r, L, dt
        )

        # 3. Update the occupancy grid (R3)
        self.grid.update(self.est_pose, self.angles, self.ranges,
                         p["max_range"])

        # 4. Plan / replan on the inflated grid (R4)
        self.planning_grid = self.grid.planning_grid(
            p["body_radius"], p["margin"]
        )
        start_cell = self.grid.point_to_cell(self.est_pose[0], self.est_pose[1])
        goal_cell = self.grid.point_to_cell(goal[0], goal[1])
        if self.path is None or path_blocked(self.path, self.planning_grid):
            if self.path is not None:
                self.replanned = True
            # If inflation covers our own cell, plan from the nearest free cell.
            plan_start = nearest_unblocked(self.planning_grid, start_cell)
            self.path = (None if plan_start is None
                         else plan_path(self.planning_grid, plan_start,
                                        goal_cell))

        if math.hypot(goal[0] - self.est_pose[0],
                      goal[1] - self.est_pose[1]) <= p["target_tol"]:
            self.status = "goal reached"
            return
        if self.path is None:
            self.status = "no path"
            return

        # 5. Controller chooses (v, omega) toward a path point ahead of us.
        # Find the closest path cell first (we may have drifted off the path),
        # then aim at the first point at least `lookahead` ahead of it.
        closest_i = min(
            range(len(self.path)),
            key=lambda i: math.hypot(
                self.grid.cell_to_point(self.path[i])[0] - self.est_pose[0],
                self.grid.cell_to_point(self.path[i])[1] - self.est_pose[1],
            ),
        )
        target = goal
        for cell in self.path[closest_i + 1:]:
            pt = self.grid.cell_to_point(cell)
            if math.hypot(pt[0] - self.est_pose[0],
                          pt[1] - self.est_pose[1]) >= p["lookahead"]:
                target = pt
                break
        self.target = target
        v, omega = controller_step(self.est_pose, target, p["v_max"],
                                   p["omega_max"], p["k_theta"])
        self.desired_v, self.desired_omega = v, omega

        # Safety stop from the raw forward rays (overrides linear speed only;
        # turning on the spot stays allowed).
        stop_dist = p["body_radius"] + p["margin"] + abs(v) * dt
        forward_ranges = [
            d for a, d in zip(self.angles, self.ranges)
            if abs(wrap_angle(a)) <= math.pi / 4.0 + 1e-9
        ]
        if forward_ranges and min(forward_ranges) < stop_dist:
            v = 0.0
            self.safety_fired = True
        # Never translate while anything is within the body radius.
        if self.ranges and min(self.ranges) < p["body_radius"]:
            v = 0.0
            self.safety_fired = True

        # 6. Inverse kinematics -> wheel speeds (R1)
        v_left, v_right = inverse_kinematics(v, omega, r, L)
        self.v_left, self.v_right = v_left, v_right
        # Forward kinematics on the wheel speeds actually applied (R1)
        self.fk_v, self.fk_omega = forward_kinematics(v_left, v_right, r, L)
        self.v, self.omega = self.fk_v, self.fk_omega

        # 7. True motion happens only through those wheel speeds (R1)
        before = self.world.pose
        self.world.step(v_left, v_right, r, L, dt)
        if self.world.pose == before and (v_left != 0.0 or v_right != 0.0):
            self.collisions += 1
            if verbose:
                print(f"collision tick {self.tick}: true=({before[0]:.2f},"
                      f"{before[1]:.2f}) vL={v_left:.2f} vR={v_right:.2f} "
                      f"minfwd={min(forward_ranges):.2f}")
        self.true_left, self.true_right = v_left, v_right

        if verbose and self.tick % 20 == 0:
            print(f"tick {self.tick:4d} true=({self.world.pose[0]:.2f},"
                  f"{self.world.pose[1]:.2f},"
                  f"{math.degrees(self.world.pose[2]):.0f}deg) "
                  f"est=({self.est_pose[0]:.2f},{self.est_pose[1]:.2f})")

    # ------------------------------------------------------------------
    def _step_kinematics(self, verbose):
        """Run one R1 kinematics-test tick using the form's wheel speeds.

        Inputs:
            verbose: if True, print periodic progress lines
        Returns:
            None; updates the true pose and reported kinematics in place
        """
        p = self.p
        r, L, dt = self.r, self.L, self.dt
        v_left = p["v_left"]
        v_right = p["v_right"]
        self.ranges = self.world.cast_rays(self.world.pose, self.angles,
                                           p["max_range"])
        v, omega = forward_kinematics(v_left, v_right, r, L)
        self.desired_v, self.desired_omega = v, omega
        self.v_left, self.v_right = v_left, v_right

        before = self.world.pose
        self.world.pose = integrate_pose(before, v, omega, dt)
        if self.world.collides(*self.world.pose[:2], p["body_radius"]):
            self.world.collided = True
            self.world.pose = before
            self.collisions += 1
            if verbose:
                print(f"collision tick {self.tick}: true=({before[0]:.2f},"
                      f"{before[1]:.2f})")
        self.v, self.omega = v, omega
        self.fk_v, self.fk_omega = v, omega
        self.true_left, self.true_right = v_left, v_right

        if verbose and self.tick % 20 == 0:
            print(f"tick {self.tick:4d} true=({self.world.pose[0]:.2f},"
                  f"{self.world.pose[1]:.2f},"
                  f"{math.degrees(self.world.pose[2]):.0f}deg) "
                  f"v={v:.2f} omega={omega:.2f}")

    # ------------------------------------------------------------------
    def snapshot(self):
        """Return a read-only view of the current state for drawing/HUD.

        Inputs:
            none
        Returns:
            dict with mode, tick/time/status, poses, map, path, sensor rays,
            kinematics values and safety/replan flags
        """
        map_counts = self._map_counts()
        return {
            "mode": self.mode,
            "tick": self.tick,
            "time_s": self.tick * self.dt,
            "status": self.status,
            "true_pose": self.world.pose,
            "est_pose": self.est_pose,
            "goal": self.goal,
            "seed": self.p["seed"],
            "walls": self.world.walls,
            "obstacles": self.world.obstacles,
            "map_cells": self.grid.cells,
            "map_counts": map_counts,
            "ranges": self.ranges,
            "angles": self.angles,
            "path": self.path,
            "target": self.target,
            "desired_v": self.desired_v,
            "desired_omega": self.desired_omega,
            "v": self.v,
            "omega": self.omega,
            "v_left": self.v_left,
            "v_right": self.v_right,
            "fk_v": self.fk_v,
            "fk_omega": self.fk_omega,
            "safety_fired": self.safety_fired,
            "replanned": self.replanned,
            "collisions": self.collisions,
            "collided": self.world.collided,
        }

    def _map_counts(self):
        """Count occupancy-grid cells per state.

        Inputs:
            none
        Returns:
            (free, occupied, unknown) counts
        """
        free = sum(row.count(FREE) for row in self.grid.cells)
        occupied = sum(row.count(OCCUPIED) for row in self.grid.cells)
        total = len(self.grid.cells) * len(self.grid.cells[0])
        return free, occupied, total - free - occupied

    # ------------------------------------------------------------------
    def summary(self):
        """Return the end-of-run summary dict used by the headless CLI.

        Inputs:
            none
        Returns:
            dict with status, steps, time_s, true_pose, est_pose, pos_err,
            collisions, unknown, free, occupied, obstacles
        """
        true_pose = self.world.pose
        pos_err = math.hypot(true_pose[0] - self.est_pose[0],
                             true_pose[1] - self.est_pose[1])
        free, occupied, unknown = self._map_counts()
        return {
            "status": self.status,
            "steps": self.tick,
            "time_s": self.tick * self.dt,
            "true_pose": true_pose,
            "est_pose": self.est_pose,
            "pos_err": pos_err,
            "collisions": self.collisions,
            "unknown": unknown,
            "free": free,
            "occupied": occupied,
            "obstacles": len(self.world.obstacles),
        }
