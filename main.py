"""Capstone entry point: parameter form, simulation loop (R1-R4), summary.

Run:
    python3 main.py            # asks for each parameter (Enter = default)
    python3 main.py --defaults # use defaults for everything
"""

import argparse
import math
import random

import config
from planner import nearest_unblocked, path_blocked, plan_path
from robot import (
    controller_step,
    inverse_kinematics,
    read_encoders,
    update_estimated_pose,
    wrap_angle,
)
from sensor_map import OccupancyGrid, OCCUPIED, FREE
from world import World


def ask_params(defaults):
    """Ask the user for every parameter; an empty answer keeps the default.

    Inputs:
        defaults: dict mapping parameter name -> default value
    Returns:
        dict mapping parameter name -> value entered (or default)
    """
    params = dict(defaults)
    print("Press Enter to accept the default shown in brackets.")
    for key, default in defaults.items():
        while True:
            raw = input(f"  {key} [{default}]: ").strip()
            if raw == "":
                break
            try:
                value = int(raw) if isinstance(default, int) else float(raw)
            except ValueError:
                print("  not a valid number, try again")
                continue
            params[key] = value
            break
    return params


def simulate(p, verbose=False):
    """Run the R1-R4 capstone loop until the goal, no path, or timeout.

    Inputs:
        p: parameter dict (see config.DEFAULTS)
        verbose: if True, print periodic progress and collision lines
    Returns:
        dict with keys: status, steps, time_s, true_pose, est_pose, pos_err,
        collisions, unknown, free, occupied, obstacles
    """
    world = World(p)
    # Robot's map gets only the known building walls, never the obstacles.
    grid = OccupancyGrid(p, world.walls)
    angles = [2.0 * math.pi * i / p["num_rays"] for i in range(p["num_rays"])]
    rng = random.Random(p["seed"] + 1)

    r, L, dt = p["wheel_r"], p["wheel_l"], p["dt"]
    est_pose = (p["start_x"], p["start_y"], p["start_theta"])
    goal = (p["goal_x"], p["goal_y"])
    path = None
    true_left = true_right = 0.0
    collisions = 0
    status = "timeout"
    max_steps = int(120.0 / dt)
    step = 0

    for step in range(1, max_steps + 1):
        # 1. Sense (true pose casts the rays; true wheel speeds feed encoders)
        ranges = world.cast_rays(world.pose, angles, p["max_range"])
        meas_l, meas_r = read_encoders(true_left, true_right, p["noise_std"], rng)

        # 2. Estimate pose from noisy encoders (R2)
        est_pose, _, _ = update_estimated_pose(est_pose, meas_l, meas_r, r, L, dt)

        # 3. Update the occupancy grid (R3)
        grid.update(est_pose, angles, ranges, p["max_range"])

        # 4. Plan / replan on the inflated grid (R4)
        planning_grid = grid.planning_grid(p["body_radius"], p["margin"])
        start_cell = grid.point_to_cell(est_pose[0], est_pose[1])
        goal_cell = grid.point_to_cell(goal[0], goal[1])
        if path is None or path_blocked(path, planning_grid):
            # If inflation covers our own cell, plan from the nearest free cell.
            plan_start = nearest_unblocked(planning_grid, start_cell)
            path = (None if plan_start is None
                    else plan_path(planning_grid, plan_start, goal_cell))

        if math.hypot(goal[0] - est_pose[0], goal[1] - est_pose[1]) <= p["target_tol"]:
            status = "goal reached"
            break
        if path is None:
            status = "no path"
            break

        # 5. Controller chooses (v, omega) toward a path point ahead of us.
        # Find the closest path cell first (we may have drifted off the path),
        # then aim at the first point at least `lookahead` ahead of it.
        closest_i = min(
            range(len(path)),
            key=lambda i: math.hypot(
                grid.cell_to_point(path[i])[0] - est_pose[0],
                grid.cell_to_point(path[i])[1] - est_pose[1],
            ),
        )
        target = goal
        for cell in path[closest_i + 1:]:
            pt = grid.cell_to_point(cell)
            if math.hypot(pt[0] - est_pose[0], pt[1] - est_pose[1]) >= p["lookahead"]:
                target = pt
                break
        v, omega = controller_step(est_pose, target, p["v_max"], p["omega_max"],
                                   p["k_theta"])

        # Safety stop from the raw forward rays (overrides linear speed only;
        # turning on the spot stays allowed).
        stop_dist = p["body_radius"] + p["margin"] + abs(v) * dt
        forward_ranges = [
            d for a, d in zip(angles, ranges)
            if abs(wrap_angle(a)) <= math.pi / 4.0 + 1e-9
        ]
        if forward_ranges and min(forward_ranges) < stop_dist:
            v = 0.0
        # Never translate while anything is within the body radius.
        if ranges and min(ranges) < p["body_radius"]:
            v = 0.0

        # 6. Inverse kinematics -> wheel speeds (R1)
        v_left, v_right = inverse_kinematics(v, omega, r, L)

        # 7. True motion happens only through those wheel speeds (R1)
        before = world.pose
        world.step(v_left, v_right, r, L, dt)
        if world.pose == before and (v_left != 0.0 or v_right != 0.0):
            collisions += 1
            if verbose:
                print(f"collision tick {step}: true=({world.pose[0]:.2f},"
                      f"{world.pose[1]:.2f}) vL={v_left:.2f} vR={v_right:.2f} "
                      f"minfwd={min(forward_ranges):.2f}")
        true_left, true_right = v_left, v_right

        if verbose and step % 20 == 0:
            print(f"tick {step:4d} true=({world.pose[0]:.2f},{world.pose[1]:.2f},"
                  f"{math.degrees(world.pose[2]):.0f}deg) "
                  f"est=({est_pose[0]:.2f},{est_pose[1]:.2f})")

    true_pose = world.pose
    pos_err = math.hypot(true_pose[0] - est_pose[0], true_pose[1] - est_pose[1])
    unknown = sum(row.count(0) for row in grid.cells)
    free = sum(row.count(FREE) for row in grid.cells)
    occupied = sum(row.count(OCCUPIED) for row in grid.cells)
    return {
        "status": status,
        "steps": step,
        "time_s": step * dt,
        "true_pose": true_pose,
        "est_pose": est_pose,
        "pos_err": pos_err,
        "collisions": collisions,
        "unknown": unknown,
        "free": free,
        "occupied": occupied,
        "obstacles": len(world.obstacles),
    }


def main():
    """Parse CLI flags, collect parameters, run the simulation, print summary.

    Inputs:
        command-line flags --defaults and --verbose
    Returns:
        None; prints the simulation summary to stdout
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("--defaults", action="store_true",
                        help="skip the parameter form")
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    params = dict(config.DEFAULTS) if args.defaults else ask_params(config.DEFAULTS)
    result = simulate(params, verbose=args.verbose)
    tp, ep = result["true_pose"], result["est_pose"]
    print("\n--- simulation summary ---")
    print(f"status      : {result['status']} after {result['steps']} ticks "
          f"({result['time_s']:.1f} s)")
    print(f"true pose   : ({tp[0]:.2f}, {tp[1]:.2f}, {math.degrees(tp[2]):.0f} deg)")
    print(f"est pose    : ({ep[0]:.2f}, {ep[1]:.2f}, {math.degrees(ep[2]):.0f} deg)")
    print(f"position err: {result['pos_err']:.3f} m")
    print(f"collisions  : {result['collisions']}")
    print(f"map cells   : {result['free']} free, {result['occupied']} occupied, "
          f"{result['unknown']} unknown")
    print(f"obstacles   : {result['obstacles']} (seed {params['seed']})")


if __name__ == "__main__":
    main()
