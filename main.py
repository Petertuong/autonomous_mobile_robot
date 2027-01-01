"""Capstone entry point: parameter form, simulation loop (R1-R4), summary.

Run:
    python3 main.py            # asks for each parameter (Enter = default)
    python3 main.py --defaults # use defaults for everything
"""

import argparse
import math

import config
from step import SimSession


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
    session = SimSession(p)
    while session.active:
        session.step(verbose=verbose)
    return session.summary()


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
