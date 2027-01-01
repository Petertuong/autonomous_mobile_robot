"""Capstone entry point: launch the pygame app or run headless in the console.

Run:
    .venv/bin/python main.py              # pygame app (form, history, replay)
    .venv/bin/python main.py --defaults   # pygame app, skip form, defaults
    .venv/bin/python main.py --headless   # console run + summary
"""

import argparse
import math
from typing import Any

import config
from core.flow import SimSession


# --------------------------------------------------------------------------
# Headless helpers (also used by tests)
# --------------------------------------------------------------------------

def ask_params(defaults: dict[str, Any]) -> dict[str, Any]:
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


def simulate(p: dict[str, Any], verbose: bool = False) -> dict[str, Any]:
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


def print_summary(result: dict[str, Any], params: dict[str, Any]) -> None:
    """Print the end-of-run summary produced by simulate()/SimSession.

    Inputs:
        result: summary dict from SimSession.summary()
        params: parameter dict (used only for the seed)
    Returns:
        None; prints to stdout
    """
    tp, ep = result["true_pose"], result["est_pose"]
    print("\n--- simulation summary ---")
    print(f"status      : {result['status']} after {result['steps']} ticks "
          f"({result['time_s']:.1f} s)")
    print(f"true pose   : ({tp[0]:.2f}, {tp[1]:.2f}, "
          f"{math.degrees(tp[2]):.0f} deg)")
    print(f"est pose    : ({ep[0]:.2f}, {ep[1]:.2f}, "
          f"{math.degrees(ep[2]):.0f} deg)")
    print(f"position err: {result['pos_err']:.3f} m")
    print(f"collisions  : {result['collisions']}")
    print(f"map cells   : {result['free']} free, {result['occupied']} occupied, "
          f"{result['unknown']} unknown")
    print(f"obstacles   : {result['obstacles']} (seed {params['seed']})")


# --------------------------------------------------------------------------
# Entry point
# --------------------------------------------------------------------------

def main() -> None:
    """Parse CLI flags and launch either the pygame app or the headless run.

    Inputs:
        command-line flags --headless, --defaults, --verbose, --replay, --no-save
    Returns:
        None; starts the pygame app or prints the headless summary
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true",
                        help="run in the console without pygame")
    parser.add_argument("--defaults", action="store_true",
                        help="skip the parameter form / use defaults")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--replay", default=None,
                        help="open the standalone replay viewer for a saved run")
    parser.add_argument("--no-save", action="store_true",
                        help="disable auto-saving runs to runs/")
    args = parser.parse_args()

    if args.replay:
        from ui.replay import run_replay
        run_replay(args.replay)
        return

    if args.headless:
        params = (dict(config.DEFAULTS) if args.defaults
                  else ask_params(config.DEFAULTS))
        result = simulate(params, verbose=args.verbose)
        print_summary(result, params)
        return

    from ui.app import run_pygame
    params = dict(config.DEFAULTS) if args.defaults else None
    run_pygame(params=params, skip_form=args.defaults,
               save_runs=not args.no_save)


if __name__ == "__main__":
    main()
