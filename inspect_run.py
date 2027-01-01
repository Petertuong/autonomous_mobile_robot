"""CLI inspector for saved capstone run files.

Usage:
    python inspect_run.py runs/run_....json
    python inspect_run.py runs/run_....json --events
    python inspect_run.py runs/run_....json --tick 479
    python inspect_run.py runs/run_....json --around 479 --window 8
"""

import argparse
import math
import sys
from typing import Any

from runlog import event_ticks, load_run


def format_pose(pose: tuple[float, float, float]) -> str:
    """Format a pose (x, y, theta) for printing.

    Inputs:
        pose: sequence (x, y, theta) with theta in rad
    Returns:
        string like "(2.56, 2.85, 23deg)"
    """
    x, y, theta = pose
    return f"({x:.2f}, {y:.2f}, {math.degrees(theta):.0f}deg)"


def tick_line(row: dict[str, Any],
              event_ticks_set: set[int] | None = None) -> str:
    """Format one recorded tick row as a single text line.

    Inputs:
        row: one dict from run["ticks"]
        event_ticks_set: optional set of ticks that have events (adds a "*")
    Returns:
        formatted string
    """
    mark = "*" if event_ticks_set and row["tick"] in event_ticks_set else " "
    true_pose = row["true"]
    est_pose = row["est"]
    err = math.hypot(true_pose[0] - est_pose[0], true_pose[1] - est_pose[1])
    free, occ, unk = row["map"]
    return (
        f"{mark} tick {row['tick']:4d}  t={row['time_s']:6.2f}  "
        f"{row['status']:<12}  "
        f"desired=({row['desired_v']:.2f},{row['desired_omega']:.2f})  "
        f"wheels=({row.get('omega_left', row.get('v_left', 0.0)):.2f},"
        f"{row.get('omega_right', row.get('v_right', 0.0)):.2f})  "
        f"FK=({row['fk_v']:.2f},{row['fk_omega']:.2f})  "
        f"true={format_pose(true_pose)}  est={format_pose(est_pose)}  "
        f"err={err:.3f}  safe={int(row['safety'])}  "
        f"replan={int(row['replanned'])}  coll={row['collisions']}  "
        f"path={row['path_len']}  map={free}/{occ}/{unk}"
    )


def print_run_summary(run: dict[str, Any], path: str) -> None:
    """Print the run file summary (params, final state, counts).

    Inputs:
        run: loaded run dict
        path: path string of the run file
    Returns:
        None; prints to stdout
    """
    ticks = run.get("ticks", [])
    last = ticks[-1] if ticks else None
    print(f"run file : {path}")
    print(f"created  : {run.get('created', '?')}   seed: {run.get('seed')}")
    print(f"ticks    : {len(ticks)}   events: {len(run.get('events', []))}   "
          f"keyframes: {len(run.get('keyframes', []))}")
    if last is not None:
        tp, ep = last["true"], last["est"]
        err = math.hypot(tp[0] - ep[0], tp[1] - ep[1])
        print(f"final    : {last['status']}")
        print(f"true pose: {format_pose(tp)}   est pose: {format_pose(ep)}   "
              f"err: {err:.3f} m")
        print(f"collisions: {last['collisions']}   map: {last['map'][0]} free / "
              f"{last['map'][1]} occupied / {last['map'][2]} unknown")
    params = run.get("params", {})
    if params:
        keys = ["seed", "dt", "noise_std", "wheel_r", "wheel_l", "body_radius",
                "start_x", "start_y", "goal_x", "goal_y", "obstacles",
                "max_range", "num_rays", "margin", "cell"]
        shown = "  ".join(f"{k}={params[k]}" for k in keys if k in params)
        print(f"params   : {shown}")


def print_events(run: dict[str, Any]) -> None:
    """Print the run event table with poses at each event tick.

    Inputs:
        run: loaded run dict
    Returns:
        None; prints to stdout
    """
    events = run.get("events", [])
    print("\n--- events ---")
    if not events:
        print("(none)")
        return
    by_tick = {row["tick"]: row for row in run.get("ticks", [])}
    for event in events:
        tick = event["tick"]
        extras = ", ".join(f"{k}={v}" for k, v in event.items()
                           if k not in ("tick", "type"))
        row = by_tick.get(tick)
        pose_text = ""
        if row is not None:
            pose_text = (f"  true={format_pose(row['true'])}"
                         f"  est={format_pose(row['est'])}")
        print(f"tick {tick:4d}  {event['type']:<12} {extras}{pose_text}")


def find_tick_row(run: dict[str, Any],
                  tick_number: int) -> dict[str, Any] | None:
    """Find a recorded tick row by tick number.

    Inputs:
        run: loaded run dict
        tick_number: tick number to find
    Returns:
        tick row dict or None when not found
    """
    for row in run.get("ticks", []):
        if row["tick"] == tick_number:
            return row
    return None


def print_tick(run: dict[str, Any], tick_number: int) -> None:
    """Print one tick row in full.

    Inputs:
        run: loaded run dict
        tick_number: tick number to print
    Returns:
        None; prints to stdout
    """
    row = find_tick_row(run, tick_number)
    if row is None:
        print(f"tick {tick_number} not found")
        return
    print(f"\n--- tick {tick_number} ---")
    print(tick_line(row))
    print(f"target: {row.get('target')}   path_len: {row.get('path_len')}")
    if row.get("path"):
        print(f"path cells: {len(row['path'])} (first {row['path'][:3]} ...)")


def print_around(run: dict[str, Any], tick_number: int,
                 window: int) -> None:
    """Print recorded ticks within +/- window of a tick, marking events.

    Inputs:
        run: loaded run dict
        tick_number: centre tick number
        window: number of ticks before and after to show
    Returns:
        None; prints to stdout
    """
    ev_set = set(event_ticks(run))
    print(f"\n--- ticks {tick_number - window}..{tick_number + window} ---")
    rows = [row for row in run.get("ticks", [])
            if tick_number - window <= row["tick"] <= tick_number + window]
    if not rows:
        print("(no ticks in that range)")
        return
    for row in rows:
        print(tick_line(row, ev_set))


def main() -> None:
    """Parse arguments and inspect the requested saved run file.

    Inputs:
        command-line arguments: run path, --events, --tick, --around, --window
    Returns:
        None; prints the inspection report to stdout
    """
    parser = argparse.ArgumentParser(description="Inspect a saved run JSON")
    parser.add_argument("path", help="path to a runs/run_*.json file")
    parser.add_argument("--events", action="store_true",
                        help="print the event table (default with summary)")
    parser.add_argument("--tick", type=int, default=None,
                        help="print one tick in full")
    parser.add_argument("--around", type=int, default=None,
                        help="print ticks around this tick number")
    parser.add_argument("--window", type=int, default=8,
                        help="window size for --around (default 8)")
    args = parser.parse_args()

    try:
        run = load_run(args.path)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        sys.exit(1)

    print_run_summary(run, args.path)
    if args.tick is not None:
        print_tick(run, args.tick)
    elif args.around is not None:
        print_around(run, args.around, args.window)
        print_events(run)
    else:
        print_events(run)


if __name__ == "__main__":
    main()
