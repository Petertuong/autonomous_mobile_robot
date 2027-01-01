"""Record, save, load and replay capstone simulation runs.

A run file is a compact JSON document containing the run parameters, per-tick
scalars (poses, kinematics, safety/replan flags, map counts, sensor ranges and
path), an event list, and compressed occupancy-grid keyframes every
config.KEYFRAME_EVERY ticks.
"""

import base64
import json
import math
import os
import zlib
from datetime import datetime
from typing import Any

import config
from core.types import Grid, Params, Point


def _grid_shape(params: Params) -> tuple[int, int]:
    """Compute occupancy-grid rows and columns from the parameters.

    Inputs:
        params: parameter dict (needs map_w, map_h, cell)
    Returns:
        (rows, cols) integers
    """
    cols = int(math.ceil(params["map_w"] / params["cell"]))
    rows = int(math.ceil(params["map_h"] / params["cell"]))
    return rows, cols


def encode_grid(cells: Grid) -> str:
    """Encode a 2D occupancy grid as a zlib-compressed base64 string.

    Inputs:
        cells: 2D list [row][col] of cell states (0, 1 or 2)
    Returns:
        base64-encoded ASCII string of the compressed row-major bytes
    """
    raw = bytearray()
    for row in cells:
        raw.extend(row)
    return base64.b64encode(zlib.compress(bytes(raw), 9)).decode("ascii")


def decode_grid(text: str, rows: int, cols: int) -> Grid:
    """Decode a compressed occupancy grid back into a 2D list.

    Inputs:
        text: base64 zlib-compressed string from encode_grid()
        rows, cols: expected grid dimensions
    Returns:
        2D list [row][col] of cell states
    Raises:
        ValueError: if the decoded byte count does not match rows * cols
    """
    raw = zlib.decompress(base64.b64decode(text.encode("ascii")))
    if len(raw) != rows * cols:
        raise ValueError(f"grid decode size mismatch: {len(raw)} != {rows * cols}")
    return [list(raw[r * cols:(r + 1) * cols]) for r in range(rows)]


class RunRecorder:
    """Collect per-tick snapshots, events and map keyframes for one run."""

    def __init__(self, params: Params, angles: list[float],
                 keyframe_every: int | None = None) -> None:
        """Create a recorder for a run with the given parameters.

        Inputs:
            params: parameter dict used by the run
            angles: range-sensor ray angles relative to the robot heading (rad)
            keyframe_every: ticks between map keyframes (default config value)
        Returns:
            None; initialises the run id, file path and empty logs
        """
        self.params = dict(params)
        self.angles = list(angles)
        self.keyframe_every = (keyframe_every if keyframe_every is not None
                               else config.KEYFRAME_EVERY)
        self.created = datetime.now().isoformat(timespec="seconds")
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        self.run_id = f"run_seed{params['seed']}_{stamp}"
        self.filename = os.path.join(config.RUNS_DIR, self.run_id + ".json")
        self.ticks = []
        self.events = []
        self.keyframes = []
        self.walls = None
        self.obstacles = None
        self.goal = None
        self._planned = False
        self._prev_safety = False
        self._prev_collisions = 0
        self._last_status = "running"
        self._last_key_tick = None
        self.rows, self.cols = _grid_shape(params)

    def _add_event(self, tick: int, event_type: str, **details: Any) -> None:
        """Append one event to the run log.

        Inputs:
            tick: tick number where the event happened
            event_type: short event name (planned, replan, safety_stop, ...)
            **details: optional extra keys stored with the event
        Returns:
            None; appends to self.events
        """
        event = {"tick": tick, "type": event_type}
        event.update(details)
        self.events.append(event)

    def record(self, snap: dict[str, Any]) -> None:
        """Record one tick snapshot (called after each SimSession.step()).

        Inputs:
            snap: snapshot dict from SimSession.step()/snapshot()
        Returns:
            None; appends a tick row, events and optional map keyframe
        """
        if self.walls is None:
            self.walls = [list(r) for r in snap["walls"]]
            self.obstacles = [list(r) for r in snap["obstacles"]]
            self.goal = list(snap["goal"])

        tick = snap["tick"]
        path = snap["path"]
        path_cells = [list(cell) for cell in path] if path else None
        row = {
            "tick": tick,
            "time_s": round(snap["time_s"], 4),
            "status": snap["status"],
            "true": [round(v, 5) for v in snap["true_pose"]],
            "est": [round(v, 5) for v in snap["est_pose"]],
            "desired_v": round(snap["desired_v"], 5),
            "desired_omega": round(snap["desired_omega"], 5),
            "omega_left": round(snap["omega_left"], 5),
            "omega_right": round(snap["omega_right"], 5),
            "fk_v": round(snap["fk_v"], 5),
            "fk_omega": round(snap["fk_omega"], 5),
            "safety": bool(snap["safety_fired"]),
            "replanned": bool(snap["replanned"]),
            "collisions": snap["collisions"],
            "target": None if snap["target"] is None else
            [round(snap["target"][0], 4), round(snap["target"][1], 4)],
            "path_len": len(path) if path else 0,
            "map": list(snap["map_counts"]),
            "ranges": [round(float(r), 4) for r in snap["ranges"]],
            "path": path_cells,
        }
        self.ticks.append(row)

        if path is not None and not self._planned:
            self._add_event(tick, "planned", path_len=len(path))
            self._planned = True
        if snap["replanned"]:
            self._add_event(tick, "replan", path_len=len(path) if path else 0)
        if snap["safety_fired"] and not self._prev_safety:
            self._add_event(tick, "safety_stop")
        self._prev_safety = bool(snap["safety_fired"])
        if snap["collisions"] > self._prev_collisions:
            self._add_event(tick, "collision",
                            true=[round(v, 3) for v in snap["true_pose"]])
            self._prev_collisions = snap["collisions"]
        if snap["status"] != self._last_status:
            if snap["status"] != "running":
                status_name = snap["status"].replace(" ", "_")
                self._add_event(tick, status_name)
            self._last_status = snap["status"]

        if (self._last_key_tick is None
                or tick - self._last_key_tick >= self.keyframe_every
                or snap["status"] != "running"):
            self.keyframes.append({
                "tick": tick,
                "grid": encode_grid(snap["map_cells"]),
            })
            self._last_key_tick = tick

    def mark_aborted(self) -> None:
        """Mark a still-running recording as aborted by the user.

        Inputs:
            none
        Returns:
            None; updates the last tick status and appends an aborted event
            when the run had not already ended
        """
        if self.ticks and self.ticks[-1]["status"] == "running":
            self.ticks[-1]["status"] = "aborted"
            self._add_event(self.ticks[-1]["tick"], "aborted")

    def to_dict(self) -> dict[str, Any]:
        """Build the complete serialisable run document.

        Inputs:
            none
        Returns:
            dict with format, created, seed, params, angles, events, ticks,
            keyframes, walls, obstacles and goal
        """
        return {
            "format": 1,
            "created": self.created,
            "seed": self.params["seed"],
            "params": self.params,
            "angles": self.angles,
            "events": self.events,
            "ticks": self.ticks,
            "keyframes": self.keyframes,
            "walls": self.walls,
            "obstacles": self.obstacles,
            "goal": self.goal,
        }

    def save(self, path: str | None = None) -> str:
        """Write the run log to JSON, creating the runs directory if needed.

        Inputs:
            path: optional file path (default self.filename in runs/)
        Returns:
            the path string that was written
        """
        target = path or self.filename
        directory = os.path.dirname(target)
        if directory:
            os.makedirs(directory, exist_ok=True)
        with open(target, "w", encoding="utf-8") as handle:
            json.dump(self.to_dict(), handle, separators=(",", ":"))
        return target


def load_run(path: str) -> dict[str, Any]:
    """Load a saved run JSON file.

    Inputs:
        path: path to a run JSON file written by RunRecorder.save()
    Returns:
        run dict (as produced by RunRecorder.to_dict())
    Raises:
        ValueError: if the file is not a format-1 run file
    """
    with open(path, "r", encoding="utf-8") as handle:
        run = json.load(handle)
    if run.get("format") != 1:
        raise ValueError(f"unsupported run format: {run.get('format')}")
    return run


def event_ticks(run: dict[str, Any]) -> list[int]:
    """Return sorted unique tick numbers that have events.

    Inputs:
        run: loaded run dict
    Returns:
        sorted list of integer tick numbers
    """
    return sorted({event["tick"] for event in run.get("events", [])})


def list_saved_runs(limit: int = 50) -> list[dict[str, Any]]:
    """List summaries of saved run files newest first.

    Inputs:
        limit: maximum number of runs to return
    Returns:
        list of dicts with keys path, filename, created, seed, status, ticks,
        events, err, collisions, mtime; invalid files are skipped
    """
    directory = config.RUNS_DIR
    if not os.path.isdir(directory):
        return []
    entries = []
    for name in os.listdir(directory):
        if not name.endswith(".json"):
            continue
        path = os.path.join(directory, name)
        try:
            run = load_run(path)
        except (OSError, ValueError, KeyError):
            continue
        ticks = run.get("ticks", [])
        last = ticks[-1] if ticks else None
        if last is not None:
            err = math.hypot(last["true"][0] - last["est"][0],
                             last["true"][1] - last["est"][1])
            status = last["status"]
            collisions = last["collisions"]
        else:
            err, status, collisions = 0.0, "empty", 0
        entries.append({
            "path": path,
            "filename": name,
            "created": run.get("created", "?"),
            "seed": run.get("seed"),
            "status": status,
            "ticks": len(ticks),
            "events": len(run.get("events", [])),
            "err": err,
            "collisions": collisions,
            "mtime": os.path.getmtime(path),
        })
    entries.sort(key=lambda item: item["mtime"], reverse=True)
    return entries[:limit]


class RunReplay:
    """Build view snapshots from a loaded run, decoding grids on demand."""

    def __init__(self, run: dict[str, Any]) -> None:
        """Prepare replay helpers for a loaded run.

        Inputs:
            run: loaded run dict from load_run()
        Returns:
            None; caches grid dimensions and decoded keyframes
        """
        self.run = run
        self.params = run["params"]
        self.rows, self.cols = _grid_shape(self.params)
        self._grid_cache = {}
        self._keyframe_ticks = [kf["tick"] for kf in run.get("keyframes", [])]
        self._keyframes_by_tick = {
            kf["tick"]: kf["grid"] for kf in run.get("keyframes", [])
        }

    def grid_at(self, tick: int) -> Grid:
        """Return the occupancy grid from the latest keyframe at/before tick.

        Inputs:
            tick: integer tick number
        Returns:
            2D list [row][col] of cell states, or a fully unknown grid when
            the run has no keyframes
        """
        candidates = [t for t in self._keyframe_ticks if t <= tick]
        if not candidates:
            candidates = self._keyframe_ticks
        if not candidates:
            return [[0] * self.cols for _ in range(self.rows)]
        key_tick = max(t for t in candidates if t <= tick) if any(
            t <= tick for t in candidates) else candidates[0]
        if key_tick not in self._grid_cache:
            self._grid_cache[key_tick] = decode_grid(
                self._keyframes_by_tick[key_tick], self.rows, self.cols)
        return self._grid_cache[key_tick]

    def snapshot_at(self, index: int) -> dict[str, Any]:
        """Build a view-compatible snapshot for one recorded tick index.

        Inputs:
            index: zero-based index into run["ticks"]
        Returns:
            dict with the same keys step.SimSession.snapshot() provides to view
        """
        tick = self.run["ticks"][index]
        cells = self.grid_at(tick["tick"])
        free = sum(row.count(1) for row in cells)
        occupied = sum(row.count(2) for row in cells)
        unknown = self.rows * self.cols - free - occupied
        path = ([tuple(cell) for cell in tick["path"]]
                if tick.get("path") else None)
        target = tuple(tick["target"]) if tick.get("target") else None
        return {
            "params": self.params,
            "tick": tick["tick"],
            "time_s": tick["time_s"],
            "status": tick["status"],
            "true_pose": tuple(tick["true"]),
            "est_pose": tuple(tick["est"]),
            "goal": tuple(self.run["goal"]),
            "seed": self.run["seed"],
            "walls": [tuple(r) for r in self.run["walls"]],
            "obstacles": [tuple(r) for r in self.run["obstacles"]],
            "map_cells": cells,
            "map_counts": [free, occupied, unknown],
            "ranges": tick["ranges"],
            "angles": self.run["angles"],
            "path": path,
            "target": target,
            "desired_v": tick["desired_v"],
            "desired_omega": tick["desired_omega"],
            "v": tick["fk_v"],
            "omega": tick["fk_omega"],
            "omega_left": tick.get("omega_left", tick.get("v_left", 0.0)),
            "omega_right": tick.get("omega_right", tick.get("v_right", 0.0)),
            "fk_v": tick["fk_v"],
            "fk_omega": tick["fk_omega"],
            "safety_fired": tick["safety"],
            "replanned": tick["replanned"],
            "collisions": tick["collisions"],
            "collided": tick["collisions"] > 0,
        }

    def trails_at(self, index: int) -> dict[str, list[Point]]:
        """Build true and estimated pose trails up to the given tick index.

        Inputs:
            index: zero-based index into run["ticks"]
        Returns:
            dict {"true": [(x, y), ...], "est": [(x, y), ...]}
        """
        ticks = self.run["ticks"][:index + 1]
        return {
            "true": [(t["true"][0], t["true"][1]) for t in ticks],
            "est": [(t["est"][0], t["est"][1]) for t in ticks],
        }
