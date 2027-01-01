"""Checks for run recording, saving/loading, keyframes and replay snapshots."""

import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from runlog import (
    RunRecorder,
    RunReplay,
    decode_grid,
    encode_grid,
    event_ticks,
    list_saved_runs,
    load_run,
)
from core.flow import SimSession


def _params(**overrides):
    """Return a copy of config.DEFAULTS with optional overrides.

    Inputs:
        **overrides: parameter names and replacement values
    Returns:
        new parameter dict
    """
    p = dict(config.DEFAULTS)
    p.update(overrides)
    return p


def test_grid_encode_decode_roundtrip():
    """Encoding then decoding an occupancy grid returns the same cells.

    Inputs: none
    Returns: None; asserts equality on a small non-square grid
    """
    cells = [[(r + c) % 3 for c in range(30)] for r in range(20)]
    decoded = decode_grid(encode_grid(cells), 20, 30)
    assert decoded == cells


def test_recorder_save_load_full_run():
    """A full default run saves, loads and rebuilds replay snapshots.

    Inputs: none
    Returns: None; asserts ticks, events, keyframes and replay fields
    """
    p = _params()
    session = SimSession(p)
    recorder = RunRecorder(p, session.angles, keyframe_every=7)
    predicted_kf = set(range(1, 700, 7))
    saved_grids = {}
    while session.active:
        snap = session.step()
        if snap["tick"] in predicted_kf or not session.active:
            saved_grids[snap["tick"]] = [row[:] for row in snap["map_cells"]]
        recorder.record(snap)

    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "run.json")
        recorder.save(path)
        run = load_run(path)

    assert run["seed"] == 42
    assert len(run["ticks"]) > 100
    assert run["ticks"][-1]["status"] == "goal reached"
    event_types = {e["type"] for e in run["events"]}
    assert "goal_reached" in event_types
    assert "planned" in event_types
    assert len(run["keyframes"]) > 2
    for kf in run["keyframes"]:
        decoded = decode_grid(kf["grid"], 100, 100)
        assert decoded == saved_grids[kf["tick"]]

    replay = RunReplay(run)
    snap = replay.snapshot_at(149)
    assert snap["tick"] == 150
    required = {
        "params", "tick", "time_s", "status", "true_pose", "est_pose",
        "goal", "seed", "walls", "obstacles", "map_cells", "map_counts",
        "ranges", "angles", "path", "target", "desired_v", "desired_omega",
        "v", "omega", "omega_left", "omega_right", "fk_v", "fk_omega",
        "safety_fired", "replanned", "collisions", "collided",
    }
    assert required.issubset(set(snap.keys()))
    assert len(snap["map_cells"]) == 100
    assert len(snap["map_cells"][0]) == 100
    assert event_ticks(run) == sorted(event_ticks(run))
    trails = replay.trails_at(149)
    assert len(trails["true"]) == 150 and len(trails["est"]) == 150


def test_recorder_aborted_run():
    """Aborting a partial run marks the last tick and adds an aborted event.

    Inputs: none
    Returns: None; asserts loaded status and events
    """
    p = _params()
    session = SimSession(p)
    recorder = RunRecorder(p, session.angles)
    for _ in range(10):
        recorder.record(session.step())
    recorder.mark_aborted()
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "aborted.json")
        recorder.save(path)
        run = load_run(path)
    assert run["ticks"][-1]["status"] == "aborted"
    assert run["events"][-1]["type"] == "aborted"
    assert len(run["ticks"]) == 10


def test_list_saved_runs():
    """list_saved_runs finds saved files and returns their summaries.

    Inputs: none
    Returns: None; asserts two saved seeds are listed with summary fields
    """
    old_dir = config.RUNS_DIR
    with tempfile.TemporaryDirectory() as tmp:
        config.RUNS_DIR = tmp
        try:
            for seed in (1, 2):
                p = _params(seed=seed)
                session = SimSession(p)
                recorder = RunRecorder(p, session.angles)
                for _ in range(5):
                    recorder.record(session.step())
                recorder.mark_aborted()
                recorder.save()
            entries = list_saved_runs()
        finally:
            config.RUNS_DIR = old_dir
    assert len(entries) == 2
    assert {e["seed"] for e in entries} == {1, 2}
    for entry in entries:
        assert entry["ticks"] == 5
        assert entry["status"] == "aborted"
        assert entry["filename"].endswith(".json")
        assert entry["path"] == os.path.join(tmp, entry["filename"])


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
