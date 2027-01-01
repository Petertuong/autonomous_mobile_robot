# Collective Robotics Capstone - Autonomous Robot Simulation (R1-R4)

Pygame simulation of a differential-drive delivery robot that drives from a
start `S` to a goal `G` in a building with known walls and seed-driven random
obstacles. The robot senses with noisy wheel encoders and a range sensor,
builds its own occupancy map, plans on that map, and moves only through wheel
speeds and forward kinematics.

## Setup

```bash
uv sync                      # installs pygame-ce into .venv
.venv/bin/python main.py     # launch the pygame app (start form)
```

Other entry points:

```bash
.venv/bin/python main.py --defaults   # pygame app, skip the form, use defaults
.venv/bin/python main.py --headless   # console parameter prompts + summary
.venv/bin/python main.py --headless --defaults   # console, no prompts
```

## Start form

Every parameter is prefilled from `config.DEFAULTS`; leave a field blank or
unchanged to keep its default. `Tab` or click moves between fields, typing
edits the active field, `Backspace` deletes, right-click resets a field to its
default, `Enter` or **START** launches the autonomous run, `H` or **HISTORY**
opens saved runs, `Esc` quits.

**HISTORY** (same window) lists saved runs newest first with seed, status,
ticks, error, event/collision counts and timestamp; click a run or use
`Up/Down` + `Enter` to replay it. `Esc`/BACK returns to the form. No separate
CLI is needed to view history or replay.

## Controls during a run

| Key | Action |
|---|---|
| `Space` | pause / resume the simulation |
| `1` | toggle sensor rays |
| `2` | toggle pose trails |
| `3` | toggle unknown cells on the robot's map |
| `R` | end run and return to the start form |
| `S` | save the current run file now (`runs/run_....json`) |
| `Esc` | quit |

The simulation advances one fixed tick (`dt`) per rendered frame, capped at
60 FPS. Units are metres, seconds and radians; only `view.py` converts to pixels.

## Saving, inspecting and replaying runs

Every autonomous run is recorded automatically. A run file is written to
`runs/run_seed<seed>_<timestamp>.json` when the run ends (`goal reached`,
`no path`, `timeout`), when `R`/`Esc`/close aborts it, or when you press `S`.
`runs/` is gitignored. Use `--no-save` to disable auto-saving.

A run file contains the parameters, event list (`planned`, `replan`,
`safety_stop`, `collision`, `goal_reached`, ...), per-tick scalars (poses,
desired `(v, ω)`, wheels, FK `(v, ω)`, safety/replan flags, collisions, map
counts, ranges, path, target) and compressed occupancy-grid keyframes every
tick (so the map in replay is exact at every step; `KEYFRAME_EVERY` in
`config.py` controls this).

### CLI inspector (no pygame needed)

```bash
.venv/bin/python inspect_run.py runs/run_seed42_....json
.venv/bin/python inspect_run.py runs/run_seed42_....json --events
.venv/bin/python inspect_run.py runs/run_seed42_....json --tick 479
.venv/bin/python inspect_run.py runs/run_seed42_....json --around 479 --window 8
```

`--tick N` prints one full tick row; `--around N` prints a window around tick
`N` with `*` marking event ticks; default prints the summary and event table.

### Replay viewer (inside the app)

From the start form press `H` or click **HISTORY**, pick a saved run, and it
replays in the same window. `Esc` in replay goes back to History; `Esc` in
History returns to the form.

Uses the same side-by-side renderer with saved values and a timeline scrubber
in the glass HUD (click/drag the track to jump, coloured ticks mark events).
Controls: `Space` play/pause (restarts from tick 1 when at the end),
`Left/Right` step one tick (hold to repeat), `Up/Down` ±10 ticks,
`PageUp/PageDown` ±50 ticks, `Shift+Left/Right` jump to previous/next event,
`Home/End` first/last tick, mouse wheel ±1 tick, `1/2/3` toggle
rays/trails/unknown cells, `Esc` back to History.

Optional standalone replay from the terminal still works:
`.venv/bin/python main.py --replay runs/run_seed42_....json`.

## View

Side-by-side panels on a shared scale with x/y axes and tick labels in metres:

- **TRUE WORLD** (left, source of truth, never read by the planner): known
  walls, seed obstacles, range sensor rays from the true pose, start `S`, goal
  `G`, true pose `T` (rounded robot body + two driven wheels + heading arrow,
  green outline).
- **ROBOT'S MAP** (right, what the robot believes; only input to the planner):
  occupancy grid with unknown / free / occupied cells, planned path, current
  target point, estimated pose `E` (orange outline).
- **Floating frosted-glass stats card** at the bottom (blurred backdrop +
  rounded card): seed, time, tick, status, collisions; the kinematics chain
  `desired (v, ω) → wheels (vL, vR) → FK (v, ω)`; safety-stop and replan
  badges; true vs estimated pose and error; free/occupied/unknown cell counts.

Walls are occupied in the map from the start; obstacles enter only through
sensor rays. Trails are shown by default (toggle with `2`).

## Project structure

```
capstone/
├── main.py        # pygame app: start form, session loop, events; headless CLI
├── config.py      # default parameters, UI layout constants and colours
├── step.py        # SimSession: one-tick autonomous R1-R4 stepper + snapshots
├── view.py        # pygame renderer: panels, axes, poses, path, rays, glass HUD
├── world.py       # TRUE WORLD: walls, seed obstacles, true pose, ray casting
├── robot.py       # R1 FK/IK/integrate, R2 encoders+odometry, simple controller
├── sensor_map.py  # R3 occupancy grid, ray marking, inflated planning grid
├── planner.py     # R4 BFS planner, blocked-path check, nearest free cell
├── runlog.py      # run recording, JSON save/load, grid keyframes, replay snapshots
├── replay.py      # pygame replay viewer for a saved run file
├── inspect_run.py # CLI inspector for saved run files
└── tests/
    ├── test_kinematics.py   # R1 formulas and integration
    ├── test_core.py         # R2 sigma=0, R3 rays/inflation, R4 planner, loop
    └── test_runlog.py       # grid encode/decode, save/load round-trip, replay snapshots
```

Boundary rule: only `main.py` creates both `World` and `OccupancyGrid`; the
robot side receives only encoder readings and ray distances each tick.
`view.py` only reads snapshots and never changes simulation state.

### One tick (`step.py`)

1. Sense: rays cast from the true pose; encoders read true wheel speeds + noise.
2. Estimate pose from noisy encoder readings with forward kinematics (R2).
3. Update the occupancy grid from the rays starting at the estimated pose (R3).
4. Inflate occupied cells (`body_radius + margin`); plan/replan with BFS if
   there is no path or the cached path is blocked (R4).
5. Controller chooses `(v, ω)` toward a look-ahead point on the path.
6. Safety stop: raw forward rays closer than `body_radius + margin + |v|·dt`
   (or any ray closer than `body_radius`) force `v = 0`; turning stays allowed.
7. Inverse kinematics → `(v_left, v_right)` → true world moves only through
   these wheel speeds (R1).
8. Draw true world, map, poses, path, glass HUD (draw only, read only).

## Tests

```bash
.venv/bin/python tests/test_kinematics.py
.venv/bin/python tests/test_core.py
.venv/bin/python tests/test_runlog.py
```

`test_core.py` checks: sigma=0 estimated pose equals true pose; ray hit marks
free/occupied; no-hit ray marks free up to max range with no occupied cell;
known walls are never overwritten; inflation blocks cells within radius+margin;
BFS finds a path and returns None when blocked; default autonomous run reaches
the goal with zero collisions. `test_runlog.py` checks grid encode/decode,
full-run save/load events/keyframes against the live grids, replay snapshot
fields and aborted-run saving.

## Demo script (about 10 minutes per team)

1. Start `.venv/bin/python main.py`, let the TA pick the seed, set it in the
   form, press `Enter`. The seed is shown in the glass stats card.
2. Run: point out the true world (left), robot's map (right), both poses and
   the planned path visible at once; obstacles appear in the map only after
   rays hit them; the path changes when a newly seen obstacle blocks it (red
   replanning highlight and `REPLAN` badge).
3. Walkthrough one tick of `step.py`: sense → estimate → map → plan → control
   → safety → IK → move.
4. Board questions: write forward kinematics
   `v = (v_right + v_left)/2`, `ω = (v_right − v_left)/L`; equal speeds =
   straight, opposite speeds = spin in place.
5. Explain drift: multiplicative encoder noise, errors accumulate from the
   previous estimate, faster/longer driving drifts more; with noise 0 and no
   collision estimated equals true.
6. Show one failure moment: what the robot believed at that tick and why its
   action followed from that belief.

### Failure seed

Use seed **123**: the estimated pose drifts further from the true pose than in
the default run. Point at the true pose `T` (left) versus estimated pose `E`
(right) and the shifted occupied cells in the robot's map, then explain how
the controller followed the wrong estimate and why the raw-ray safety stop
still prevents a frontal collision.
