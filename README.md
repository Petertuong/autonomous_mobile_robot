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

Only three parameters are editable in the window, prefilled from
`config.DEFAULTS`: `seed`, `noise_std` and `obstacles`. All robot, controller,
map and sensor constants stay fixed in `config.py`.

Start and goal are picked on the **SETUP MAP** instead of typed:
click **SET START** then click the map (snaps to the 0.1 m grid and stays
clear of the walls); the mode auto-switches to **SET GOAL**, click again to
place the goal. The coordinates are shown under the buttons. `Tab` or click
moves between the three fields, typing edits the active field, `Backspace`
deletes, right-click resets a field to its default, `Enter` or **START**
launches the run, `H` or **HISTORY** opens saved runs, `Esc` quits.

**HISTORY** (same window) lists saved runs newest first with seed, status,
ticks, error, event/collision counts and timestamp. Click a row (or
`Up/Down` + `Enter`) to replay it; click its **RERUN** button (or press `R`)
to launch a new live run with that run's saved parameters. `Esc`/BACK returns
to the form. No separate CLI is needed to view history, replay or rerun.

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
60 FPS. Units are metres, seconds and radians; only `ui/view.py` converts to pixels.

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
- **Floating frosted-glass stats card** at the bottom (blurred backdrop,
  sharp corners): stat tiles (seed, time, tick, status, collisions, drift);
  the kinematics chain `DESIRED -> WHEELS -> FK` (blue / orange / green;
  wheels shown as angular rates `ωL`, `ωR` in rad/s) with `REPLAN` /
  `SAFETY STOP` badges; true vs estimated pose and free/occupied/unknown map
  counts.

Walls are occupied in the map from the start; obstacles enter only through
sensor rays. Trails are shown by default (toggle with `2`).

## Project structure

```
capstone/
├── main.py                 # entry only: headless CLI or launch the pygame app
├── config.py               # simulation defaults/constants only
├── core/                   # PURE robot logic + simulation (no pygame imports)
│   ├── flow.py             # ★ SimSession + the readable one-tick pipeline
│   ├── types.py            # shared aliases: Pose, Point, Cell, Velocity, WheelRates, ...
│   ├── world.py            # TRUE WORLD: walls, seed obstacles, rays, collisions
│   ├── kinematics.py       # R1: FK/IK in wheel angular rates, cap, pose integration
│   ├── odometry.py         # R2: encoder noise + estimated pose update
│   ├── controller.py       # controller + safety-stop rule (pure functions)
│   ├── grid.py             # R3: occupancy grid, exact ray marking, inflation
│   └── planner.py          # R4: BFS, blocked-path check, goal fallback
├── runlog.py               # save/load run files + replay snapshot builder
├── ui/                     # PYGAME ONLY: rendering and screens
│   ├── theme.py            # colors, layout, font sizes
│   ├── view.py             # draw panels, robot, glass HUD, timeline
│   ├── form.py             # start form + clickable setup map picker
│   ├── history.py          # saved-runs list: replay / rerun
│   ├── replay.py           # replay viewer navigation
│   └── app.py              # window loop + state machine
├── inspect_run.py          # optional CLI inspector for saved runs
└── tests/
    ├── test_kinematics.py
    ├── test_odometry.py
    ├── test_grid.py
    ├── test_planner.py
    ├── test_flow.py
    ├── test_runlog.py
    └── test_structure.py
```

Import rule: `core/` imports only stdlib, `config`, and other `core` modules —
never `pygame`, `ui`, or `runlog`. `ui/` renders read-only snapshots from
`core/flow.py`; `ui/view.py` is the only file that converts metres to pixels.
All functions use type hints (`Pose`, `Point`, `Cell`, `Velocity`,
`WheelRates`, `RayDistances`, `Path`, `Grid`, `PlanningGrid`, ...) defined in
`core/types.py`.

### One tick (`core/flow.py`)

1. Sense: rays cast from the true pose; encoders read true wheel speeds + noise.
2. Estimate pose from noisy encoder readings with forward kinematics (R2).
3. Update the occupancy grid from the rays starting at the estimated pose (R3).
4. Inflate occupied cells (`body_radius + margin + 0.5·cell`); plan/replan with
   BFS if there is no path or the cached path is blocked (R4).
5. Controller chooses `(v, ω)` toward a look-ahead point on the path.
6. Safety stop: raw forward rays closer than `body_radius + margin + |v|·dt`
   (or any ray closer than `body_radius + margin`) force `v = 0`; turning
   stays allowed.
7. Inverse kinematics → `(ωL, ωR)` rad/s → cap at `max_wheel_speed`
   (`limit_wheel_speeds`) → forward kinematics → true world moves only
   through these wheel rates (R1). A real body collision ends the run with
   status `collision`.
8. Draw true world, map, poses, path, glass HUD (draw only, read only).

## Tests

```bash
for f in tests/test_*.py; do .venv/bin/python "$f" || break; done
```

- `test_kinematics.py` — R1 formulas and integration
- `test_odometry.py` — R2 sigma=0 estimate equals true pose
- `test_grid.py` — R3 ray marking, known walls, inflation, point snapping
- `test_planner.py` — R4 BFS path/no path and blocked-goal fallback
- `test_flow.py` — default autonomous run reaches the goal with 0 collisions
- `test_runlog.py` — grid encode/decode, save/load round-trip, replay snapshots
- `test_structure.py` — `core/` never imports pygame or `ui`

## Demo script (about 10 minutes per team)

1. Start `.venv/bin/python main.py`, let the TA pick the seed, set it in the
   form, press `Enter`. The seed is shown in the glass stats card.
2. Run: point out the true world (left), robot's map (right), both poses and
   the planned path visible at once; obstacles appear in the map only after
   rays hit them; the path changes when a newly seen obstacle blocks it (red
   replanning highlight and `REPLAN` badge).
3. Walkthrough one tick of `core/flow.py`: sense → estimate → map → plan →
   control → safety → IK → move.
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
