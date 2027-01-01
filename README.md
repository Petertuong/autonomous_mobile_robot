# Capstone (simple version)

Autonomous mobile robot simulation for the Collective Robotics capstone (R1-R4).

## Structure

```
capstone/
├── main.py        # parameter form (defaults), tick loop, summary
├── config.py      # default parameter values
├── world.py       # TRUE WORLD: walls, seed obstacles, true pose, ray casting
├── robot.py       # R1 kinematics, R2 odometry, simple controller
├── sensor_map.py  # R3 occupancy grid, ray marking, inflated planning grid
├── planner.py     # R4 BFS planner + blocked-path check
└── tests/
    └── test_kinematics.py
```

## Run

```bash
python3 main.py              # asks for every parameter, Enter = default
python3 main.py --defaults   # use defaults directly
```

## Next steps

- Side-by-side pygame view (true world | robot's map) with axes, ticks and HUD
- R1 kinematics-test mode (direct wheel speeds, equal / opposite / curved)
- Replan-on-blocked-path demo + deliberate failure seed
