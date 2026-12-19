# Resume evidence

Project title for the one-page resume is **Chassis Controls Testbench | C11, Python | AI-assisted portfolio project**.

- Simulated 100 Hz C11 slip and yaw torque control in a two-track chassis. Coordinated control lowered mean yaw-rate RMSE 29% versus slip-only across 45 paired holdout replays.
- The 135-run seeded holdout benchmark verified zero torque commands on the first invalid sample in 30/30 stale-sensor and wheel-dropout replays, with control restored after 40 ms of valid telemetry.

The first result is computed from the slip-only and coordinated columns of [holdout-runs.csv](holdout-runs.csv). The same rows contain fault delay, valid-frame recovery timing, and per-scenario tracking error. [Benchmark summary](benchmark-summary.md) defines each metric and documents the trade-off in split-friction scenarios.

Use the project to replace Sensor Coverage for an Articulated Excavator on the revised resume to keep the more directly relevant Unitree integration and MuJoCo benchmark evidence. Before using first-person ownership language, reproduce the benchmark and implement a substantive change you can explain. One useful exercise is to measure the incremental cost of five-frame rejoin hysteresis at different fault durations, update its tests, and describe what you changed.
