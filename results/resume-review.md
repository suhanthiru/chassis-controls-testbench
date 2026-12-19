# Resume evidence

Project title for the one-page resume is **Chassis Controls Testbench | C11, Python | AI-assisted portfolio project**.

- Simulated 100 Hz C11 wheel-slip and yaw control, cutting mean yaw-rate RMSE 29% versus slip-only across 45 paired two-track replays.
- A C11 DBC CAN gateway held yaw-rate RMSE within 0.00073 rad/s of direct input across 45 paired simulated runs and requested zero torque on the first incomplete sample in 40/40 bus fault replays.

The first result is computed from the slip-only and coordinated columns of [holdout-runs.csv](holdout-runs.csv). [Baseline benchmark](benchmark-summary.md) documents the trade-off in split-friction scenarios. [SIL benchmark](sil/sil-benchmark-summary.md) and its raw rows give paired differences, fault outcomes, and timing for the added gateway. The CAN traffic ran in a deterministic emulator.

Use the project to replace Sensor Coverage for an Articulated Excavator on the revised resume to keep the more directly relevant Unitree integration and MuJoCo benchmark evidence. Before using first-person ownership language, reproduce the benchmark and implement a substantive change you can explain. One useful exercise is to measure the incremental cost of five-frame rejoin hysteresis at different fault durations, update its tests, and describe what you changed.
