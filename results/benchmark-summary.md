# Benchmark summary

Calibration selected before evaluating the holdout suite is **aggressive**.
The benchmark completed 27 tuning simulations and 135 holdout simulations.
Host is INTEL(R) XEON(R) PLATINUM 8573C (x86_64) with Python 3.12.16.
Compiler is cc (Debian 14.2.0-19) 14.2.0 with the default Makefile flags.

Run make benchmark from the repository root. Add make plots for both example SVGs.
The controller runs at 100 Hz and the plant uses a 1 ms integration step.
The holdout and tuning seeds and replay schedules are in configs/scenarios.json.
Results use modeled motion and actuator lag with seeded noise. All plant, sensor and actuator traces are simulated.

## Calibration on the tuning suite

| Calibration | Mean yaw RMSE (rad/s) | Mean torque tracking error (%) | Mean peak slip | Passes tuning limits |
|---|---:|---:|---:|---|
| slip | 0.30592 | 23.80 | 0.216 | True |
| moderate | 0.27073 | 21.53 | 0.174 | True |
| aggressive | 0.21161 | 19.10 | 0.137 | True |

Candidate selection minimizes mean yaw RMSE while allowing at most four percentage points of additional torque tracking error and 0.08 additional mean peak slip compared with slip-only. If neither candidate qualifies, the moderate candidate is evaluated as a labeled fallback.
Fallback was used in this run: False.

## Holdout results

Each row averages the same seeds for the three controller variants. Torque error uses delivered motor torque, including actuator lag. Yaw RMSE uses the bounded reference computed from the plant's current speed and steering.

| Scenario | Peak slip, pass / slip / coord | Yaw RMSE rad/s, pass / slip / coord | Torque error %, pass / slip / coord |
|---|---|---|---|
| dry_launch | 0.063 / 0.063 / 0.063 | 0.0000 / 0.0000 / 0.0001 | 1.7 / 1.7 / 1.7 |
| friction_step_turn | 1.337 / 0.293 / 0.128 | 0.5719 / 0.4267 / 0.3464 | 1.8 / 52.2 / 48.3 |
| lowgrip_launch | 0.952 / 0.588 / 0.591 | 0.0000 / 0.0008 / 0.0009 | 37.1 / 49.8 / 49.8 |
| slow_actuator | 1.045 / 0.327 / 0.241 | 0.7125 / 0.4692 / 0.4123 | 9.2 / 45.8 / 44.6 |
| splitmu_accel | 0.812 / 0.278 / 0.278 | 0.0856 / 0.0736 / 0.0577 | 17.7 / 22.5 / 25.3 |
| splitmu_brake | 1.000 / 0.164 / 0.164 | 0.0339 / 0.0285 / 0.0250 | 1.8 / 15.8 / 17.5 |
| stale_sensor | 0.048 / 0.048 / 0.048 | 0.0000 / 0.0000 / 0.0001 | 11.6 / 11.6 / 11.6 |
| steer_transient | 0.119 / 0.079 / 0.040 | 0.2854 / 0.2764 / 0.0695 | 1.4 / 2.5 / 1.4 |
| wheel_dropout | 0.058 / 0.058 / 0.054 | 0.0894 / 0.0894 / 0.0575 | 8.9 / 8.9 / 8.9 |

Across 45 paired holdout configurations, mean per-run yaw RMSE was 0.15162 rad/s for slip-only and 0.10772 rad/s for coordination (29.0% lower).
The largest additional torque tracking cost compared with slip-only was +2.79 percentage points in splitmu_accel. The next largest costs and the change in peak slip are visible in the table.

## Sensor faults and host timing

30 fault replays across all controller modes produced zero commands for every injected fault tick. The simulated controllers sent zero on the first invalid sample in 30/30 runs. Active operation resumed 40 ms after the first restored sample. The plant torque decays through the modeled actuator lag.

The native timing loop measured 100,000 calls after 10,000 warmups. Median, p95 and p99 were 208, 229 and 288 ns. The median timer-only interval was 21 ns and was kept in the reported measurements. This is a Linux host microbenchmark on a sampled active path. It does not characterize an ECU or a worst-case bound.

## Step-size check

| Scenario | Seed | 1 ms yaw RMSE (rad/s) | 0.5 ms yaw RMSE (rad/s) | 1 ms peak slip | 0.5 ms peak slip |
|---|---:|---:|---:|---:|---:|
| lowgrip_launch | 211 | 0.00091 | 0.00077 | 0.5747 | 0.5508 |
| splitmu_accel | 211 | 0.05234 | 0.05234 | 0.2646 | 0.2637 |
| friction_step_turn | 211 | 0.35458 | 0.35461 | 0.1277 | 0.1277 |

## Artifacts and limitations

- tuning-runs.csv and holdout-runs.csv record every run.
- tuning-selection.csv, holdout-summary.csv, and run-metadata.json record means and configuration.
- The trace CSVs record driver request, wheel commands, true slip, yaw, timing, and fault flags for demonstration replays.
- A comparison claiming improvements should name its specific scenarios and baseline. Mean peak slip is the mean of per-run maxima.
- This forward-motion plant uses static axle loads, simplified tires, and an empirical yaw reference. It excludes production sensors, vehicle networking, vehicle hardware and compliance testing.
