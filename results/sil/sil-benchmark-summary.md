# CAN software-in-the-loop benchmark

Completed **130 runs**, including **45 paired nominal comparisons** and **40 bus-fault replays**. The original controller calibration stayed fixed.

The path serializes three 8-byte virtual sensor frames, assembles them in a native C11 gateway, runs the same 100 Hz C11 controller, then encodes and decodes the resulting torque command before the Python plant applies it. Traffic runs in memory with deterministic ordering and impairments. No SocketCAN timing, physical bus, or vehicle hardware is included.

## Closed-loop agreement

**45/45** nominal pairs remained within all three declared tolerances.

| Metric | Worst absolute paired change | Declared tolerance |
|---|---:|---:|
| Yaw-rate RMSE | 0.000725 rad/s | 0.020 rad/s |
| Peak slip ratio | 0.045905  | 0.060  |
| Torque tracking error | 0.155155 pp | 2.000 pp |

Mean yaw RMSE was 0.10687 rad/s with direct input and 0.10674 rad/s after serialization.
The first split-friction case changed yaw RMSE by -0.000117 rad/s. The trace and per-pair rows make both the improvement and deterioration visible.

## Frame impairments

All **40/40** impaired replays issued zero torque request on the first incomplete sample and resumed 40 ms after fresh groups returned. The test sent 440 late packets and 440 short frames. Nominal replays discarded 1330 duplicate packets.

The torque command is quantized toward zero. The plant retains modeled actuator lag and its delivered torque decays over time.

## Numeric fidelity

| Signal | Maximum codec error | Resolution bound |
|---|---:|---:|
| vx_mps | 0.002000 | 0.002000 |
| vy_mps | 0.010000 | 0.010000 |
| yaw_radps | 0.002500 | 0.002500 |
| wheel_radps | 0.125000 | 0.125000 |
| steer_rad | 0.000050 | 0.000050 |
| demand_nm | 0.500000 | 0.500000 |
| torque_nm | 1.000000 | 1.000000 |

## Native timing

Host was INTEL(R) XEON(R) PLATINUM 8573C with cc (Debian 14.2.0-19) 14.2.0 and the default Makefile flags. Each benchmark sampled 100,000 calls after 10,000 warmups. Timing measures host compute with clock-read overhead and excludes bus wire time.

| Path | Median (ns) | p95 (ns) | p99 (ns) |
|---|---:|---:|---:|
| Controller only | 273 | 315 | 367 |
| Input encode through output decode | 319 | 352 | 420 |

The receiver uses 464 bytes of fixed state on this host and holds up to four incomplete groups.

Run make sil-benchmark to regenerate these results. The raw rows are in direct-runs.csv, sil-runs.csv, and paired-deltas.csv. The first split-friction replay is saved from the direct, nominal CAN, and impaired CAN paths.
