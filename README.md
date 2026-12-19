# Chassis Controls Testbench

A portable C11 controller runs at 100 Hz against a deterministic, two-track chassis model. Python drives the replays and records wheel speeds, torque, yaw, and sensor health. The benchmark compares driver-demand pass-through, slip control, and coordinated slip and yaw control.

Across 45 paired simulated holdout configurations, coordinated control lowered mean per-run yaw-rate RMSE from **0.15162 to 0.10772 rad/s** compared with slip control, a **29% reduction**. Mean peak slip fell **15%**. In split-friction acceleration the extra yaw authority raised delivered torque tracking error from **22.5% to 25.3%**. All **30** sensor fault replays requested zero torque on the first invalid sample.

[Benchmark report](results/benchmark-summary.md) · [Per-run results](results/holdout-runs.csv) · [Controller and model notes](docs/design.md)

![Split-friction acceleration traces for the three controllers](results/splitmu.svg)

## Run it

Use a Linux host or WSL with Make, GCC or Clang, and Python 3.10 or newer. The simulator and tests use the Python standard library. Matplotlib is optional for regenerating the plots.

```sh
make test
make benchmark
python3 -m pip install -r requirements-plot.txt
make plots
```

`make demo` reruns the benchmark and renders the two plots. A one-seed smoke run takes less time and writes separately from the committed report.

```sh
make all
python3 -m bench.run --quick --output build/smoke
make sanitize
```

The full run calibrates against three scenarios and three seeds, then evaluates nine different scenarios and five different seeds. Each configuration gives three controllers the same replay parameters and sensor-noise sequence. It also checks results at half the plant step size for three scenarios and measures 100,000 native controller calls. The test suite covers symmetry, traction bounds, deterministic replay, time order, and fault recovery.

## Sensor fault replay

The shaded interval injects a stale timestamp. The controller immediately requests zero torque, the model applies actuator lag, and the controller waits for five valid frames before returning to active operation.

![Stale sensor trace showing command cutoff, actuator lag, and five-frame recovery](results/stale_sensor.svg)

The testbench uses a forward-motion model and simulated motor torque. The plant simplifies vehicle load transfer and tire behavior. The measured step time comes from a general-purpose Linux host.

## Repository layout

| Path | Contents |
|---|---|
| `include/`, `src/` | Typed C11 interface and fixed-size controller state |
| `bench/` | Python plant, paired replay runner, plots, and native timing fixture |
| `configs/` | Versioned replay schedules, seeds, and calibrations |
| `tests/` | C tests and Python plant and replay regressions |
| `results/` | Measured benchmark tables, run metadata, raw demo traces, and SVGs |
