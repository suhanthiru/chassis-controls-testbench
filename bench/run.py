from argparse import ArgumentParser
from collections import defaultdict
import csv
import json
from math import isfinite
from pathlib import Path
import platform
from statistics import mean
import subprocess

from .core import Core
from .scenario import Replay, simulate


ROOT = Path(__file__).resolve().parents[1]
METRICS = ("peak_slip", "slip_exposure_s", "yaw_rmse_rad_s", "request_error_pct", "end_speed_m_s")


def write_csv(path, rows, precision=None):
    if not rows:
        raise ValueError(f"Cannot write empty result table: {path}")
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=rows[0].keys())
        writer.writeheader()
        if precision is None:
            writer.writerows(rows)
        else:
            writer.writerows([
                {name: format(value, precision) if isinstance(value, float) else value
                 for name, value in row.items()}
                for row in rows
            ])


def group_runs(runs):
    groups = defaultdict(list)
    for row in runs:
        groups[row["scenario"], row["controller"]].append(row)
    return [
        {"scenario": scenario, "controller": strategy, "runs": len(items),
         **{name: mean(r[name] for r in items) for name in METRICS}}
        for (scenario, strategy), items in sorted(groups.items())
    ]


def run_matrix(core, common, choices, scenarios, seeds, plant_step, destination=None):
    matrix = []
    for replay in scenarios:
        print(f"{replay.name}: {len(seeds)} seeds × {len(choices)} controller settings", flush=True)
        for seed in seeds:
            for name, strategy, updates in choices:
                save_trace = (destination is not None and seed == seeds[0]
                              and replay.name in ("splitmu_accel", "stale_sensor"))
                stats, trace = simulate(core, common | updates, strategy, replay, seed,
                                        plant_step, save_trace)
                if not all(isfinite(stats[key]) for key in METRICS):
                    raise RuntimeError(f"Non-finite run at {replay.name}, seed {seed}, {name}")
                matrix.append({"scenario": replay.name, "seed": seed, "controller": name, **stats})
                if save_trace:
                    write_csv(destination / f"{replay.name}_{name}_trace.csv", trace, ".8g")
    return matrix


def select_tuning(rows, candidates):
    stats = []
    by_name = {name: [r for r in rows if r["controller"] == name]
               for name in ("slip", *candidates)}
    slip_error = mean(r["request_error_pct"] for r in by_name["slip"])
    slip_peak = mean(r["peak_slip"] for r in by_name["slip"])
    for name, runs in by_name.items():
        yaw = mean(r["yaw_rmse_rad_s"] for r in runs)
        error = mean(r["request_error_pct"] for r in runs)
        peak = mean(r["peak_slip"] for r in runs)
        feasible = error <= slip_error + 4.0 and peak <= slip_peak + 0.08
        stats.append({
            "controller": name, "runs": len(runs), "yaw_rmse_rad_s": yaw,
            "request_error_pct": error, "peak_slip": peak, "within_tuning_limits": feasible,
        })
    eligible = [row for row in stats if row["controller"] != "slip" and row["within_tuning_limits"]]
    if eligible:
        selected = min(eligible, key=lambda row: row["yaw_rmse_rad_s"])["controller"]
        return selected, stats, False
    return "moderate", stats, True


def cpu_model():
    try:
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                return line.partition(":")[2].strip()
    except OSError:
        pass
    return platform.processor() or platform.machine()


def summarize(tuning, holdouts, stats, matrix, extra, output):
    group = {(row["scenario"], row["controller"]): row for row in holdouts}
    selected = extra["selected_candidate"]
    timing = extra["timing"]
    lines = [
        "# Benchmark summary", "",
        f"Calibration selected before evaluating the holdout suite is **{selected}**.",
        f"The benchmark completed {len(tuning)} tuning simulations and {len(matrix)} holdout simulations.",
        f"Host is {extra['cpu']} ({extra['machine']}) with Python {extra['python']}.",
        f"Compiler is {extra['compiler']} with the default Makefile flags.", "",
        "Run make benchmark from the repository root. Add make plots for both example SVGs.",
        "The controller runs at 100 Hz and the plant uses a 1 ms integration step.",
        "The holdout and tuning seeds and replay schedules are in configs/scenarios.json.",
        "Results use modeled motion and actuator lag with seeded noise. All plant, sensor and actuator traces are simulated.", "",
        "## Calibration on the tuning suite", "",
        "| Calibration | Mean yaw RMSE (rad/s) | Mean torque tracking error (%) | Mean peak slip | Passes tuning limits |",
        "|---|---:|---:|---:|---|",
    ]
    for row in stats:
        lines.append(f"| {row['controller']} | {row['yaw_rmse_rad_s']:.5f} | "
                     f"{row['request_error_pct']:.2f} | {row['peak_slip']:.3f} | {row['within_tuning_limits']} |")
    lines.extend([
        "",
        "Candidate selection minimizes mean yaw RMSE while allowing at most four percentage points of additional torque "
        "tracking error and 0.08 additional mean peak slip compared with slip-only. If neither candidate qualifies, "
        "the moderate candidate is evaluated as a labeled fallback.",
        f"Fallback was used in this run: {extra['fallback']}.", "",
        "## Holdout results", "",
        "Each row averages the same seeds for the three controller variants. Torque error uses delivered motor torque, "
        "including actuator lag. Yaw RMSE uses the bounded reference computed from the plant's current speed and steering.",
        "",
        "| Scenario | Peak slip, pass / slip / coord | Yaw RMSE rad/s, pass / slip / coord | Torque error %, pass / slip / coord |",
        "|---|---|---|---|",
    ])
    for scenario in sorted({row["scenario"] for row in holdouts}):
        controllers = [group[scenario, name] for name in ("passthrough", "slip", "coordinated")]
        values = [" / ".join(format(row[key], fmt) for row in controllers)
                  for key, fmt in (("peak_slip", ".3f"), ("yaw_rmse_rad_s", ".4f"),
                                   ("request_error_pct", ".1f"))]
        lines.append(f"| {scenario} | " + " | ".join(values) + " |")

    slip_runs = [row for row in matrix if row["controller"] == "slip"]
    coordinated_runs = [row for row in matrix if row["controller"] == "coordinated"]
    slip_yaw = mean(row["yaw_rmse_rad_s"] for row in slip_runs)
    coordinated_yaw = mean(row["yaw_rmse_rad_s"] for row in coordinated_runs)
    relative_change = 100.0 * (coordinated_yaw - slip_yaw) / slip_yaw if slip_yaw else None
    comparison = (f" ({abs(relative_change):.1f}% {'lower' if relative_change < 0 else 'higher'})"
                  if relative_change is not None else "")
    error_increase, case = max(
        (group[name, "coordinated"]["request_error_pct"] - group[name, "slip"]["request_error_pct"], name)
        for name, mode in group if mode == "slip"
    )
    lines.extend([
        "",
        f"Across {len(slip_runs)} paired holdout configurations, mean per-run yaw RMSE was "
        f"{slip_yaw:.5f} rad/s for slip-only and {coordinated_yaw:.5f} rad/s for coordination{comparison}.",
        f"The largest additional torque tracking cost compared with slip-only was "
        f"{error_increase:+.2f} percentage points in {case}. "
        "The next largest costs and the change in peak slip are visible in the table.",
    ])

    fault_rows = [row for row in matrix if row["fault_cutoff_delay_ms"] is not None]
    if fault_rows:
        rejoin_delays = sorted({r["rejoin_after_restored_ms"] for r in fault_rows})
        rejoin = (f"{rejoin_delays[0]:.0f}" if len(rejoin_delays) == 1
                  else f"{rejoin_delays[0]:.0f} to {rejoin_delays[-1]:.0f}")
        lines.extend([
            "", "## Sensor faults and host timing", "",
            f"{len(fault_rows)} fault replays across all controller modes produced zero commands for every injected fault tick. "
            f"The simulated controllers sent zero on the first invalid sample in {sum(r['fault_cutoff_delay_ms'] == 0 for r in fault_rows)}/{len(fault_rows)} runs. "
            f"Active operation resumed {rejoin} ms after the first restored sample. "
            "The plant torque decays through the modeled actuator lag.",
        ])
    lines.extend([
        "",
        f"The native timing loop measured {timing['samples']:,} calls after {timing['warmup']:,} warmups. "
        f"Median, p95 and p99 were {timing['p50_ns']}, {timing['p95_ns']} and {timing['p99_ns']} ns. "
        f"The median timer-only interval was {timing['timer_p50_ns']} ns and was kept in the reported measurements. "
        "This is a Linux host microbenchmark on a sampled active path. It does not characterize an ECU or a worst-case bound.",
        "",
        "## Step-size check", "",
        "| Scenario | Seed | 1 ms yaw RMSE (rad/s) | 0.5 ms yaw RMSE (rad/s) | 1 ms peak slip | 0.5 ms peak slip |",
        "|---|---:|---:|---:|---:|---:|",
    ])
    for check in extra["step_size_checks"]:
        lines.append(f"| {check['scenario']} | {check['seed']} | {check['coarse_yaw']:.5f} | "
                     f"{check['fine_yaw']:.5f} | {check['coarse_slip']:.4f} | {check['fine_slip']:.4f} |")
    lines.extend([
        "", "## Artifacts and limitations", "",
        "- tuning-runs.csv and holdout-runs.csv record every run.",
        "- tuning-selection.csv, holdout-summary.csv, and run-metadata.json record means and configuration.",
        "- The trace CSVs record driver request, wheel commands, true slip, yaw, timing, and fault flags for demonstration replays.",
        "- A comparison claiming improvements should name its specific scenarios and baseline. Mean peak slip is the mean of per-run maxima.",
        "- This forward-motion plant uses static axle loads, simplified tires, and an empirical yaw reference. It excludes production sensors, vehicle networking, vehicle hardware and compliance testing.",
    ])
    (output / "benchmark-summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = ArgumentParser(description="Benchmark the C controller in a deterministic simulated chassis")
    parser.add_argument("--output", type=Path, default=ROOT / "results")
    parser.add_argument("--library", type=Path, default=ROOT / "build/libchassis.so")
    parser.add_argument("--quick", action="store_true", help="Run one seed per scenario")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    scenarios = json.loads((ROOT / "configs/scenarios.json").read_text())
    calibration = json.loads((ROOT / "configs/calibration.json").read_text())
    core = Core(args.library)
    base = calibration["base"]
    candidates = calibration["candidates"]
    plant_step = scenarios["plant_step_s"]
    seed_count = 1 if args.quick else None
    tuning_seeds = scenarios["tuning_seeds"][:seed_count]
    holdout_seeds = scenarios["holdout_seeds"][:seed_count]
    assert not set(holdout_seeds) & set(tuning_seeds)
    tune_options = [("slip", "slip", {})]
    tune_options.extend((name, "coordinated", updates) for name, updates in candidates.items())
    tuning = run_matrix(core, base, tune_options, [Replay(**x) for x in scenarios["tuning"]],
                        tuning_seeds, plant_step)
    selected, stats, fallback = select_tuning(tuning, candidates)
    print(f"Selected calibration: {selected}", flush=True)
    holdout = [Replay(**x) for x in scenarios["holdout"]]
    options = [("passthrough", "passthrough", {}), ("slip", "slip", {}),
               ("coordinated", "coordinated", candidates[selected])]
    runs = run_matrix(core, base, options, holdout, holdout_seeds, plant_step, args.output)
    fault_scenarios = {replay.name for replay in holdout if replay.fault}
    required_rejoin = 1000.0 * base["sample_period_s"] * (base["recovery_frames"] - 1)
    for row in runs:
        if row["scenario"] not in fault_scenarios:
            if row["rejected_samples"]:
                raise RuntimeError(f"Unexpected frame rejection: {row}")
            continue
        if (row["fault_ticks_commanded"] or row["fault_cutoff_delay_ms"] != 0
                or row["rejoin_after_restored_ms"] != required_rejoin):
            raise RuntimeError(f"Fault response failed: {row}")
    aggregate = group_runs(runs)
    step_checks = []
    for replay in holdout:
        if replay.name not in ("lowgrip_launch", "splitmu_accel", "friction_step_turn"):
            continue
        seed = holdout_seeds[0]
        coarse = next(row for row in runs if row["scenario"] == replay.name
                      and row["controller"] == "coordinated" and row["seed"] == seed)
        fine, _ = simulate(core, base | candidates[selected], "coordinated", replay, seed, plant_step / 2)
        step_checks.append({
            "scenario": replay.name, "seed": seed, "coarse_yaw": coarse["yaw_rmse_rad_s"],
            "fine_yaw": fine["yaw_rmse_rad_s"], "coarse_slip": coarse["peak_slip"],
            "fine_slip": fine["peak_slip"],
        })
    chosen = candidates[selected]
    timing = json.loads(subprocess.check_output([
        str(ROOT / "build/step_timing"), str(chosen["yaw_gain_nm_per_radps"]),
        str(chosen["yaw_moment_limit_nm"]),
    ], text=True))
    compiler = subprocess.check_output(["cc", "--version"], text=True).splitlines()[0]
    metadata = {
        "compiler": compiler, "python": platform.python_version(), "cpu": cpu_model(),
        "machine": platform.machine(), "calibration_version": calibration["version"],
        "scenario_version": scenarios["version"], "plant_step_s": plant_step,
        "controller_rate_hz": 1.0 / base["sample_period_s"], "holdout_seeds": holdout_seeds,
        "tuning_seeds": tuning_seeds, "selected_candidate": selected, "fallback": fallback,
        "timing": timing, "step_size_checks": step_checks,
    }
    write_csv(args.output / "tuning-runs.csv", tuning)
    write_csv(args.output / "tuning-selection.csv", stats)
    write_csv(args.output / "holdout-runs.csv", runs)
    write_csv(args.output / "holdout-summary.csv", aggregate)
    (args.output / "run-metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    summarize(tuning, aggregate, stats, runs, metadata, args.output)
    print(f"Completed {len(runs)} holdout runs. See {args.output / 'benchmark-summary.md'}.", flush=True)


if __name__ == "__main__":
    main()
