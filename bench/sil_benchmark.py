from argparse import ArgumentParser
import json
from pathlib import Path
from statistics import mean
import subprocess

from .core import Core
from .run import ROOT, cpu_model, write_csv
from .scenario import Replay, simulate
from .sil_transport import DeterministicCAN, Gateway
from ctypes import sizeof


SEEDS = (1511, 1879, 2213, 2659, 3089)
FAULT_CASES = ("splitmu_accel", "friction_step_turn", "steer_transient", "slow_actuator")
PROFILES = ("nominal", "drop_and_late", "bad_length")
TOLERANCES = {"yaw_rmse_rad_s": 0.02, "peak_slip": 0.06, "request_error_pct": 2.0}
HALF_STEPS = {
    "vx_mps": 0.002, "vy_mps": 0.01, "yaw_radps": 0.0025, "wheel_radps": 0.125,
    "steer_rad": 0.00005, "demand_nm": 0.5, "torque_nm": 1.0,
}


def benchmark(output, quick):
    scenarios = json.loads((ROOT / "configs/scenarios.json").read_text())
    calibration = json.loads((ROOT / "configs/calibration.json").read_text())
    prior = json.loads((ROOT / "results/run-metadata.json").read_text())
    chosen = prior["selected_candidate"]
    if chosen != "aggressive":
        raise ValueError("SIL timing fixture must be updated if the frozen base calibration changes")
    config = calibration["base"] | calibration["candidates"][chosen]
    core = Core(ROOT / "build/libchassis.so")
    replays = [Replay(**scenario) for scenario in scenarios["holdout"]]
    seeds = SEEDS[:1] if quick else SEEDS
    assert not set(seeds) & (set(scenarios["holdout_seeds"]) | set(scenarios["tuning_seeds"]))

    pairs, equivalence, fault_runs, sil_rows = [], [], [], []
    for replay in replays:
        print(f"{replay.name}: {len(seeds)} SIL pair(s)", flush=True)
        for seed in seeds:
            keep = seed == seeds[0] and replay.name == "splitmu_accel"
            base, base_trace = simulate(core, config, "coordinated", replay, seed, scenarios["plant_step_s"],
                                        keep)
            pairs.append({"scenario": replay.name, "seed": seed, "profile": "direct", **base})
            if keep:
                write_csv(output / "demo-direct.csv", base_trace, ".8g")
            for profile in PROFILES:
                if profile != "nominal" and replay.name not in FAULT_CASES:
                    continue
                transport = DeterministicCAN(core, profile)
                keep_trace = keep and profile in ("nominal", "drop_and_late")
                sil, trace = simulate(core, config, "coordinated", replay, seed, scenarios["plant_step_s"],
                                      keep_trace, transport)
                row = {"scenario": replay.name, "seed": seed, "profile": profile, **sil}
                sil_rows.append(row)
                if keep_trace:
                    write_csv(output / f"demo-{profile}.csv", trace, ".8g")
                if profile == "nominal":
                    if sil["rejected_samples"] != base["rejected_samples"]:
                        raise RuntimeError(f"Nominal CAN added unexpected sample rejection: {row}")
                    delta = {name: sil[name] - base[name] for name in TOLERANCES}
                    equivalence.append({
                        "scenario": replay.name, "seed": seed, **delta,
                        "within_declared_tolerance": all(abs(delta[k]) <= TOLERANCES[k] for k in TOLERANCES),
                    })
                else:
                    expected_rejoin = (config["recovery_frames"] - 1) * config["sample_period_s"] * 1000
                    expected_detail = (sil["can_stale"] if profile == "drop_and_late" else sil["can_malformed"])
                    if (sil["fault_cutoff_delay_ms"] != 0 or sil["fault_ticks_commanded"]
                            or sil["rejoin_after_restored_ms"] != expected_rejoin
                            or sil["can_incomplete_polls"] != sil["can_injected_ticks"]
                            or expected_detail != sil["can_injected_ticks"]):
                        raise RuntimeError(f"CAN fault response failed: {row}")
                    fault_runs.append(row)

    peak_errors = {name: max(row[f"max_can_error_{name}"] for row in sil_rows) for name in HALF_STEPS}
    for signal, limit in HALF_STEPS.items():
        if peak_errors[signal] > limit + 1e-9:
            raise RuntimeError(f"Quantization outside DBC bound: {signal} {peak_errors[signal]}")
    direct_timing = json.loads(subprocess.check_output([
        str(ROOT / "build/step_timing"), str(config["yaw_gain_nm_per_radps"]),
        str(config["yaw_moment_limit_nm"]),
    ], text=True))
    sil_timing = json.loads(subprocess.check_output([str(ROOT / "build/sil_timing")], text=True))
    compiler = subprocess.check_output(["cc", "--version"], text=True).splitlines()[0]
    meta = {
        "cpu": cpu_model(), "compiler": compiler, "in_memory_gateway_bytes": sizeof(Gateway),
        "seeds": seeds, "calibration_from_first_benchmark": chosen, "tolerances": TOLERANCES,
        "timing": {"direct": direct_timing, "sil": sil_timing},
        "quantization_max_absolute_error": peak_errors,
    }
    write_csv(output / "direct-runs.csv", pairs)
    write_csv(output / "sil-runs.csv", sil_rows)
    write_csv(output / "paired-deltas.csv", equivalence)
    (output / "sil-metadata.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    make_summary(output, pairs, sil_rows, equivalence, fault_runs, meta)


def make_summary(output, direct, sil_rows, pairs, failures, meta):
    max_changes = {k: max(abs(row[k]) for row in pairs) for k in TOLERANCES}
    nominal = [row for row in sil_rows if row["profile"] == "nominal"]
    passing = sum(row["within_declared_tolerance"] for row in pairs)
    normal_demo = next(row for row in pairs if row["scenario"] == "splitmu_accel")
    text = [
        "# CAN software-in-the-loop benchmark", "",
        f"Completed **{len(direct) + len(sil_rows)} runs**, including **{len(pairs)} paired nominal comparisons** "
        f"and **{len(failures)} bus-fault replays**. The original controller calibration stayed fixed.",
        "",
        "The path serializes three 8-byte virtual sensor frames, assembles them in a native C11 gateway, "
        "runs the same 100 Hz C11 controller, then encodes and decodes the resulting torque command "
        "before the Python plant applies it. Traffic runs in memory with deterministic ordering and impairments. "
        "No SocketCAN timing, physical bus, or vehicle hardware is included.", "",
        "## Closed-loop agreement", "",
        f"**{passing}/{len(pairs)}** nominal pairs remained within all three declared tolerances.", "",
        "| Metric | Worst absolute paired change | Declared tolerance |", "|---|---:|---:|",
    ]
    for key, label, unit in [
        ("yaw_rmse_rad_s", "Yaw-rate RMSE", "rad/s"), ("peak_slip", "Peak slip ratio", ""),
        ("request_error_pct", "Torque tracking error", "pp"),
    ]:
        text.append(f"| {label} | {max_changes[key]:.6f} {unit} | {TOLERANCES[key]:.3f} {unit} |")
    text.extend([
        "",
        f"Mean yaw RMSE was {mean(row['yaw_rmse_rad_s'] for row in direct):.5f} rad/s with direct input "
        f"and {mean(row['yaw_rmse_rad_s'] for row in nominal):.5f} rad/s after serialization.",
        f"The first split-friction case changed yaw RMSE by {normal_demo['yaw_rmse_rad_s']:+.6f} rad/s. "
        "The trace and per-pair rows make both the improvement and deterioration visible.", "",
        "## Frame impairments", "",
        f"All **{len(failures)}/{len(failures)}** impaired replays issued zero torque request on the first "
        f"incomplete sample and resumed {failures[0]['rejoin_after_restored_ms']:.0f} ms after fresh groups returned. "
        f"The test sent {sum(row['can_late_packets_injected'] for row in failures)} late packets and "
        f"{sum(row['can_malformed'] for row in failures)} short frames. "
        f"Nominal replays discarded {sum(row['can_duplicates'] for row in nominal)} duplicate packets.",
        "",
        "The torque command is quantized toward zero. The plant retains modeled actuator lag and its delivered "
        "torque decays over time.", "",
        "## Numeric fidelity", "",
        "| Signal | Maximum codec error | Resolution bound |", "|---|---:|---:|",
    ])
    for signal, value in meta["quantization_max_absolute_error"].items():
        text.append(f"| {signal} | {value:.6f} | {HALF_STEPS[signal]:.6f} |")
    direct_timer, sil_timer = (meta["timing"][name] for name in ("direct", "sil"))
    text.extend([
        "",
        "## Native timing", "",
        f"Host was {meta['cpu']} with {meta['compiler']} and the default Makefile flags. "
        "Each benchmark sampled 100,000 calls after 10,000 warmups. "
        "Timing measures host compute with clock-read overhead and excludes bus wire time.",
        "",
        "| Path | Median (ns) | p95 (ns) | p99 (ns) |", "|---|---:|---:|---:|",
        f"| Controller only | {direct_timer['p50_ns']} | {direct_timer['p95_ns']} | {direct_timer['p99_ns']} |",
        f"| Input encode through output decode | {sil_timer['p50_ns']} | {sil_timer['p95_ns']} | {sil_timer['p99_ns']} |",
        "",
        f"The receiver uses {meta['in_memory_gateway_bytes']} bytes of fixed state on this host and holds up to four incomplete groups.",
        "",
        "Run make sil-benchmark to regenerate these results. The raw rows are in direct-runs.csv, sil-runs.csv, and paired-deltas.csv. "
        "The first split-friction replay is saved from the direct, nominal CAN, and impaired CAN paths.",
        "",
    ])
    (output / "sil-benchmark-summary.md").write_text("\n".join(text), encoding="utf-8")


def main():
    parser = ArgumentParser(description="Run a paired CAN software-in-the-loop benchmark")
    parser.add_argument("--output", type=Path, default=ROOT / "results/sil")
    parser.add_argument("--quick", action="store_true", help="Run one seed per scenario")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    benchmark(args.output, args.quick)


if __name__ == "__main__":
    main()
