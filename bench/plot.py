from argparse import ArgumentParser
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


COLORS = {"passthrough": "#697b8b", "slip": "#c75d1d", "coordinated": "#247973"}
LABELS = {"passthrough": "Driver demand pass-through", "slip": "Slip control", "coordinated": "Slip + yaw control"}


def read_trace(directory, scenario, strategy):
    with (directory / f"{scenario}_{strategy}_trace.csv").open() as file:
        rows = list(csv.DictReader(file))
    return {key: [float(r[key]) for r in rows] for key in rows[0]}


def layout(title, subtitle, units):
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 11, "axes.spines.top": False,
        "axes.spines.right": False, "axes.labelcolor": "#243449", "text.color": "#172a3d",
        "xtick.color": "#4d6073", "ytick.color": "#4d6073", "svg.fonttype": "none",
    })
    fig, axes = plt.subplots(len(units), figsize=(10.2, 7.5), sharex=True, layout="constrained")
    fig.suptitle(title, x=0.09, ha="left", fontsize=19, weight="bold")
    titles = [f"{subtitle}\n{units[0]}"] + list(units[1:])
    for axis, unit in zip(axes, titles):
        axis.set_title(unit, loc="left", fontsize=10, color="#425d71")
        axis.grid(axis="y", color="#e0e7ec", linewidth=0.8)
        axis.set_axisbelow(True)
        axis.margins(x=0)
    axes[-1].set_xlabel("Replay time (s)")
    return fig, axes


def plot_split(directory):
    series = {key: read_trace(directory, "splitmu_accel", key) for key in COLORS}
    fig, axes = layout("Split-friction acceleration", "Holdout seed 211 · simulated chassis",
                       ["Delivered motor torque (N·m)", "Largest absolute wheel slip ratio", "Yaw rate (rad/s)"])
    reference = series["passthrough"]
    axes[0].plot(reference["time_s"], reference["request_Nm"], "--", color="#263d5a",
                 label="Driver request", linewidth=1.2)
    for mode, data in series.items():
        for axis, key in zip(axes, ("plant_torque_Nm", "max_abs_slip", "yaw_rad_s")):
            axis.plot(data["time_s"], data[key], color=COLORS[mode], label=LABELS[mode], linewidth=1.6)
    for axis in axes:
        axis.axvline(0.85, linestyle=":", color="#63758a", linewidth=1.2)
    axes[1].axhline(0.18, linestyle="--", color="#8899a5", linewidth=1.0, label="Exposure threshold")
    axes[1].set_ylim(-0.035, max(max(data["max_abs_slip"]) for data in series.values()) * 1.37)
    axes[1].legend(frameon=True, facecolor="white", edgecolor="none", fontsize=9, loc="upper right")
    axes[0].legend(frameon=False, fontsize=9, ncol=2, loc="lower center")
    axes[2].annotate("Left wheels lose grip", xy=(0.85, 0.0), xytext=(1.08, 0.88),
                     textcoords=("data", "axes fraction"), fontsize=9, color="#425d71")
    fig.savefig(directory / "splitmu.svg")
    plt.close(fig)


def plot_fault(directory):
    data = read_trace(directory, "stale_sensor", "coordinated")
    x = data["time_s"]
    fig, axes = layout("Stale sensor replay", "Holdout seed 211 · slip and yaw control",
                       ["Motor torque (N·m)", "Frame age (ms)", "Controller state"])
    axes[0].plot(x, data["request_Nm"], "--", color="#263d5a", label="Driver request")
    axes[0].plot(x, data["command_Nm"], color="#c75d1d", label="Command")
    axes[0].plot(x, data["plant_torque_Nm"], color="#247973", label="Delivered torque")
    axes[0].legend(frameon=False, fontsize=9, ncol=3, loc="lower right")
    axes[1].plot(x, data["frame_age_ms"], color="#c75d1d")
    axes[1].axhline(35, color="#425d71", linestyle="--", label="Freshness limit")
    axes[1].legend(frameon=False, fontsize=9, loc="upper right")
    axes[2].step(x, data["health"], where="post", color="#247973")
    axes[2].set_yticks([0, 1, 2], ["Waiting", "Active", "Degraded"])
    axes[2].set_ylim(-0.3, 2.3)
    for axis in axes:
        axis.axvspan(2.12, 2.48, color="#e6ad7d", alpha=0.28)
    axes[2].annotate("Five valid frames before recovery", xy=(2.52, 1.03), xytext=(2.86, 1.55),
                     arrowprops={"arrowstyle": "-", "color": "#63758a"}, fontsize=9, color="#425d71")
    fig.savefig(directory / "stale_sensor.svg")
    plt.close(fig)


def main():
    cli = ArgumentParser(description="Plot the two demonstration traces from the benchmark")
    cli.add_argument("--results", type=Path, default=Path("results"))
    args = cli.parse_args()
    plot_split(args.results)
    plot_fault(args.results)


if __name__ == "__main__":
    main()
