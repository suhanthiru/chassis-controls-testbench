from argparse import ArgumentParser
import csv
from pathlib import Path

from .plot import layout, plt


def load(directory, profile):
    with (directory / f"demo-{profile}.csv").open() as handle:
        rows = list(csv.DictReader(handle))
    return {key: [float(row[key]) for row in rows] for key in rows[0]}


def render(directory):
    direct = load(directory, "direct")
    nominal = load(directory, "nominal")
    impaired = load(directory, "drop_and_late")
    x = impaired["time_s"]
    start = next(x[i] for i, fault in enumerate(impaired["injected_fault"]) if fault)
    stop = next(x[i] for i, fault in enumerate(impaired["injected_fault"]) if x[i] > start and not fault)
    rejoin = next(x[i] for i, health in enumerate(impaired["health"]) if x[i] > stop and health == 1)
    fig, axes = layout("CAN sample loss and recovery", "Split-friction acceleration · software-in-the-loop",
                       ["Commanded motor torque (N·m)", "Yaw rate (rad/s)", "Controller state"])
    axes[0].plot(x, direct["request_Nm"], color="#263d5a", linestyle="--", linewidth=1.2, label="Driver request")
    axes[0].plot(x, nominal["command_Nm"], color="#697b8b", linewidth=1.6, label="Nominal CAN")
    axes[0].plot(x, impaired["command_Nm"], color="#c75d1d", linewidth=2, label="Impaired CAN")
    axes[0].set_ylim(-180, 2900)
    axes[0].legend(frameon=False, fontsize=9, ncol=3, loc="lower right")
    axes[1].plot(x, direct["yaw_rad_s"], color="#697b8b", linewidth=3, label="Direct float sensing")
    axes[1].plot(x, nominal["yaw_rad_s"], color="#247973", linestyle="--", linewidth=2, label="Nominal CAN")
    axes[1].plot(x, impaired["yaw_rad_s"], color="#c75d1d", linewidth=2, label="Impaired CAN")
    axes[1].legend(frameon=False, fontsize=9, ncol=3, loc="upper right")
    axes[1].set_ylim(0.0, 0.105)
    axes[2].step(x, impaired["health"], where="post", color="#c75d1d", linewidth=2)
    axes[2].set_yticks([1, 2], ["Active", "Degraded"])
    axes[2].set_ylim(0.48, 2.40)
    axes[2].annotate("Five valid frames to rejoin", xy=(rejoin, 1.02), xytext=(rejoin + 0.09, 1.54),
                     arrowprops={"arrowstyle": "-", "color": "#63758a"}, fontsize=10)
    for axis in axes:
        axis.axvspan(start, stop, color="#e6ad7d", alpha=0.30)
        axis.set_xlim(start - 0.3, stop + 0.55)
    fig.savefig(directory / "sil-recovery.svg")
    plt.close(fig)


def main():
    parser = ArgumentParser(description="Plot a single archived CAN fault replay")
    parser.add_argument("--results", type=Path, default=Path("results/sil"))
    render(parser.parse_args().results)


if __name__ == "__main__":
    main()
