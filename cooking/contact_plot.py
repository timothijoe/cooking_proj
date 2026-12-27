"""Plot saved contact-probe results; requires NumPy and Matplotlib, no simulator."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot(folder):
    report = json.loads((folder / "report.json").read_text())
    fingers = ("index", "middle", "ring")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), layout="constrained")
    x = np.arange(3)
    for offset, metric, label, color in (
        (-.18, "false_positive_rate", "False positive / noncontact", "#d97706"),
        (.18, "false_negative_rate", "Missed / contact", "#2563eb"),
    ):
        vals = [100 * report["test_summary"]["contact"]["fingers"][f][metric] for f in fingers]
        bars = axes[0].bar(x + offset, vals, width=.34, label=label, color=color)
        axes[0].bar_label(bars, fmt="%.2f%%", padding=3)
    axes[0].set(xticks=x, xticklabels=[s.title() for s in fingers], ylabel="Rate (%)",
                title="Held-out task trajectories")
    axes[0].legend(fontsize=8)
    vals = [100 * report["test_summary"]["no_potato"]["fingers"][f]["false_positive_rate"] for f in fingers]
    bars = axes[1].bar(x, vals, color="#d97706", width=.5)
    axes[1].bar_label(bars, fmt="%.2f%%", padding=3)
    axes[1].set(xticks=x, xticklabels=[s.title() for s in fingers], ylabel="False positive rate (%)",
                title="Same commands, potato removed")
    for ax in axes:
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_ylim(0, max(1, ax.get_ylim()[1] * 1.25))
    fig.suptitle("Joint-only contact detection | reference >= 0.05 N | 2 ms samples")
    fig.savefig(folder / "error_rates.png", dpi=170)
    plt.close(fig)

    # A predefined held-out run, not selected by detector performance.
    name = "35a-53008"
    with np.load(folder / name / "contact.npz") as data:
        t, load = data["time_s"], data["reference_n"]
    with np.load(folder / f"{name}-contact-prediction.npz") as data:
        predicted = data["prediction"]
    fig, axes = plt.subplots(3, 2, figsize=(13, 7), layout="constrained")
    windows = [(0, t[-1]), (10, 14)]
    for row, finger in enumerate(fingers):
        for col, (left, right) in enumerate(windows):
            ax = axes[row, col]
            ax.plot(t, load[:, row], color="#334155", lw=.8, label="Reference normal force")
            ax.axhline(.05, color="#d97706", ls="--", lw=.8, label="0.05 N reference threshold")
            ax.fill_between(t, 0, 1, where=predicted[:, row], transform=ax.get_xaxis_transform(),
                            color="#2563eb", alpha=.13, label="Predicted contact")
            ax.set(xlim=(left, right), ylim=(0, max(1.1, load[:, row].max() * 1.05)),
                   ylabel=f"{finger.title()} force (N)")
            ax.spines[["top", "right"]].set_visible(False)
    axes[0, 0].set_title("Full held-out trajectory")
    axes[0, 1].set_title("First transfer and reseating")
    axes[2, 0].set_xlabel("Simulation time (s)")
    axes[2, 1].set_xlabel("Simulation time (s)")
    axes[0, 0].legend(fontsize=8, loc="upper right")
    fig.suptitle("35a / seed 53008 | Blue shading uses only joint q, velocity and actuator torque")
    fig.savefig(folder / "contact_timeline.png", dpi=170)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    plot(parser.parse_args().folder)
