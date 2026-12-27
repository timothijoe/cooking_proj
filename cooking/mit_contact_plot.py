"""Plot the position target, tracking residual and independent force reference."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot(folder):
    finger = "index"
    rows = json.loads((folder / "index-0.8-release.json").read_text())
    c = json.loads((folder / f"{finger}-calibration.json").read_text())
    p = json.loads((folder / f"{finger}-profile.json").read_text())
    direction = np.array(p["direction"])
    direction /= np.linalg.norm(direction)
    t = np.array([r["time_s"] for r in rows])
    desired = (np.array([r["target"] for r in rows]) - c["origin"]) @ direction
    actual = (np.array([r["q"] for r in rows]) - c["origin"]) @ direction
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, layout="constrained")
    axes[0].plot(t, desired, label="Commanded closing angle", color="#2563eb")
    axes[0].plot(t, actual, label="Measured closing angle", color="#d97706")
    axes[0].set_ylabel("Projected angle (rad)")
    axes[1].plot(t, [r["residual_rad"] for r in rows], color="#334155", label="Position-error residual")
    axes[1].axhline(c["on_rad"], color="#dc2626", ls="--", label="Contact threshold")
    axes[1].axhline(c["off_rad"], color="#16a34a", ls="--", label="Release threshold")
    axes[1].set_ylabel("Residual (rad)")
    axes[2].plot(t, [r["reference_force_n"] for r in rows], color="#334155", label="Reference only (not an input)")
    axes[2].set(ylabel="Fixture force (N)", xlabel="Simulation time (s)")
    present = np.array([r["state"] == "CONTACT" for r in rows])
    for ax in axes:
        ax.fill_between(t, 0, 1, where=present, transform=ax.get_xaxis_transform(),
                        color="#2563eb", alpha=.1)
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(loc="upper right", fontsize=8)
    fig.suptitle("Hand 2.2 / MIT_V2-law position probe\nTarget freezes on contact; fixture is removed while holding")
    fig.savefig(folder / "position_probe.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    plot(parser.parse_args().folder)
