#!/usr/bin/env python3
"""Inspect a Wuji Hand 2 pose recording: summary, plots, and optional downsample.

Reads the NPZ written by wuji2_record_pose.py and prints/stores:
- recording metadata (SN, rate, duration, dropped frames)
- per-joint travel / range and the moving intervals
- a 5-panel finger plot (positions vs time) saved as PNG
- optionally a downsampled copy (default 50 Hz) suitable for sim replay

Run with the .venv-hardware interpreter (needs wuji_sdk only for nothing here —
actually only numpy/matplotlib, so any env with those works).
"""

import argparse
from pathlib import Path

import numpy as np

CANONICAL_JOINT_NAMES = [
    "thumb_cmc_flex", "thumb_cmc_abd", "thumb_mcp", "thumb_ip",
    "index_mcp_flex", "index_mcp_abd", "index_pip", "index_dip",
    "middle_mcp_flex", "middle_mcp_abd", "middle_pip", "middle_dip",
    "ring_mcp_flex", "ring_mcp_abd", "ring_pip", "ring_dip",
    "pinky_mcp_flex", "pinky_mcp_abd", "pinky_pip", "pinky_dip",
]
FINGERS = ["thumb", "index", "middle", "ring", "pinky"]


def load(path: Path):
    with np.load(path, allow_pickle=False) as data:
        out = {k: data[k] for k in data.files}
    pos = np.asarray(out["positions"], dtype=float)
    if pos.ndim != 2 or pos.shape[1] != 20:
        raise ValueError(f"expected positions (T, 20), got {pos.shape}")
    out["positions"] = pos
    # Older recordings (pre bugfix) stored a broken 5-entry name list; fall
    # back to the canonical finger-major order the columns actually use.
    names = out.get("joint_names")
    if names is None or len(names) != 20:
        out["joint_names"] = np.asarray(CANONICAL_JOINT_NAMES)
        out["names_fixed"] = True
    else:
        out["names_fixed"] = False
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path,
                        help="NPZ written by wuji2_record_pose.py")
    parser.add_argument("--plot", type=Path, default=None,
                        help="write a 5-panel finger plot to this PNG path")
    parser.add_argument("--downsample", type=float, default=None, metavar="HZ",
                        help="also write a downsampled copy at HZ (e.g. 50) "
                             "next to the original as <stem>_<hz>hz.npz")
    args = parser.parse_args()

    rec = load(args.recording)
    pos = rec["positions"]
    t = np.asarray(rec["timestamps_s"], dtype=float)
    rate = float(rec["rate_hz"])
    print(f"Recording : {args.recording}")
    print(f"  SN      : {str(rec['sn'])}")
    print(f"  frames  : {len(pos)} over {t[-1]:.2f}s (~{rate:.0f} Hz)")
    print(f"  dropped : {int(rec['dropped_partial_frames'])} partial frames")
    if rec["names_fixed"]:
        print("  note    : joint_names was missing/broken in the file; "
              "canonical finger-major names assumed")

    travel = pos.max(axis=0) - pos.min(axis=0)
    print("\nPer-joint travel (rad):")
    for f, finger in enumerate(FINGERS):
        vals = [f"{v:.3f}" for v in travel[f * 4:(f + 1) * 4]]
        marks = ["*" if v > 0.05 else " " for v in travel[f * 4:(f + 1) * 4]]
        print(f"  {finger:6s}: {vals}  {''.join(marks)}  (* = moved)")

    moving = int((travel > 0.05).sum())
    if moving == 0:
        print("\nNo joint moved more than 0.05 rad — the hand was still "
              "during this recording.")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(5, 1, figsize=(10, 12), sharex=True)
        for f, (ax, finger) in enumerate(zip(axes, FINGERS)):
            for j in range(4):
                ax.plot(t, pos[:, f * 4 + j],
                        label=CANONICAL_JOINT_NAMES[f * 4 + j].split("_", 1)[1])
            ax.set_ylabel(f"{finger}\n(rad)")
            ax.legend(fontsize=7, loc="upper right", ncol=4)
            ax.grid(alpha=.3)
        axes[-1].set_xlabel("time (s)")
        fig.suptitle(f"{args.recording.name} — {str(rec['sn'])} @ {rate:.0f} Hz")
        fig.tight_layout()
        fig.savefig(args.plot, dpi=120)
        print(f"\nPlot saved -> {args.plot}")

    if args.downsample:
        target_dt = 1.0 / args.downsample
        n_out = max(2, int(round(t[-1] / target_dt)) + 1)
        t_out = np.arange(n_out) * target_dt
        idx = np.clip(np.searchsorted(t, t_out), 0, len(t) - 1)
        out_path = args.recording.with_name(
            f"{args.recording.stem}_{int(args.downsample)}hz.npz")
        np.savez_compressed(
            out_path,
            positions=pos[idx],
            timestamps_s=t_out,
            device_ts_us=np.asarray(rec["device_ts_us"])[idx],
            nids=np.asarray(rec["nids"]),
            joint_names=np.asarray(CANONICAL_JOINT_NAMES),
            sn=rec["sn"],
            rate_hz=float(args.downsample),
            source=str(args.recording),
        )
        print(f"Downsampled ({len(pos)} -> {n_out} frames) -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
