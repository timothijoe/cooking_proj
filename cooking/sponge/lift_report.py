"""Summarize measured two-round ablations, preserving the original acceptance checks."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from .transfer import DT

DIGITS = ("index", "middle", "ring")
JOINTS = ("mcp_flex", "mcp_abd", "pip", "dip")


def measure(folder):
    report = json.loads((folder / "report.json").read_text())
    assert report["guard_finger_contact"] and report["profile"] == "endpoint"
    with np.load(folder / "trajectory.npz") as a:
        starts = [int(np.flatnonzero((a["phase"] == "move") & (a["step"] == i))[0]) for i in range(4)] + [
            len(a["step"])
        ]
        xyz = a["guard_xyz"]
        tips = a["tip_z"]
        q = a["qpos"][:, 11:23].reshape(-1, 3, 4)
        forces = a["forces"]
        time = a["time"]
        assert a["phase"][-1] == "hold" and np.min(a["index_gap"]) > 0
    result = {"case": folder.name, "offset_mm": report["initial_z_offset_mm"]}
    for digit, value in zip(DIGITS, report["target_lift_mm"], strict=True):
        result[f"{digit}_target_mm"] = value
    for cycle in range(2):
        first, mid, last = starts[cycle * 2 : cycle * 2 + 3]
        angles = np.rad2deg(q[first - 1 : last])
        extent = np.ptp(angles, axis=0)
        sub = xyz[first:last].reshape(-1, 3)
        prefix = f"r{cycle + 1}_"
        result[prefix + "A_lift_mm"] = 1000 * (sub[:, 2].max() - sub[0, 2])
        result[prefix + "A_first_lift_mm"] = 1000 * (xyz[first:mid, :, 2].max() - sub[0, 2])
        result[prefix + "A_retreat_mm"] = (
            report["endpoint"]["retreat_mm"][cycle * 2 + 2] - report["endpoint"]["retreat_mm"][cycle * 2]
        )
        result[prefix + "reverse_mm"] = report["endpoint"]["round_max_reverse_mm"][cycle]
        result[prefix + "sum_joint_ranges_deg"] = extent.sum()
        result[prefix + "duration_s"] = time[last - 1] - time[first - 1]
        for k, digit in enumerate(DIGITS):
            begin, end = (first, mid) if k == 0 else (mid, last)
            z = tips[begin:end, :, k]
            result[prefix + digit + "_lift_mm"] = 1000 * (z.max() - z[0, 0])
            result[prefix + digit + "_range_deg"] = extent[k].max()
            result[prefix + digit + "_max_speed_deg_s"] = np.abs(np.diff(angles[:, k], axis=0)).max() / DT
            for joint, rotation in zip(JOINTS, extent[k], strict=True):
                result[prefix + digit + "_" + joint + "_deg"] = rotation
            result[prefix + digit + "_unloaded_s"] = (
                np.count_nonzero(forces[begin:end, :, k] < 0.01) * DT / forces.shape[1]
            )
    steps = report["steps"]
    result.update(
        min_gap_mm=report["index_min_gap_mm"],
        max_reverse_mm=report["endpoint"]["max_reverse_mm"],
        support_slip_mm=max(s["support_xy_max_mm"] for s in steps),
        support_min_N=min(s["support_min_N"] for s in steps),
        landed_min_N=min(s["settled_min_N"] for s in steps),
        midair_max_N=max(s["midair_max_N"] for s in steps),
        peak_force_N=report["peak_normal_N"],
        strict_lift_pass=all(min(s["tip_lift_mm"]) > 5 for s in steps),
        monotone=report["endpoint"]["negative_steps"] == 0,
        passed=report["passed"],
    )
    # A separate diagnostic for low settings. It must never override the report.
    result["other_checks"] = bool(
        all(
            s["support_xy_max_mm"] < 1
            and s["support_min_N"] > 0.08
            and s["midair_max_N"] < 0.01
            and s["settled_min_N"] > 0.08
            and max(abs(np.array(s["tip_retreat_mm"]) - 8)) < 1
            and abs(s["wrist_retreat_mm"] - 4) < 0.5
            for s in steps
        )
        and report["foam_xy_max_mm"] < 2
        and report["min_tet_ratio"] > 0
        and report["peak_normal_N"] < 1
    )
    assert result["passed"] == (result["strict_lift_pass"] and result["monotone"] and result["other_checks"])
    return result


def summarize(folder):
    rows = [measure(p.parent) for p in sorted(folder.glob("*/report.json"))]
    if not rows or len(rows) != len(list(folder.glob("*/model.xml"))):
        raise ValueError(f"Incomplete runs in {folder}")
    with (folder / "summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(
        folder.name,
        len(rows),
        sum(r["passed"] for r in rows),
        sum(r["monotone"] for r in rows),
        sum(r["other_checks"] for r in rows),
    )
    for r in rows:
        if r["passed"] or len(set(r["case"].split("_"))) == 1 or folder.name != "grid":
            print(
                r["case"],
                r["passed"],
                *(
                    round(r[k], 5)
                    for k in (
                        "r1_A_lift_mm",
                        "max_reverse_mm",
                        "min_gap_mm",
                        "r1_sum_joint_ranges_deg",
                        "r1_index_range_deg",
                        "r1_middle_range_deg",
                        "r1_ring_range_deg",
                    )
                ),
            )
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folders", nargs="+", type=Path)
    for folder in p.parse_args().folders:
        summarize(folder)
