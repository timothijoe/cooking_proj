"""Paired compression metrics for a trial with the same fixture and load schedule."""

import csv
import json
import math
from statistics import fmean


def compare(summary, measurements):
    """Compare end-of-hold means. The normal force is never the motor command."""
    sim = json.loads(summary.read_text())
    phases = [state["phase"] for state in sim["states"]]
    groups = {name: [] for name in phases}
    previous = -math.inf
    order = []
    with measurements.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = {"mode", "s", "phase", "normal_N", "center_mm"}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(
                "Missing columns: " + ", ".join(sorted(required - set(reader.fieldnames or [])))
            )
        for row in reader:
            if row["mode"] != sim["mode"]:
                raise ValueError(f"Fixture mismatch at line {reader.line_num}")
            phase = row["phase"]
            t, force, thickness = (float(row[key]) for key in ("s", "normal_N", "center_mm"))
            if not all(map(math.isfinite, (t, force, thickness))) or t <= previous or thickness <= 0:
                raise ValueError(f"Invalid time, force or thickness at line {reader.line_num}")
            previous = t
            if phase in ("load", "release"):
                continue
            if phase not in groups:
                raise ValueError(f"Unknown phase: {phase}")
            if not order or order[-1] != phase:
                order.append(phase)
            groups[phase].append((t, force, thickness))
    if order != phases:
        raise ValueError(f"Expected phases in order: {phases}")

    def average(samples):
        end = samples[-1][0]
        tail = [s for s in samples if end - s[0] < 0.025 - 1e-12]
        if end - samples[0][0] < 0.025 - 1e-12 or len(tail) < 2:
            raise ValueError("Each phase needs at least 25 ms of data and two samples in its final 25 ms")
        return fmean(s[1] for s in tail), fmean(s[2] for s in tail)

    rest = average(groups["rest"])[1]
    rows = []
    for state in sim["states"]:
        force, thickness = average(groups[state["phase"]])
        compression = rest - thickness
        rows.append(
            {
                "phase": state["phase"],
                "measured_N": force,
                "simulated_N": state["normal_N"],
                "force_error_N": state["normal_N"] - force,
                "measured_compression_mm": compression,
                "simulated_compression_mm": state["compression_mm"],
                "compression_error_mm": state["compression_mm"] - compression,
            }
        )
    holds = [r for r in rows if r["phase"].startswith("hold")]
    return {
        "mode": sim["mode"],
        "measured_rest_mm": rest,
        "simulated_rest_mm": sim["states"][0]["center_mm"],
        "hold_force_mae_N": fmean(abs(r["force_error_N"]) for r in holds),
        "hold_compression_mae_mm": fmean(abs(r["compression_error_mm"]) for r in holds),
        "states": rows,
    }
