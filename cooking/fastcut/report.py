"""Check raw events and recompute percentiles across processes."""

import json
from pathlib import Path

import numpy as np


def read(path):
    return json.loads(path.read_text())


def require(condition, source):
    if not condition:
        raise ValueError(f"Fast-cut result failed verification: {source}")


def summarize(folder: Path):
    results = {}
    for targets, fast in ((10, True), (20, True), (20, False)):
        group = f"fast-{targets}" if fast else f"serial-{targets}"
        labels = [f"{group}-{i}" for i in (1, 2, 3)] if fast else [group]
        values = []
        for label in labels:
            r = read(folder / label / "report.json")
            require(r["success"] and len(r["rows"]) == 10, label)
            require(r["batched_authoring"] == r["template_authoring"] == fast, label)
            require(r["workers"] == (8 if fast else 1) and r["initial_bodies"] == 100, label)
            require(r["targets_per_cut"] == targets and r["final_bodies"] == 100 + targets * 10, label)
            for i, row in enumerate(r["rows"], 1):
                require(
                    row["untouched_identity_preserved"] and row["new_colliders"] == targets * 2, label
                )
                require(row["after"] == 100 + i * targets and row["targets"] == targets, label)
                values.append(row["cut_to_native_ready_ms"])
        require(np.isfinite(values).all() and min(values) > 0, group)
        results[group] = {
            "samples": len(values),
            "median_ms": float(np.median(values)),
            "p95_ms": float(np.percentile(values, 95)),
            "max_ms": max(values),
            "raw_ms": values,
        }
    summary = {
        "timing": "MCUT start through first PhysX step and native transform/velocity readback. Excludes selection, startup, rendering and archiving.",
        "groups": results,
        "median_speedup_20": results["serial-20"]["median_ms"] / results["fast-20"]["median_ms"],
    }
    (folder / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def check_demo(folder: Path):
    report = read(folder / "report.json")
    trace = read(folder / "body_trace.json")
    events = read(folder / "events.json")
    require(report["success"] and len(trace) == 288, folder)
    require(report["geometry"]["closed"] and report["geometry"]["volume_error"] < 1e-6, folder)
    active = set(trace[0]["poses"])
    for i, row in enumerate(trace):
        if i in (60, 156):
            cut = 1 if i == 60 else 2
            changes = [e for e in events if e["type"] == "TARGET_SPLIT" and e["cut"] == cut]
            require(len(changes) == 16 and len({e["source"] for e in changes}) == 16, i)
            for e in changes:
                require(e["complete"] and e["source"] in active and e["volume_error"] < 1e-6, e)
                active.remove(e["source"])
                active.update(e["children"])
        poses = row["poses"]
        require(len(poses) == 16 * (1 + (i >= 60) + (i >= 156)) and set(poses) == active, i)
        require(np.isfinite(list(poses.values())).all(), i)
    require(len({e["piece"] for e in events if e["type"] == "SLICE_RELEASE"}) == 48, folder)
    return report
