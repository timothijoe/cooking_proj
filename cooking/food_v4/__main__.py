"""Save a reproducible MuJoCo / FEM / MCUT trial and its contact audit."""

import argparse
import json
from pathlib import Path

import numpy as np

from ..assets import OUTPUTS
from .trial import CONFIG, Run


def save(run, path):
    x = np.asarray(run.r.records)
    t = np.asarray(run.r.tool)
    bounds = [0] + [e["tick"] * 5 for e in run.events] + [len(x)]
    strain = []
    for b, begin, end in zip(run.blocks, bounds, bounds[1:]):
        for i in range(begin, end, 256):
            h = x[i : min(i + 256, end), 22 : 22 + len(b.prev)]
            u = (h @ b.G[2::3].T).reshape(len(h), *(b.grid + 1))
            strain.extend((-np.diff(u, axis=3)).max((1, 2, 3)) * b.grid[2] / b.size[2])
    np.savez_compressed(
        path,
        records=x,
        tool=t,
        qpos=np.array(run.frames),
        phase=run.phases,
        strain=strain,
        events=json.dumps(run.events),
        grids=[b.grid for b in run.blocks],
        origins=run.origins,
        config=json.dumps(run.cfg),
    )


def evaluate(folder):
    with np.load(folder / "trial.npz") as a:
        cfg = json.loads(str(a["config"]))
        x = a["records"]
        tool = a["tool"]
        phase = np.repeat(a["phase"], 5)
        events = json.loads(str(a["events"]))
        strain = a["strain"]
    first = int(np.flatnonzero(tool[:, 0] > 0)[0])
    if first >= np.flatnonzero(phase == "feed1")[0]:
        raise RuntimeError("Not aligned before feed")
    engaged = np.arange(len(tool)) >= first
    down = phase == "down"
    support = x[:, 1:4] >= cfg["support_n"]
    tips = x[:, 10:19].reshape(-1, 3, 3)
    slip = 1e3 * np.linalg.norm(x[:, 5:7], axis=1)

    def stats(mask):
        a = tool[mask]
        return {
            "samples": len(a),
            "lost": int((a[:, 0] <= 0).sum()),
            "contact_fraction": float(np.mean(a[:, 0] > 0)),
            "guard_n_range": [float(a[:, 0].min()), float(a[:, 0].max())],
            "min_finger_load_n": x[mask, 1:4].min(0).tolist(),
            "min_support": int(support[mask].sum(1).min()),
            "peak_compression": float(strain[mask].max()),
        }

    for e in events:
        k = e["tick"] * 5
        begin = np.flatnonzero(~down[:k])[-1] + 1
        e["descent"] = stats(slice(begin, k))
        e["contact_above_edge_mm"] = float(tool[begin:k, 5].min() * 1e3)
    start = np.flatnonzero(phase == "feed1")[0]
    check = stats(engaged)
    guard = tool[engaged & (tool[:, 0] > 0)]
    transfer = {key: stats(phase == key) for key in ["index", "ring"]}
    report = {
        "config": cfg,
        "events": events,
        "duration_s": len(x) * 0.002,
        "first_touch_s": first * 0.002,
        "continuous": check,
        "transfer": transfer,
        "peak_compression": float(strain.max()),
        "peak_depth_mm": float(x[:, 4].max() * 1000),
        "max_slip_mm": float(slip.max()),
        "grip_min": int(tool[engaged, 11].min()),
        "max_guard_overlap_mm": float(-guard[:, 1].min() * 1000),
        "minimum_blade_hand_y_mm": float(tool[:, 9].min() * 1000),
        "lowest_contact_above_edge_mm": float(guard[:, 5].min() * 1000),
        "retreat_mm": float((x[-1, 20] - x[start, 20]) * 1000),
        "tip_shift_y_mm": ((tips[-1, :, 1] - tips[start, :, 1]) * 1000).tolist(),
        "middle_drift_mm": float(
            np.linalg.norm(tips[start:, 1, :2] - tips[start, 1, :2], axis=1).max() * 1000
        ),
    }
    checks = {
        "three_cuts": len(events) == 3
        and all(
            e["fraction"] > 0.99 and e["remaining_mm"] <= 0.35 and e["volume_error"] <= 1e-6
            for e in events
        ),
        "continuous_contact": check["lost"] == 0,
        "hand_clear": report["minimum_blade_hand_y_mm"] >= 2
        and report["lowest_contact_above_edge_mm"] >= 8,
        "middle_supported": bool(support[engaged, 1].all()),
        "supported_transfer": all(v["min_support"] >= 2 for v in transfer.values()),
        "three_during_descent": bool(support[down].all()),
        "compression": report["peak_compression"] < 0.12,
        "slip": report["max_slip_mm"] < cfg["slip_limit_mm"],
    }
    report["checks"] = checks
    report["passed"] = all(checks.values())
    (folder / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    np.savetxt(
        folder / "contacts.csv",
        np.c_[x[:, 0:8], tool, x[:, 10:22], strain],
        delimiter=",",
        fmt="%.10g",
        header="time_s,index_n,middle_n,ring_n,depth_m,dx_m,dy_m,yaw_rad,guard_n,gap_y_m,edge_x,edge_y,edge_z,above_m,contact_x,contact_y,contact_z,hand_gap_m,drag_n,grip_count,lateral_n,index_x,index_y,index_z,middle_x,middle_y,middle_z,ring_x,ring_y,ring_z,wrist_x,wrist_y,wrist_z,compression",
        comments="",
    )
    print(checks)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", type=Path, default=CONFIG)
    p.add_argument(
        "--output", type=Path, default=OUTPUTS / "food_physics_v4" / "tapered" / "nominal"
    )
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    run = Run(json.loads(a.config.read_text()))
    run.run()
    save(run, a.output / "trial.npz")
    evaluate(a.output)


if __name__ == "__main__":
    main()
