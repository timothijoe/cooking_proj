"""Run the V3 hand / tofu bench and two one-variable controls."""

import argparse
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from ..assets import OUTPUTS
from .trial import config, run

ROOT = OUTPUTS / "food_physics_v3" / "selected"


def evaluate(r, q, phase, cfg, folder):
    b = r.block
    a = np.asarray(r.records)
    dt = r.m.opt.timestep
    rates = len(a) // len(q)
    states = np.repeat(phase, rates)
    retreat = np.char.startswith(states, "retreat")
    transfer = np.char.startswith(states, "lift") | np.char.startswith(states, "seat")
    hold = states == "hold"
    forces = a[:, 1:4]
    count = (forces >= cfg["support_n"]).sum(1)
    # Conservative screening metric. Compare every vertical element edge, not global height loss.
    strain = np.empty(len(a))
    for k in range(0, len(a), 256):
        history = a[k : k + 256, 22:]
        uz = (history @ b.G[2::3].T).reshape(len(history), *(b.grid + 1))
        strain[k : k + len(history)] = (
            (-np.diff(uz, axis=3)).max(axis=(1, 2, 3)) * b.grid[2] / b.size[2]
        )
    slip = np.linalg.norm(a[:, 5:7], axis=1) * 1e3
    tips = a[:, 10:19].reshape(-1, 3, 3)
    wrist = a[:, 19:22]
    shifted = (tips[hold][-1] - tips[retreat][0]) * 1000
    anchor_error = np.linalg.norm(tips[retreat, :, :2] - tips[retreat][0, :, :2], axis=2) * 1e3
    transfers = []
    for i in (0, 2, 1):
        mask = states == "lift" + str(i)
        transfers.append(
            {
                "finger": ["index", "middle", "ring"][i],
                "other_min_n": float(np.delete(forces[mask], i, axis=1).min()),
                "unloaded_s": float((forces[mask, i] < 1e-5).sum() * dt),
                "lift_mm": float(np.ptp(tips[mask, i, 2]) * 1e3),
            }
        )
    checks = {
        "retreat_three": bool(count[retreat].min() == 3),
        "transfer_two": bool(
            count[transfer].min() >= 2
            and all(t["other_min_n"] >= cfg["support_n"] and t["unloaded_s"] > 0 for t in transfers)
        ),
        "final_three": bool(count[hold].min() == 3),
        "step": bool(np.all(np.abs(shifted[:, 1] - cfg["step_mm"]) < 0.5)),
        "drift": bool(slip.max() <= cfg["slip_limit_mm"]),
        "compression": bool(strain.max() < b.mat.crush_strain),
    }
    report = {
        "config": cfg,
        "material": asdict(b.mat),
        "size_mm": (b.size * 1e3).tolist(),
        "duration_s": dt * len(a),
        "dt_s": dt,
        "checks": checks,
        "passed": all(checks.values()),
        "wrist_retreat_mm": float(np.ptp(wrist[retreat, 1]) * 1000),
        "tip_step_mm": shifted[:, 1].tolist(),
        "anchored_tip_drift_mm": float(anchor_error.max()),
        "peak_slip_mm": float(slip.max()),
        "peak_yaw_deg": float(np.rad2deg(abs(a[:, 7]).max())),
        "peak_normal_n": forces.max(0).tolist(),
        "retreat_min_n": float(forces[retreat].min()),
        "hold_mean_n": forces[hold].mean(0).tolist(),
        "transfer_min_count": int(count[transfer].min()),
        "min_friction_margin_n": float(a[:, 8].min()),
        "transfers": transfers,
        "peak_vertical_compression": float(strain.max()),
        "peak_depth_mm": float(a[:, 4].max() * 1e3),
        "residual_depth_mm": float(a[-1, 4] * 1e3),
        "bare_friction_n": b.mat.board_mu * b.mat.mass_kg * 9.81,
    }
    folder.mkdir()
    (folder / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    np.savetxt(
        folder / "contacts.csv",
        np.c_[a[:, :10], slip, strain, count, a[:, 10:22]],
        delimiter=",",
        fmt="%.10g",
        header="time_s,index_n,middle_n,ring_n,depth_m,x_m,y_m,yaw_rad,margin_n,push_n,slip_mm,local_compression,count,index_x,index_y,index_z,middle_x,middle_y,middle_z,ring_x,ring_y,ring_z,wrist_x,wrist_y,wrist_z",
        comments="",
    )
    # Store final substep of each control interval for playback. Keep unaveraged peaks in report.
    idx = np.arange(rates - 1, len(a), rates)
    np.savez_compressed(
        folder / "motion.npz",
        phase=phase,
        qpos=q,
        load=forces.reshape(-1, rates, 3).mean(1),
        depth_mm=a[idx, 4] * 1000,
        slip_mm=slip[idx],
        block=a[idx, 5:8],
        push=a[idx, 9],
        strain=strain.reshape(-1, rates).max(1),
        equivalent=a[idx, 22:],
        tips=tips[idx],
        wrist=wrist[idx],
        support=count.reshape(-1, rates).min(1),
    )
    print(folder, checks, report["peak_vertical_compression"], report["peak_slip_mm"], flush=True)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=ROOT)
    p.add_argument("--config", type=Path)
    p.add_argument("--case", choices=["gentle", "hard", "push", "all"], default="all")
    args = p.parse_args()
    base = json.loads(args.config.read_text()) if args.config else config()
    args.output.mkdir(parents=True, exist_ok=True)
    for name, delta in [("gentle", {}), ("hard", {"target_n": 0.095}), ("push", {"push_n": 0.110})]:
        if args.case not in ("all", name):
            continue
        folder = args.output / name
        if folder.exists():
            raise FileExistsError(folder)
        cfg = {**base, **delta}
        r, q, phase = run(cfg)
        evaluate(r, q, phase, cfg, folder)


if __name__ == "__main__":
    main()
