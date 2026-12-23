"""Evaluation only. Task control never receives food pose."""

import json

import numpy as np


def sample(task):
    d = task.r.d
    return dict(
        **task.observe(),
        time_s=d.time,
        qpos=d.qpos.copy(),
        qvel=d.qvel.copy(),
        food_world=d.body("potato").xpos.copy(),
        profile_deg=task.r.profile_angles(),
    )


def evaluate(trace, task):
    support = trace["phase"] == "SUPPORT_RETREAT"
    wrist = trace["wrist_position_world"][support]
    tips = trace["fingertip_position_world"]
    food = trace["food_world"]
    loads = trace["fingertip_tactile_n"][support]
    joints = np.degrees(trace["joint_position"][support, 4:16].reshape(-1, 3, 4)[:, :, 2:])
    # Check actual progress throughout the motion, not just commanded angles.
    idx = [0, len(joints) // 3 - 1, 2 * len(joints) // 3 - 1, -1]
    checkpoints = joints[idx]
    start = tips[support][0]
    drift = np.linalg.norm(tips[support] - start, axis=2).max()
    travel = (wrist[-1] - wrist[0]) @ trace["retreat_direction_world"][0]
    goal = start + task.stride * trace["retreat_direction_world"][0]
    relative = tips[-1] - (food[-1] - food[support][0])
    error = np.linalg.norm(relative[:, :2] - goal[:, :2], axis=1).max()
    food_drift = np.linalg.norm(food - food[0], axis=1).max()
    checks = {
        "held": trace["phase"][-1] == "HOLD",
        "supported": loads.min() > 0.08 and loads.max() < 3,
        "wrist": abs(travel - task.retreat) < 0.001,
        "fixed_tips": drift < 0.001,
        "stable_food": food_drift < 0.005,
        "reseated": error < 0.003,
        "extension": (np.diff(checkpoints, axis=0) < 0).all() and (joints[-1, :, 1] < 6).all(),
    }
    return {
        "success": all(checks.values()),
        "failed": [k for k, v in checks.items() if not v],
        "phases": trace["phase"][np.r_[True, trace["phase"][1:] != trace["phase"][:-1]]].tolist(),
        "duration_s": round(float(np.ptp(trace["time_s"])), 3),
        "wrist_retreat_mm": travel * 1000,
        "peak_tip_drift_mm": drift * 1000,
        "peak_food_drift_mm": food_drift * 1000,
        "landing_xy_error_mm": error * 1000,
        "support_force_range_n": [loads.min(), loads.max()],
        "pip_dip_deg": checkpoints.round(2).tolist(),
        "middle_distal_yz_deg": trace["profile_deg"][support][idx].round(2).tolist(),
    }


def record(task, folder):
    folder.mkdir(parents=True, exist_ok=False)
    rows = [sample(task)]
    fault = None
    try:
        for _ in task.run():
            rows.append(sample(task))
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
        fault = str(exc)
        rows.append(sample(task))
    trace = {key: np.array([row[key] for row in rows]) for key in rows[0]}
    report = (
        evaluate(trace, task)
        if fault is None
        else {"success": False, "failed": [fault], "last_phase": rows[-2]["phase"]}
    )
    report["scene"] = {
        "arm": task.r.models.arm.name,
        "hand": "/".join(task.r.models.hand.parts[-4:]),
        "dual": "right" in task.r.arms,
        "height_mm": 1000 * task.r.height,
        "segments": task.segments,
        "stride_mm": 1000 * task.stride,
    }
    np.savez_compressed(folder / "rollout.npz", **trace)
    (folder / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    return trace, report
