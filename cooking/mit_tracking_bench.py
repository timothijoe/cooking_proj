"""Compare uncompensated/free, compensated/free and compensated/obstructed physics."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import shutil

import numpy as np

from .mit_contact import Profile, mit_torque
from .mit_contact_bench import Bench, STEP, free_samples, write
from .mit_tracking import FreeTrackingModel, TrackingController, TrackingSettings


def run(profile, model, *, obstacle, compensate, duration=8.5, fraction=.8, save=None):
    b = Bench(profile, fraction)
    b.surface(obstacle)
    controller = TrackingController(profile, model, compensate=compensate)
    rows, states = [], []
    law_error = 0.
    for _ in range(round(duration / STEP)):
        applied_ff = controller.feedforward.copy()
        sample, torque, reference = b.tick(controller.target.copy(), controller.velocity.copy(), applied_ff)
        law_error = max(law_error, float(np.max(np.abs(torque - mit_torque(profile, sample, applied_ff)))))
        observation = controller.update(sample, applied_ff)
        rows.append({"time_s": sample.time_s, "q": sample.q.tolist(), "velocity": sample.velocity.tolist(),
                     "target": sample.target.tolist(), "target_velocity": sample.target_velocity.tolist(),
                     "feedforward_nm": applied_ff.tolist(), "torque_nm": torque.tolist(),
                     "reference_force_n": reference, **observation})
        states.append((b.d.time, b.d.qpos.copy(), b.d.qvel.copy(), b.d.ctrl.copy(), b.d.mocap_pos.copy()))
    last = rows[-1]
    stopped = [r for r in rows if r["stage"] == "BLOCKED"]
    tail = rows[-100:]
    target_variation = float(np.max(np.ptp([r["target"] for r in stopped[1:]], axis=0))) if len(stopped) > 1 else None
    ff_variation = float(np.max(np.ptp([r["feedforward_nm"] for r in stopped[1:]], axis=0))) if len(stopped) > 1 else None
    result = {"obstacle": obstacle, "compensation": compensate, "finger": profile.finger,
              "fraction": fraction, "stage": controller.stage, "reason": controller.reason,
              "completion_time_s": controller.completed_time, "obstruction_time_s": controller.contact_time,
              "final_original_goal_error_rad": last["original_goal_error_rad"],
              "tail_max_original_goal_error_rad": max(r["original_goal_error_rad"] for r in tail),
              "tail_max_speed_rad_s": float(np.max(np.abs([r["velocity"] for r in tail]))),
              "stopped_target_variation_rad": target_variation, "stopped_feedforward_variation_nm": ff_variation,
              "peak_reference_force_n": max(r["reference_force_n"] for r in rows),
              "peak_feedforward_nm": float(np.max(np.abs([r["feedforward_nm"] for r in rows]))),
              "peak_mit_law_error_nm": law_error,
              "original_goal_rad": controller.original_goal.tolist(),
              "goal_tolerance_rad": controller.settings.goal_tolerance_rad}
    if law_error > 1e-10:
        raise RuntimeError("MIT_V2 law mismatch")
    if save:
        save.mkdir()
        write(save / "observations.json", rows)
        write(save / "report.json", result)
        np.savez_compressed(save / "physics.npz", **dict(zip(("time_s", "qpos", "qvel", "ctrl", "mocap_pos"), zip(*states))))
    return result


def suite(folder, fingers=("index", "middle", "ring"), reuse=None):
    folder.mkdir(parents=True, exist_ok=False)
    results = []
    for finger in fingers:
        profile = Profile(finger=finger)
        if reuse and (reuse / f"{finger}-profile.json").is_file():
            old = Profile(**json.loads((reuse / f"{finger}-profile.json").read_text()))
            if old.signature != profile.signature:
                raise ValueError("Pilot profile differs")
            if json.loads((reuse / "settings.json").read_text()) != asdict(TrackingSettings()):
                raise ValueError("Pilot tracking settings differ")
            for source in reuse.glob(f"{finger}-*"):
                if source.is_dir(): shutil.copytree(source, folder / source.name)
                else: shutil.copy2(source, folder / source.name)
            results.extend(r for r in json.loads((reuse / "report.json").read_text()) if r["finger"] == finger)
            print("Reused pilot", finger, flush=True)
            continue
        origin, samples = free_samples(profile)
        model = FreeTrackingModel.fit(profile, origin, samples)
        write(folder / f"{finger}-profile.json", asdict(profile))
        write(folder / f"{finger}-calibration.json", asdict(model))
        for label, obstacle, compensate, fraction in (("baseline", False, False, .8),
                                                     ("free", False, True, .8),
                                                     ("blocked", True, True, .8),
                                                     ("blocked-near", True, True, .6)):
            result = run(profile, model, obstacle=obstacle, compensate=compensate, fraction=fraction,
                         save=folder / f"{finger}-{label}")
            results.append(result)
            print(label, result, flush=True)
    write(folder / "settings.json", asdict(TrackingSettings()))
    write(folder / "report.json", results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--reuse-pilot", type=Path)
    args = parser.parse_args()
    suite(args.output, ("index",) if args.pilot else ("index", "middle", "ring"), args.reuse_pilot)
